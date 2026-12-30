"""Local supervisor for the selected C++ workers. No SDK, actuator or network API."""
from contextlib import ExitStack, contextmanager
import math
import os
from pathlib import Path
import select
import signal
import socket
import stat
import struct
import subprocess
import sys
import tempfile
import termios
import time
import tty

from .edg_link import _ENV, _ROOT as ROOT, _control, _now, ProtocolError
from .edg_link import arm_fields as _arm_fields, read_record as _read_record
from .runlog import get_logger
from .safety import SafetyStop, report_state, stop_reason
from .safety import report_evidence
from .hand_input import HandMapper
from .track_config import cfg
from .track_snapshot import SIDES, active_sides
from .track_inputs import StreamInput, TrackInputs

_DISPLAY = struct.Struct("=q6dd16s32sqq")
_ARM = struct.Struct("=q3Q21d4q")
_GOAL = struct.Struct("=7d10q")
_STATUS_SIZE = _DISPLAY.size + 2 * _ARM.size + _GOAL.size
_EVENT = struct.Struct("=qqqqqdqqq6d5q")
_KEYS = ".SFB13 RTQ"
_STATES = {"READY", "IDLE", "RUNNING", "BRAKING", "PAUSED", "RESUMING",
           "FINISHING", "DONE", "QUIT"}


def _ms():
    return _now() // 1_000_000


def _tag(side):
    return 0x400 | {"left": 1, "right": 2, "both": 3}[side]


def _display(packet, side="both"):
    if len(packet) != _STATUS_SIZE:
        raise ProtocolError("遥测包长度错误")
    stamp, *pos, scale, state, reason, consumed, direction = _DISPLAY.unpack_from(packet)
    state, reason = (s.rstrip(b"\0").decode("ascii") for s in (state, reason))
    if (state not in _STATES or not reason.isprintable() or stamp <= 0 or
            not all(map(math.isfinite, pos)) or not 0 <= scale <= 1 or
            not 0 <= consumed <= stamp or direction not in (-1, 0, 1) or
            (direction and state != "RUNNING")):
        raise ProtocolError("运动遥测无效")
    if struct.unpack_from("=q", packet, -8)[0] != _tag(side):
        raise ProtocolError("遥测协议版本或活动侧不匹配")
    points = [pos[:3], pos[3:]]
    if side != "both":
        idle = int(side == "left")
        if any(points[idle]):
            raise ProtocolError("未选侧出现位置")
        points[idle] = None
    return stamp, points, scale, state, reason, consumed, direction


def _snapshot(packet, display, side="both"):
    from .dual_arm import Feedback, Snapshot
    if len(packet) != _STATUS_SIZE:
        raise ProtocolError("缺少活动侧实测反馈")
    stamp, _, scale, state, reason, consumed, _ = display
    offset = _DISPLAY.size
    arms = []
    for arm in SIDES:
        data = _ARM.unpack_from(packet, offset)
        offset += _ARM.size
        if side not in ("both", arm):
            if any(data):
                raise ProtocolError("未选侧出现反馈")
            arms.append(None)
            continue
        host, sec, ns, seq = data[:4]
        steady, first, tcp_warnings, joint_warnings = data[-4:]
        if (not 0 < first <= host or host // 1_000_000 > stamp or
                sec == 0 or ns >= 1_000_000_000 or seq >= 256 or steady not in (0, 1)
                or min(tcp_warnings, joint_warnings) < 0
                or not all(map(math.isfinite, data[4:-4]))):
            raise ProtocolError(f"{arm} 实测反馈无效")
        arms.append(Feedback(host, first, (sec, ns, seq), data[4:10], data[10:16],
                             data[16:22], data[22:25], bool(steady), tcp_warnings, joint_warnings))
    goal = _GOAL.unpack_from(packet, offset)
    if goal[-1] != _tag(side):
        raise ProtocolError("目标协议版本或活动侧不匹配")
    goal = goal[:-1]
    if (not all(map(math.isfinite, goal[:7])) or goal[6] < 0
            or min(goal[7:9]) < 0 or any(x not in (0, 1) for x in goal[9:-1]) or not 0 <= goal[-1] < 64):
        raise ProtocolError("活动侧目标状态无效")
    points = [goal[:3], goal[3:6]]
    if side != "both":
        idle = int(side == "left")
        if any(points[idle]):
            raise ProtocolError("未选侧出现目标")
        points[idle] = None
    return Snapshot(stamp, state, reason, scale, consumed, *arms, *points,
                    *goal[6:9], *map(bool, goal[9:-1]), goal[-1], side=side)


def _speed_notices(snapshot, history, log):
    # 累计计数能跨越丢失的 UI 包。只有新鲜实测连续 1 s 无新增才报恢复。
    for side, arm in (("左臂", snapshot.left), ("右臂", snapshot.right)):
        if arm is None:
            continue
        for channel, count in (("TCP 投影", arm.tcp_speed_warnings), ("关节", arm.joint_speed_warnings)):
            key = f"{side} jointVel {channel}速度"
            if not count:
                continue
            old, last = history.get(key, (0, 0))
            if count > old:
                log.condition(key, True, f"预警 {key}超过预警值，本轮 {count} 帧。请核实实际速度。",
                              occurrences=count-old)
                history[key] = count, arm.first_seen_ns
            elif last and arm.first_seen_ns - last >= 1_000_000_000:
                log.condition(key, False, "", recovery="已恢复，最近 1 s 无新增预警")
                history[key] = count, 0


def _event(now, data, observed, snapshot=None, skill=".", operator="."):
    """回传已处理的 C++ 状态原始时间。重复看到同一状态不能续期。"""
    key = " " if data["key"] == "SPACE" else data["key"]
    if len(key) != 1 or key not in _KEYS:
        raise ProtocolError("无效操作键")
    m, t = data["monitor"], data["target"]
    monitor = (0, 0, 0, 0.)
    target = (0, 0, 0, *([0.] * 6))
    if m is not None:
        action = {"PAUSE": 0, "SLOW": 1, "ALLOW": 2}[m["action"]]
        if action == 0:
            action = {"zone_intrusion": -1, "zone_unknown": -2, "monitor_loss": -3}.get(m["reason"], 0)
        monitor = (m["seq"], m["sample_ms"], action, m["scale"])
    if t is not None and t.get("expired"):
        target = (t["seq"], t["sample_ms"], -1, *([0.] * 6))
    elif t is not None:
        left, right = t["xyz"]
        side = snapshot.side if snapshot else "both"
        for name, p in zip(SIDES, (left, right)):
            if (name in active_sides(side)) != (p is not None):
                raise ProtocolError("实时目标与活动侧不匹配")
        empty = (0., 0., 0.)
        target = (t["seq"], t["sample_ms"], int(t["active"]), *(left or empty), *(right or empty))
    if skill != data["key"] and not (skill == "3" and operator == data["key"] == "SPACE"):
        skill = "."
    if skill != ".":
        key = " " if operator == "SPACE" else operator if operator in ("Q", "3") else "."
    action = 0 if skill == "." else ord(" " if skill == "SPACE" else skill)
    pause, segment = (snapshot.pause_id, snapshot.segment_id) if snapshot else (0, 0)
    if data.get("also_slow") and key == " ":
        key = "!"
    if data.get("skill_slow") and action == 32:
        action = ord("!")
    return _EVENT.pack(now, ord(key), *monitor, *target, action, pause, segment, observed,
                       _tag(snapshot.side if snapshot else "both"))


@contextmanager
def _keys(fd):
    original = termios.tcgetattr(fd)
    try:
        tty.setcbreak(fd, termios.TCSANOW)
        mode = termios.tcgetattr(fd)
        mode[0] &= ~termios.IXON
        mode[6][termios.VMIN] = mode[6][termios.VTIME] = 0
        termios.tcsetattr(fd, termios.TCSAFLUSH, mode)
        yield
    finally:
        termios.tcsetattr(fd, termios.TCSAFLUSH, original)


def _key(fd, notify=None):
    # Never enqueue pasted input or a burst of key repeats. Stop wins over pause.
    raw = os.read(fd, 4096).upper()
    # Do not flush the unread tail. It may contain a stop.
    if b"Q" in raw:
        return "Q"
    if b" " in raw:
        return "SLOW_SPACE" if b"3" in raw else "SPACE"
    if raw in (b"R\n", b"R\r", b"R\r\n"):
        return "R_ENTER"
    if raw in (b"\r", b"\n"):
        return "ENTER"
    if raw and raw.strip(b"3") == b"":
        return "3"
    if len(raw) == 1 and chr(raw[0]) in _KEYS:
        return chr(raw[0])
    if raw and notify is not None:
        notify("未识别或一次收到多个字符。请切换英文输入法。接续用 R 加回车，其他指令单键。")
    return "."


class _ResumeLine:
    """A tty has no key-up. A held R alone must never start motion."""
    def __init__(self):
        self.pending = None

    def read(self, key, snapshot, now):
        if (not snapshot or snapshot.state != "PAUSED" or not snapshot.can_resume
                or not 0 <= now - snapshot.stamp_ms <= cfg.control_age_ms):
            self.pending = None
            return "." if key in ("R", "ENTER", "R_ENTER") else key
        token = snapshot.pause_id, snapshot.segment_id
        if self.pending and (self.pending[0] != token or now > self.pending[1]):
            self.pending = None
        if key == ".":
            return "."
        armed, self.pending = self.pending, None
        if key == "R":
            # Only editing a local line. No resume intent exists until Enter.
            self.pending = token, now + 2000
            return "."
        if key == "ENTER":
            return "R" if armed else "."
        return "R" if key == "R_ENTER" else key


def _stream_tip(state, reason, hand):
    if reason == "waiting_supervision":
        return "等待监督端处理当前状态。"
    if reason == "supervision_stale":
        return "监督状态过期，禁止推进。等待本地状态通道恢复。"
    if reason == "waiting_target":
        return "等待新输入。恢复后按 S 授权，再松开并按下手柄。" if hand else "等待本地目标更新。"
    if state == "BRAKING":
        return "制动中，等 PAUSED 再操作。Q 退出。"
    if state == "PAUSED":
        action = {
            "release_first": "核对停点和区域放行后按 1 解除手动暂停。",
            "monitor_loss": "等待区域监控恢复。",
            "waiting_clear": "区域净空尚未确认，不可接续。",
            "new_resume_required": "先等候放行，再由操作者重新输入 R 后回车。",
            "align_first": "松开手柄后按 T 对齐。" if hand else "确认输入恢复后按 T 对齐。",
            "waiting_neutral": "等待停稳和新的中立输入。",
            "press_R": "输入 R 后回车，回到 IDLE，保持原位。",
            "checkpoint_mismatch": "停点不符，请核实活动侧位置。",
        }.get(reason, "等待暂停条件更新。")
        return action + " Q 退出。"
    if state == "IDLE" and not hand:
        if reason == "waiting_monitor":
            return "等待监控就绪。"
        if reason == "bad_start":
            return "未启动，请核实停点和输入。Q 退出。"
        return "F / B 从当前停点另走完整一段，Q 退出。"
    return ""


def _watch_terminal(stack):
    fd, out = sys.stdin.fileno(), sys.stdout.fileno()
    if not (os.isatty(fd) and os.isatty(out)):
        raise RuntimeError("真实运行需要交互终端")
    watcher = select.poll()
    for number in (fd, out):
        watcher.register(number, select.POLLERR | select.POLLHUP | select.POLLNVAL)
    interrupted = []

    def stop(signum, frame):
        interrupted.append(signum)

    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP, signal.SIGQUIT, signal.SIGTSTP):
        stack.callback(signal.signal, sig, signal.signal(sig, stop))

    def check():
        if interrupted:
            raise ProtocolError(f"收到停止信号 {interrupted[0]}")
        if watcher.poll(0) or os.tcgetpgrp(fd) != os.getpgrp():
            raise ProtocolError("交互终端断开或不在前台")

    check()
    return fd, check


def _guard_zone(source, now, previous):
    if previous is not None and now - previous > cfg.zone_age_ms:
        raise ProtocolError(f"接管前区域监控断流，须恢复帧龄 ≤{cfg.zone_age_ms} ms 的有效判定")
    frame = source.sample(now, ".", None, "READY", stream=False)["monitor"]
    if frame is None:
        return previous
    if frame["action"] not in ("SLOW", "ALLOW") or not 0 <= now-frame["sample_ms"] <= cfg.zone_age_ms:
        raise ProtocolError(f"接管前区域禁止启动，{frame['reason']}，帧龄 {now-frame['sample_ms']} ms。"
                            f"须恢复放行或降速判定，帧龄 ≤{cfg.zone_age_ms} ms")
    return frame["sample_ms"]


def _first_zone(source, check):
    if source.zone is None:
        return None
    start = _ms()
    source.reset(start)
    while _ms() - start <= cfg.zone_wait_ms:
        check()
        now = _ms()
        if now > source.last:
            stamp = _guard_zone(source, now, None)
            if stamp is not None:
                return stamp
        time.sleep(cfg.period_ms / 1000.)
    raise ProtocolError(f"{cfg.zone_wait_ms} ms 内未收到有效区域判定，取消接管")


def _clear_hand(source, now):
    # Retain the live zone lease and both sequence counters. Any physical press
    # made before S must be followed by a genuine release and a new press.
    source.hand.clear(now)
    source.mapper = HandMapper(source.mapping, source.side)
    source.awaiting = None
    source.after_resume = now


def _status_writer(stack):
    """Reopen the Linux tty so O_NONBLOCK won't affect the native process."""
    out = sys.stdout.fileno()
    fd = os.open(f"/proc/self/fd/{out}", os.O_WRONLY | os.O_NONBLOCK | os.O_CLOEXEC | os.O_NOCTTY)
    stack.callback(os.close, fd)
    if not os.isatty(fd) or not os.path.samestat(os.fstat(out), os.fstat(fd)):
        raise ProtocolError("状态输出终端不匹配")

    def write(message):
        data = (message + "\n").encode("utf-8")
        try:
            return os.write(fd, data) == len(data)
        except OSError:
            # Terminal loss is independently checked by _watch_terminal.
            return False
    return write


def _base_sample(base, ready):
    # Only read the published sample. Network calls live outside supervision.
    try:
        return base.sample_ms()
    except RuntimeError as error:
        if not ready:
            raise ProtocolError(f"接管前底盘未确认静止，{error}") from error
        return {"base_moving": -1, "base_stale": -2}.get(getattr(error, "reason", ""), -3)


def _loop(child, controls, events, source, stream, fd, check, zone_ms, hold, write, task=None):
    base = getattr(source, "base", None)
    hand = stream and source.hand is not None
    runtime = task._runtime if task is not None else None
    start_pending = runtime is not None and not hold
    grasp_demo = runtime is not None and task._args.grasp_demo
    grasp_start_deadline = None

    def owner_call(call, *args):
        # A dead query client is irrelevant. If the actual owner is gone,
        # maintain the independent native watchdog while Q brakes and settles.
        if runtime is not None and task._cancelled and not args:
            return
        try:
            return call(*args)
        except (RuntimeError, OSError) as exc:
            if runtime is None or not ready:
                raise
            if not task._cancel_reason:
                task._cancel_reason = str(exc)
            task.cancel()
    resume_line = _ResumeLine()
    armed = ready = False
    latest = shown = first_stamp = snapshot = None
    warned = {}
    notices = get_logger("track")
    pending = ""
    def status(message):
        nonlocal pending
        pending = message

    log = get_logger("track", terminal=status)
    debug_at = 0
    start = _ms()
    deadline, beat, tick = start + cfg.review_ms, start, start
    next_ack = 0
    if zone_ms is not None:
        tick = max(tick, source.last + cfg.period_ms)
    with ExitStack() as stack:
        hint = ""
        while True:
            owner_call(check)
            if task is not None and not ready and task._cancelled:
                raise ProtocolError("接管前收到技能取消请求")
            # Drain snapshots, not events. Bound work if the sender malfunctions.
            for _ in range(64):
                try:
                    packet = events.recv(_STATUS_SIZE + 1)
                except BlockingIOError:
                    break
                if not packet:
                    raise ProtocolError("事件通道断开，未收到 END")
                if packet == b"FAULT":
                    raise ProtocolError("C++ 已报告会话中止，具体原因见活动侧记录")
                if packet == b"END":
                    if not ready:
                        raise ProtocolError("未收到 READY")
                    if snapshot is not None:
                        _speed_notices(snapshot, warned, notices)
                    return
                if packet == b"READY" and not ready:
                    now = _ms()
                    if zone_ms is not None and now - zone_ms > cfg.zone_age_ms:
                        raise ProtocolError(f"接管前区域监控断流，须恢复帧龄 ≤{cfg.zone_age_ms} ms 的有效判定")
                    if runtime is None:
                        stack.enter_context(_keys(fd))
                    if zone_ms is None:
                        source.reset(now)
                    elif hand:
                        _clear_hand(source, now)
                    ready = True
                    deadline = _ms() + cfg.first_status_ms
                    if grasp_demo:
                        grasp_start_deadline = deadline
                    if runtime is not None:
                        continue
                    if hold:
                        hint = "原位保持，等待自动结束。Q 提前结束。"
                    elif stream and not hand:
                        hint = ("除接续外用英文单键。F 正向 / B 反向，3 降速，1 解除限制，Q 退出。\n"
                                "空格暂停，等 PAUSED 后按 1，看到 press_R 输入 R 后回车，回到待命。")
                    else:
                        start_hint = "手柄保持稳定松开，按 S 授权后重新按下" if hand else "S 开始"
                        hint = (start_hint + "   3 降速  空格暂停  1 解除限制 " +
                                (" T 对齐 " if stream else "") + " R 加回车接续  Q 结束")
                    continue
                if not ready:
                    raise ProtocolError("接管前出现遥测")
                new = _display(packet, source.side)
                if (latest and (new[0] <= latest[0] or new[5] < latest[5])) or new[0] > _ms():
                    raise ProtocolError("遥测时间倒退或来自未来")
                if latest is None and zone_ms is not None:
                    first_stamp = new[0]
                latest = new
                snapshot = _snapshot(packet, new, source.side)
                if task is not None:
                    task._publish(snapshot)
                    if runtime is not None:
                        owner_call(runtime.publish, snapshot)
                deadline = latest[0] + cfg.telemetry_age_ms
            else:
                # Continue draining, checking terminal loss between batches.
                # Never dispatch from an obsolete snapshot or renew a stale lease.
                continue

            now = _ms()
            if child.poll() not in (None, 0):
                raise ProtocolError(f"子进程提前退出，返回码 {child.returncode}")
            if now > deadline:
                if not ready:
                    raise ProtocolError("等待接管超时")
                if latest is None:
                    raise ProtocolError(f"等待首帧遥测超时（{cfg.first_status_ms} ms）")
                raise SafetyStop(f"遥测超时（本地状态通道，帧龄 {now-latest[0]} ms > {cfg.telemetry_age_ms} ms），"
                                 "恢复本地回执并核实活动侧控制柜停稳、伺服和 EDG 状态后重新授权")
            if now >= beat:
                for sock in controls:
                    _control(sock, False)
                beat = now + cfg.heartbeat_ms
            if now >= tick:
                tick = now + cfg.period_ms
                if base is not None:
                    base_ms = _base_sample(base, ready)
                    # A new sample may have arrived since this loop read the clock.
                    now = max(now, _ms())
                if not ready and zone_ms is not None:
                    zone_ms = _guard_zone(source, now, zone_ms)
                elif latest is not None:
                    _, positions, scale, state, reason, consumed, direction = latest
                    if hand and snapshot is not None:
                        armed = snapshot.armed
                    if snapshot is not None:
                        _speed_notices(snapshot, warned, notices)
                    if log.debug_enabled and now >= debug_at:
                        notices.debug(f"t={latest[0]} ms scale={scale:.3f} TCP(mm)={positions}")
                        debug_at = now + 1000
                    if hint and write(hint):
                        hint = ""
                    if shown != (state, reason):
                        message = f"{state} {reason}"
                        if reason.startswith("base_"):
                            message += "  底盘静止条件失效，停稳后退出并复查，禁止本轮接续。"
                        elif not stream and state == "PAUSED":
                            if reason in ("press_R", "new_resume_required"):
                                message += "  需操作者输入 R 后回车接续。" if snapshot and snapshot.human_required else "  可请求接续。"
                            elif reason == "waiting_clear":
                                message += "  净空窗口未核定，禁止接续。" if not cfg.zone_clear_ms else "  等待连续净空。"
                        if stream and (tip := _stream_tip(state, reason, hand)):
                            message += "  " + tip
                        if hand and state == "IDLE" and not armed and not reason.startswith("waiting_"):
                            message += "\n按 S 授权接手，再松开并重新按下手柄。"
                        report_state(log, state, reason, scale, message)
                        shown = state, reason
                    # Retry only the current tty notice, never the file event.
                    if pending and write(pending):
                        pending = ""
                    paused = stream and state in ("BRAKING", "PAUSED")
                    if runtime is None:
                        key = _key(fd, write) if paused else _key(fd)
                    else:
                        key = "." if task._cancelled else owner_call(runtime.command, snapshot, now) or "."
                        if key not in (".", "Q", "SPACE", "R", "3", "1", "T", "S"):
                            raise ProtocolError("未知作业控制请求")
                        if key == "R" and (state != "PAUSED" or not snapshot.can_resume):
                            key = "."
                        if key == "T" and (not stream or state != "PAUSED" or not snapshot.pause_released):
                            key = "."
                        if key == "S" and (not hand or state != "IDLE" or armed or start_pending):
                            key = "."
                        # 启动只提交一次。复用帧等原因会让执行端拒绝该拍，不能无限保持 READY。
                        if grasp_start_deadline is not None:
                            if state != "READY":
                                grasp_start_deadline = None
                            elif not task._cancelled and (now >= grasp_start_deadline or reason == "bad_start"):
                                task._cancel_reason = f"空载演示未能离开 READY（{reason}），取消并交还"
                                task.cancel()
                                start_pending = False
                        if start_pending:
                            if now*1_000_000 >= task._review_until_ns or (base is not None and base_ms <= 0):
                                task._cancel_reason = "开始前授权过期或底盘静止条件已丢失"
                                task.cancel()
                            elif key in ("SPACE", "Q"):
                                # READY has no native pause token. Never defer
                                # an automatic start across a pause request.
                                if state == "READY":
                                    task._cancel_reason = "启动前收到停止请求"
                                    task.cancel()
                                start_pending = False
                            elif (first_stamp is None and key == "." and
                                  state == ("IDLE" if stream else "READY") and
                                  (not grasp_demo or snapshot.left.steady and snapshot.right.steady) and
                                  0 <= now - latest[0] <= cfg.control_age_ms):
                                if not task.start() and grasp_demo:
                                    task._cancel_reason = "空载演示启动请求未受理，取消并交还"
                                    task.cancel()
                                start_pending = False
                    if runtime is None and paused and key != ".":
                        if key == "Q":
                            write("终端收到 Q，等待退出结果。")
                        elif state == "BRAKING" or key in ("F", "B", "S") or (
                                key == "R" and reason != "press_R"):
                            write(f"终端收到 {key}。{_stream_tip(state, reason, hand)}")
                        else:
                            write(f"终端收到 {key}。请以状态提示为准。")
                    also_slow = key == "SLOW_SPACE"
                    if runtime is None:
                        key = resume_line.read("SPACE" if also_slow else key, snapshot, now)
                    operator = key
                    if task is not None:
                        key = task._dispatch(now, key)
                    # 过期状态不能产生运动意图。手动暂停、退出与真实区域判定仍可送达。
                    # C++ 独立按上次处理的状态时间制动，无需 Python 伪造空格。
                    fresh = now - latest[0] <= cfg.control_age_ms
                    if not fresh and key not in ("Q", "SPACE"):
                        key = "."
                    if first_stamp is not None and key in ("S", "F", "B", "T", "R"):
                        key = "."
                    data = source.sample(now, key, positions, state, stream=stream and fresh, scale=scale,
                                         consumed=consumed, direction=direction)
                    data["also_slow"] = also_slow
                    data["skill_slow"] = task is not None and task._combined_slow
                    if first_stamp is not None and data["monitor"] is not None:
                        monitor = data["monitor"]
                        if monitor["sample_ms"] < first_stamp:
                            if monitor["action"] == "PAUSE" and monitor["reason"] != "monitor_loss":
                                raise ProtocolError(f"接管时区域禁止启动，{monitor['reason']}，须恢复有效区域放行后重新授权")
                            data["monitor"] = None
                        else:
                            first_stamp = None
                    if hand:
                        if not fresh or state != "IDLE" or (data["target"] or {}).get("expired"):
                            armed = False
                        elif data["key"] == "S":
                            # Discard all hand edges and anchors seen before S.
                            _clear_hand(source, now)
                            armed = True
                            data["target"] = None
                        elif not armed and source.mapper.active:
                            data["target"] = None
                    if (base is not None or latest[0] >= next_ack or data["key"] != "." or
                            data["monitor"] is not None or data["target"] is not None):
                        owner_call(check)
                        if runtime is not None and task._cancelled and data["key"] != "Q":
                            data.update(key=task._dispatch(now, "."), target=None)
                        wire = _event(now, data, latest[0], snapshot,
                                      task._skill_key if task is not None else ".", operator)
                        if base is not None:
                            wire += struct.pack("=q", base_ms)
                        if events.send(wire) != len(wire):
                            raise ProtocolError("未完整发送操作包")
                        next_ack = latest[0] + cfg.sample_ms
            wait = min(beat, tick) - _ms()
            if wait > 0:
                time.sleep(wait / 1000.)


def _wait(child):
    try:
        return child.wait(timeout=cfg.cleanup_ms / 1000.)
    except subprocess.TimeoutExpired as exc:
        raise ProtocolError(f"等待子进程清理超时（{cfg.cleanup_ms} ms），未确认清理完成，请现场核对活动侧控制柜状态") from exc


def _new_session(session_id):
    """The worker creates its directory itself. Never consult a previous run."""
    if not (6 <= len(session_id) <= 19 and session_id.isascii() and session_id.isdecimal()):
        return None
    directory = ROOT / "data" / session_id
    try:
        directory.lstat()
    except FileNotFoundError:
        return directory
    except OSError:
        pass
    return None


_READ_FAILURES = {
    "feedback_timeout": "至少一侧有效反馈已超时，按最后一条新帧的首见时间计算，重复读取不续期",
    "no_fresh_feedback": "截止前未取得完整一致的新反馈",
    "late_read": "反馈读取超过截止时间",
    "snapshot_deadline": "选取快照时已超过本拍发令截止，请核对主机调度和最后一次预采耗时",
    "no_checked_feedback": "运行首拍尚无通过检查的完整新帧，未沿用接管前的读数",
    "feedback_pre_rc": "预采时 SDK 读取失败，请查看 feedback.csv 最后一行的三个返回码",
    "motion_frame_gap": "正式取样序号不连续，需区分预采已见与采集缺号",
    "feedback_pair_stamp": "两侧反馈未落在同一主机调度周期内",
}


def _counts(fields, total, part):
    """Missing counters in older records are unknown, never zero."""
    def count(key):
        if key not in fields:
            return "未记录"
        value = fields[key]
        if not value.isascii() or not value.isdecimal() or len(value) > 19:
            return "无效"
        return int(value)

    a, b = count(total), count(part)
    note = "（计数不一致）" if isinstance(a, int) and isinstance(b, int) and b > a else ""
    return f"{total}={a} {part}={b}{note}"


def _postcheck(fields, passed):
    state = fields.get("postcheck_state")
    detail = fields.get("postcheck_detail")
    labels = {"passed": "通过", "failed": "失败", "skipped": "未执行"}
    if state is None:
        verdict = "通过" if passed else "未通过或未执行（旧摘要未区分）"
    elif state not in labels or (state == "passed") != bool(passed):
        verdict = "记录异常，结果未确认"
    else:
        verdict = labels[state]
    text = "停后复核" + verdict
    if state in labels:
        text += f" postcheck_state={state}"
    if detail and detail != "none" and detail.isprintable():
        text += f" postcheck_detail={detail}"
    return text


def _fault_metrics(fields):
    """Only print bounded, finite measurements and native identifier tokens."""
    lines = []
    for label, names in (
            ("拒发条件", ("fault_metric", "fault_joint", "fault_actual", "fault_op", "fault_limit")),
            ("故障阶段", ("fault_stage", "disagree_deg", "disagree_joint", "settle_mask")),
            ("拒发帧速度（SDK 投影与位置差分分列）", ("rejected_speed_mm_s", "rejected_position_rate_mm_s",
                                           "rejected_peak_dq_deg_s", "rejected_z_mm")),
            ("双步速度特征", ("two_step_count", "first_two_step_slot", "rejected_two_step")),
            ("采集", ("feedback_timeout_ms", "missing_frames", "reused_slots", "combined_slots")),
            ("规划及发令上限 mm/s", ("plan_limit_mm_s", "command_limit_mm_s", "feedback_limit_mm_s")),
            ("jointVel 预警", ("feedback_warn_mm_s", "joint_warn_deg_s", "tcp_speed_warnings",
                             "joint_speed_warnings", "first_speed_warning_slot", "peak_jointvel_tcp_mm_s",
                             "peak_jointvel_deg_s")),
            ("任务评价", ("quality", "quality_state", "quality_peak_mm", "quality_goal_mm")),
            ("反馈时序", ("ctrl_prev_seq", "ctrl_seq", "ctrl_advance", "ctrl_dt_ms", "host_dt_ms")),
            ("跟踪", ("follow_reason", "follow_mm", "follow_limit_mm", "follow_deg", "follow_limit_deg", "follow_joint",
                     "match_slot", "follow_age_ms", "along_mm", "cross_mm")),
            ("轨迹投影", ("projected_slot", "projected_lag_ms", "projected_along_mm", "projected_cross_mm", "projected_mm")),
            ("已提交拍的预警统计", ("continuous_warn", "projected_slots", "discrete_warnings", "soft_warnings", "peak_soft_mm", "peak_read_skew_ms")),
            ("停后相对末次目标", ("post_error_mm", "post_max_deg", "post_worst_joint",
                             "post_dx_mm", "post_dy_mm", "post_dz_mm")),
            ("停后最近目标（仅按位置匹配）", ("post_nearest_slot", "post_nearest_back", "post_nearest_mm")),
            ("同步", ("send_skew_ms", "skew_limit_ms", "sync_wait_ms")),
            ("本轮", ("schema_version", "speed_mm_s", "plan_limit_mm_s", "command_limit_mm_s", "joint_command_deg_s", "first_leg_ms", "peak_pair_error_mm", "max_brake_measured_mm", "peak_measured_mm", "last_measured_z_mm", "peak_follow_mm", "peak_skew_ms", "slow_slots"))):
        tokens = []
        for name in names:
            value = fields.get(name)
            if value in (None, "", "none"):
                continue
            valid = len(value) <= 64 and value.isascii() and value.isprintable()
            if name in ("fault_stage", "fault_metric", "fault_op", "follow_reason", "quality", "quality_state"):
                valid = valid and all(c.isalnum() or c in "_+-|.," for c in value)
            elif name == "settle_mask":
                valid = valid and value.isdecimal() and 0 <= int(value) < 64
            else:
                try:
                    valid = valid and math.isfinite(float(value))
                except ValueError:
                    valid = False
            tokens.append(f"{name}={value if valid else '无效'}")
            if name == "settle_mask" and valid and int(value):
                # tracking::Steady::mask in src/track_plan.hpp.
                reasons = ("目标仍在变化", "关节位置偏差", "TCP 位置偏差", "TCP 速度",
                           "关节速度", "连续静止拍数不足")
                tokens.append("（停稳条件，非独立故障。" + "、".join(reason for i, reason in enumerate(reasons)
                                             if int(value) & (1 << i)) + "）")
        if tokens:
            lines.append(f"\n  {label} " + " ".join(tokens))
    return "".join(lines)


def _reference_detail(fields):
    """只展示同次 RPC 对。不把旧摘要里默认的六个零当作实测值。"""
    if "ref_limit_deg" not in fields:
        return "\n  接管前关节读数不一致。旧摘要未记录失败时的两组读数，无法确认轴号。"

    def six(key):
        values = tuple(map(float, fields[key].split()))
        if len(values) != 6 or not all(map(math.isfinite, values)):
            raise ValueError("关节记录无效")
        return values

    try:
        limit = float(fields["ref_limit_deg"])
        if not math.isfinite(limit) or limit <= 0:
            raise ValueError("阈值无效")
        for n in (1, 2):
            key = f"ref{n}_"
            mask = int(fields[key + "over_mask"])
            if not 0 <= mask < 64:
                raise ValueError("轴号无效")
            if not mask:
                continue
            actual, joint, delta = (six(key + k) for k in ("actual_rad", "joint_rad", "delta_deg"))
            for j, (a, b, d) in enumerate(zip(actual, joint, delta)):
                if (not math.isclose(math.degrees(a-b), d, abs_tol=1e-10) or
                        bool(mask & (1 << j)) != (abs(a-b) > math.radians(limit))):
                    raise ValueError("原始读数与差值不符")
            lines = [f"接管前第{n}次关节复核超限，差值按 actual − joint 计算，限值={limit:g}°"]
            for j in range(6):
                if mask & (1 << j):
                    lines.append(f"J{j+1} actual={math.degrees(actual[j]):.6f}° "
                                 f"joint={math.degrees(joint[j]):.6f}° 差={delta[j]:+.6f}°")
            return "\n  " + "\n  ".join(lines)
    except (KeyError, ValueError):
        pass
    return "\n  接管前关节读数不一致。原始记录缺失或无效，无法确认轴号。"


def _arm_detail(directory, program, side, fields=None):
    if fields is None:
        fields = _arm_fields(directory, program, side)
    reason = fields["reason"]
    names = ("committed", "edg_off_rc", "servo_off_rc", "logout_rc", "postcheck", "uncertain")
    values = {name: int(fields[name]) for name in names}
    if (not reason or not reason.isprintable() or values["committed"] < 0 or
            values["postcheck"] not in (0, 1) or values["uncertain"] not in (0, 1)):
        raise ValueError("摘要字段无效")
    text = f"{side} reason={reason} " + " ".join(f"{k}={v}" for k, v in values.items())
    text += "\n  " + _counts(fields, "send_attempts", "send_rc_zero")
    if reason == "reference_actual_mismatch":
        text += _reference_detail(fields)
    if reason == "reference_tcp_mismatch":
        n = 2 if "ref2_tcp_mm" in fields else 1
        text += (f"\n  第{n}次接管复核，actual 和 joint 回算的 TCP 距离 "
                 f"{fields.get(f'ref{n}_tcp_mm', '?')} mm，限值 {fields.get('ref_limit_mm', '?')} mm。")
    if reason == "peer_lost" and fields.get("fault_stage") == "enrollment":
        text += "\n  接管期间对侧进程已断开，本侧退出。请先查看对侧摘要。"
    if reason == "supervision_timeout":
        text += "\n  本地监督回执超时。请区分 EDG 反馈和 Python 处理状态。"
    if reason in _READ_FAILURES:
        text += "\n  C++ 读帧故障，" + _READ_FAILURES[reason]
    if reason == "motion_frame_gap":
        gap = fields.get("failed_feedback_gap_kind")
        if gap == "observed_between_slots":
            text += "\n  中间帧在预采出现，正式读已越过。未补发。"
        elif gap == "source_gap":
            text += "\n  包括预采在内均未看到中间帧，不能仅据此断言柜端或网络丢包。"
    if reason == "tcp_feedback_speed_mm_s":
        text += "\n  旧版按原始关节速度换算的 TCP 速度拒发。当前 track 仅作速度预警。"
        if fields.get("rejected_two_step") == "1":
            text += " 该帧六轴速度与两个相邻目标增量之和匹配，需对照柜内目标与实测。"
    stage = fields.get("failed_read_stage", "")
    if reason in _READ_FAILURES or stage not in ("", "none"):
        if not stage or not stage.isprintable() or not stage.isascii() or len(stage) > 64:
            stage = "未记录"
        text += f"  failed_read_stage={stage} " + _counts(fields, "failed_polls", "failed_repeats")
    text += _fault_metrics(fields)
    text += "\n  " + _postcheck(fields, values["postcheck"])
    # -99999 means the release call did not run (normal for shadow servo).
    cleanup = ("edg_off_rc", "servo_off_rc", "logout_rc")
    expected = cleanup if program == "track_live" else ("edg_off_rc", "logout_rc")
    if (values["uncertain"] or any(values[k] not in (0, -99999) for k in cleanup)
            or (values["committed"] and any(values[k] != 0 for k in expected))):
        text += "  清理未确认，请现场核实"
    # Preserve both native reasons. A broken barrier is often a consequence of
    # the fault on the other arm, and never proves which arm failed first.
    rank = 0
    if reason in _READ_FAILURES:
        rank = -1
    elif reason in {"peer_lost", "interrupted", "interrupted_stop", "cancelled_before_start"}:
        rank = 2
    elif reason in {"complete", "operator_quit"}:
        rank = 3
    elif (reason.startswith(("peer_", "track_pair_", "python_")) or
          reason in {"display_disconnected", "event_link", "unknown_error"}):
        rank = 1
    return rank, text


def _match_review(directory, review):
    if (directory is None or not stat.S_ISDIR(directory.parent.lstat().st_mode) or
            _read_record(directory / "track.txt", len(review)) != review):
        raise ValueError("授权记录不匹配")


class PreloginError(ProtocolError):
    """Active workers explicitly reported failure before constructing an SDK client."""


def _prelogin_failure(directory, binary, review, selection="both"):
    try:
        _match_review(directory, review)
        reasons = []
        for side in active_sides(selection):
            folder = directory / side
            if {p.name for p in folder.iterdir()} != {"prelogin.txt"}:
                return None
            line = _read_record(folder / "prelogin.txt", 256).decode("ascii")
            program, arm, reason = line.split()
            if (program != binary.name or arm != side or not line.endswith("\n")
                    or not reason.replace("_", "").isalnum()):
                return None
            reasons.append(f"{side} {reason}")
    except (OSError, ValueError):
        return None
    return (f"本轮 {directory.name} {selection} 在 C++ 登录前退出，未启 EDG、未接管伺服。"
            + "，".join(reasons))


def _diagnostics(directory, binary, review, details, failure, *, released=False, receipts=None, selection="both"):
    rows, stops, reference = [], [], []
    try:
        _match_review(directory, review)
    except (OSError, ValueError):
        heading = ("会话目录已存在或不可核验，未引用旧记录" if directory is None else
                   f"会话 {directory.name} 无可核验的本轮记录，无法从摘要确认清理状态")
    else:
        heading = f"本轮运行失败，C++ 记录 {directory.name}"
        for side in active_sides(selection):
            try:
                fields = _arm_fields(directory, binary.name, side, selection=selection)
                rows.append(_arm_detail(directory, binary.name, side, fields))
                if fields["reason"] in ("reference_actual_mismatch", "reference_tcp_mismatch"):
                    reference.append(rows[-1][1].split("\n  故障阶段")[0])
                if reason := stop_reason(fields):
                    stops.append(reason)
            except (OSError, ValueError, KeyError):
                cleanup = "独立回执已核实交还" if released else "清理状态未知"
                rows.append((4, f"{side} 本轮摘要缺失或无效，{cleanup}"))
    for side, facts in (receipts or {}).items():
        trigger = stop_reason(facts)
        if trigger and not any(s.startswith(side + " ") for s in stops):
            stops.append(trigger)
            rows.append((0, "独立回执 " + trigger))
    lines = [text for _, text in sorted(rows)]
    message = "\n".join([heading, *lines, *details])
    if not stops and isinstance(failure, SafetyStop):
        stops.append(str(failure))
    if stops:
        summary = " / ".join(stops)
        if directory is not None:
            summary += f"（会话 {directory.name}）"
        if not released:
            summary += "。清理未确认"
        return SafetyStop(message, summary=summary)
    # Keep raw evidence in the file and API. Show root cause and session only once.
    cause = next((row.splitlines()[0] for rank, row in sorted(rows) if rank <= 0), details[0])
    if reference:
        cause = "\n".join(reference)
    return ProtocolError(message, summary=f"{heading}。{cause}。请核实活动侧控制柜停稳、伺服和 EDG 状态")


def _confirm_release(directory, binary, controls, rc, receipts, selection="both"):
    """Every selected arm must attest to the session after its worker exits."""
    selected = active_sides(selection)
    import fcntl
    if directory is None or rc not in (0, 2) or len(controls) != len(selected):
        raise ProtocolError("无本轮正常退出或清理回执")
    name = binary.name
    if name not in ("track_shadow", "track_live"):
        raise ProtocolError("未知接管程序")
    identity = f"{directory.name} {name} {cfg.digest} {selection}"
    servo = "0" if name == "track_live" else "-99999"
    unused, invalid = [], []
    for side, channel in zip(selected, controls):
        try:
            packet = channel.recv(2049, socket.MSG_DONTWAIT)
        except OSError:
            invalid.append(side)
            continue
        prefix = f"RELEASE-2 {identity} {side} "
        if not packet.startswith(prefix.encode()) or len(packet) > 2048:
            invalid.append(side)
            continue
        status, _, facts = packet.partition(b"\n")
        if facts:
            lines = facts.decode("ascii").splitlines()
            fields = dict(line.split("=", 1) for line in lines)
            if (len(fields) != len(lines) or not facts.endswith(b"\n")
                    or not {"reason", "first_failure_side", "first_layer_stop"} <= fields.keys()):
                invalid.append(side)
                continue
            receipts[side] = dict(fields, side=side, result="aborted" if rc else "stopped")
        if rc == 2 and packet == (prefix + "prelogin").encode():
            unused.append(side)
        elif status != (prefix + f"{servo} 0 0 0 passed").encode():
            invalid.append(side)
    if invalid:
        raise ProtocolError(f"{','.join(invalid)} 本轮停伺服、EDG、注销或停后复核回执无效")
    if unused and len(unused) != len(selected):
        raise ProtocolError("双臂登录阶段不一致")
    # Process death releases flock but never creates an ownership receipt.
    # Reacquire the same directory lock to close the check/unlink race.
    fd = os.open(directory.parent, os.O_RDONLY | os.O_NOFOLLOW | os.O_DIRECTORY)
    try:
        fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        if _read_record(directory.parent / ".track-owner", 256) != (identity + "\n").encode():
            raise ProtocolError("本轮占用标记不匹配")
        os.unlink(".track-owner", dir_fd=fd)
        os.fsync(fd)
    finally:
        os.close(fd)
    return "prelogin" if unused else "released"


def _review_fd(review):
    with tempfile.TemporaryFile() as tmp:
        tmp.write(review)
        tmp.seek(0)
        # A separate read-only description starts at offset zero. No payload
        # in argv or environment, and no writable descriptor in the child.
        return os.open(f"/proc/self/fd/{tmp.fileno()}", os.O_RDONLY | os.O_CLOEXEC)


def run(binary: Path, review: bytes, session_id: str, source: TrackInputs, stream: bool, *, task=None, side="both"):
    """The service passes the verified reservation into the native child."""
    selected = active_sides(side)
    if source.side != side or (task is not None and task.side != side):
        raise ProtocolError("活动侧与本轮输入或任务不一致")
    with ExitStack() as stack:
        runtime = task._runtime if task is not None else None
        if runtime is None:
            # Retained for the standalone PTY fixture. Production workers
            # independently require a matching reservation descriptor.
            fd, check = _watch_terminal(stack)
            write = _status_writer(stack)
        else:
            fd, check = None, runtime.check
            write = lambda message: True  # service status comes from the native snapshot
            check()
        channels = []
        peers = []
        for _ in range(len(selected)+1):
            parent, peer = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
            channels.append(stack.enter_context(parent))
            peers.append(stack.enter_context(peer))
            parent.setblocking(False)
        controls, events = channels[:-1], channels[-1]
        review_fd = _review_fd(review)
        stack.callback(os.close, review_fd)
        fds = tuple(s.fileno() for s in peers)
        active = dict(zip(selected, fds[:-1]))
        args = [str(binary), side, "xyz", session_id, *(str(active.get(s, -1)) for s in SIDES),
                "track4", cfg.digest, str(fds[-1]), str(review_fd)]
        hold = task is not None and task.case == "HOLD"
        if runtime is None and stream and isinstance(source.hand, StreamInput):
            print("技能输入须在 IDLE 发送新中立帧，授权后重新激活。", flush=True)
        elif runtime is None and stream and source.hand is not None:
            print("接管前确认手柄稳定发送松开帧，保持松开直至按 S 授权。", flush=True)
        zone_ms = _first_zone(source, check)
        if getattr(source, "base", None) is not None:
            _base_sample(source.base, False)
        check()
        directory = _new_session(session_id)
        if task is not None:
            if directory is None or task._cancelled:
                raise ProtocolError("会话目录已存在或接管已取消")
        env = dict(_ENV, JAKA_RECORD="1") if os.getenv("JAKA_RECORD") == "1" else _ENV
        passed = *fds, review_fd
        if runtime is not None:
            runtime.bind(session_id, review)
            env = dict(env, JAKA_STATION_FD=str(runtime.lease_fd), JAKA_STATION_TOKEN=runtime.token)
            passed += (runtime.lease_fd,)
            check()
            if _now() >= task._review_until_ns:
                raise ProtocolError("接管确认已过期")
        for sock in controls:
            _control(sock, False)
        if task is not None:
            task._session_id = session_id
            task._release_verified = False
        child = subprocess.Popen(args, cwd=ROOT, env=env, pass_fds=passed)
        failure = None
        try:
            for peer in peers:
                peer.close()
            _loop(child, controls, events, source, stream, fd, check, zone_ms, hold, write, task)
        except BaseException as exc:
            failure = exc
            for sock in controls:
                try:
                    _control(sock, True)
                except (OSError, ProtocolError):
                    pass
        # No further commands after END or the last stop. Leave the receive
        # half open until the worker has exited and RELEASE-2 is verified.
        for sock in controls:
            try:
                sock.shutdown(socket.SHUT_WR)
            except OSError:
                pass
        # A worker writes its summary *after* SDK cleanup. Collect it only once
        # the active workers have exited or the original bounded wait has expired.
        details = []
        if failure is not None:
            why = "主动中断（Ctrl+C）" if isinstance(failure, KeyboardInterrupt) else str(failure)
            details.append("Python 监督端 " + (why or type(failure).__name__))
        rc = None
        try:
            rc = _wait(child)
            if rc:
                details.append(f"运动子进程退出异常，返回码 {rc}")
        except (OSError, ProtocolError) as exc:
            details.append(str(exc))
        release, receipts = None, {}
        try:
            release = _confirm_release(directory, binary, controls, rc, receipts, side)
        except (OSError, ValueError, ProtocolError) as exc:
            details.append(f"未核实活动侧交还，禁止重新接管，请现场核对活动侧控制柜状态。{exc}")
        if task is not None:
            task._release_verified = release in ("released", "prelogin")
        if release and rc == 2 and (failure is None or isinstance(failure, Exception)):
            startup = _prelogin_failure(directory, binary, review, side)
            if startup:
                raise PreloginError(startup) from None
        if task is not None and child.returncode is not None:
            try:
                _match_review(directory, review)
                records = {s: _arm_fields(directory, binary.name, s, selection=side) for s in selected}
                for s, fields in records.items():
                    report_evidence(get_logger("track"), directory, s, fields)
                task._record(*(records.get(s) for s in SIDES))
            except (OSError, ValueError, KeyError) as exc:
                details.append(f"本轮活动侧摘要无法核验 {exc}")
        if details:
            error = _diagnostics(directory, binary, review, details, failure,
                                 released=release == "released", receipts=receipts, selection=side)
            if isinstance(error, SafetyStop):
                raise error from failure
            if isinstance(failure, KeyboardInterrupt):
                raise KeyboardInterrupt(str(error)) from failure
            if failure is not None and not isinstance(failure, Exception):
                raise failure
            raise error from failure
