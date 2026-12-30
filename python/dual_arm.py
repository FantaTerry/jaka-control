"""活动侧跟踪技能。构造任务不连接设备，现场接管由工位执行进程的主线程完成。"""
from dataclasses import dataclass, replace
import math
from pathlib import Path
import threading
import time
from types import SimpleNamespace
from typing import Optional

from .external_path import parse_trajectory
from .track_config import cfg, validate_speed
from .track_inputs import StreamInput
from .track_snapshot import SIDES, active_sides
from .safety import report_failure


@dataclass(frozen=True)
class Feedback:
    """实测值。host_ns 与 first_seen_ns 属于本机，柜端时钟仅在本臂内可比。"""
    host_ns: int
    first_seen_ns: int
    controller: tuple  # 秒、纳秒、8 位序号
    q_rad: tuple
    dq_rad_s: tuple
    wrench: tuple      # EDG torqSensor，N 和 N·m
    tcp_mm: tuple      # 实测关节正解，base_link
    steady: bool
    tcp_speed_warnings: int = 0
    joint_speed_warnings: int = 0


@dataclass(frozen=True)
class Snapshot:
    """活动侧提交后的快照。未选侧为 None，反馈先于本拍目标。"""
    stamp_ms: int
    state: str
    reason: str
    scale: float
    consumed_ms: int
    left: Optional[Feedback]
    right: Optional[Feedback]
    left_goal_mm: Optional[tuple]
    right_goal_mm: Optional[tuple]
    progress: float
    pause_id: int
    segment_id: int
    pause_released: bool
    aligned: bool
    armed: bool
    neutral: bool
    can_resume: bool = False
    human_required: bool = False
    restrictions: int = 0
    side: str = "both"

    @property
    def age_ms(self):
        return time.monotonic_ns() // 1_000_000 - self.stamp_ms


@dataclass(frozen=True)
class ArmResult:
    reason: str
    committed: int
    sends: int
    released: bool  # 该侧摘要中的清理结果。会话交还另看 MotionResult.released。
    settled: bool
    actual_rad: tuple
    target_rad: tuple
    error_mm: Optional[float]
    error_deg: Optional[float]
    # 缺帧数和复用拍数独立统计。旧记录没有该字段时返回 None。
    missing_frames: Optional[int] = None
    reused_slots: Optional[int] = None
    combined_slots: Optional[int] = None
    quality: str = "not_applicable"
    quality_state: str = "unavailable"
    quality_peak_mm: Optional[float] = None
    quality_goal_mm: Optional[float] = None
    tcp_speed_warnings: Optional[int] = None
    joint_speed_warnings: Optional[int] = None


@dataclass(frozen=True)
class MotionResult:
    status: str
    session_id: Optional[str] = None
    message: str = ""
    left: Optional[ArmResult] = None
    right: Optional[ArmResult] = None
    release_verified: Optional[bool] = None
    side: str = "both"

    @property
    def released(self):
        return self.release_verified is True

    @property
    def settled(self):
        return all((arm := getattr(self, name)) is not None and arm.settled for name in active_sides(self.side))

    @property
    def reached(self):
        return self.status == "REACHED"


def _arm_result(fields, live, speed_mm_s):
    if ("level" in fields or fields.get("schema_version") != str(cfg.schema_version)
            or fields.get("config_sha256") != cfg.digest
            or float(fields.get("speed_mm_s", "nan")) != speed_mm_s):
        raise ValueError("技能配置与本轮记录不符")
    committed, sent, ok = (int(fields[k]) for k in ("committed", "send_attempts", "send_rc_zero"))
    released = (fields["uncertain"] == fields["edg_off_rc"] == fields["logout_rc"] == "0"
                and fields["servo_off_rc"] == ("0" if live else "-99999"))
    actual = tuple(map(float, fields.get("post_actual_rad", "").split()))
    target = tuple(map(float, fields.get("post_target_rad", "").split()))
    mm = float(fields["post_error_mm"]) if "post_error_mm" in fields else None
    deg = float(fields["post_max_deg"]) if "post_max_deg" in fields else None
    settled = (fields["postcheck"] == "1" and fields["postcheck_state"] == "passed"
               and fields["postcheck_detail"] == "none" and fields["settle_mask"] == "0"
               and committed > cfg.baseline_slots and len(actual) == len(target) == 6
               and all(abs(math.degrees(a-b)) <= cfg.post_deg for a, b in zip(actual, target))
               and mm is not None and 0 <= mm <= cfg.post_mm
               and deg is not None and 0 <= deg <= cfg.post_deg)
    counts = {k: int(fields[k]) for k in ("missing_frames", "reused_slots", "combined_slots",
                                           "tcp_speed_warnings", "joint_speed_warnings") if k in fields}
    quality = fields.get("quality_state", "unavailable")
    result = ArmResult(fields["reason"], committed, sent, released, settled, actual, target, mm, deg,
                       **counts, quality=fields.get("quality", "not_applicable"), quality_state=quality,
                       quality_peak_mm=float(fields["quality_peak_mm"]) if quality != "unavailable" else None,
                       quality_goal_mm=float(fields["quality_goal_mm"]) if quality != "unavailable" else None)
    valid = (fields["result"] == "stopped" and fields["interrupted"] == "0" and
             int(fields.get("active_committed", -1)) == committed and
             ok == sent == (committed if live else 0) and released and settled)
    return result, valid


class MotionTask:
    """一次性任务。控制请求返回 True 仅表示已受理，执行结果以新快照和 wait() 为准。"""

    def __init__(self, args):
        self._args = args
        self._runtime = None
        self._review_until_ns = 0
        self._cancel_reason = ""
        self._side = getattr(args, "side", "both")
        self._sides = active_sides(self._side)
        self._condition = threading.Condition()
        self._latest = self._pending = self._session_id = self._result = None
        self._reports = (None, None)
        self._valid = self._started = self._cancelled = self._ending = False
        self._quit_sent = False
        self._skill_key = "."
        self._release_verified = None
        self._combined_slow = self._queued_slow = False

    def describe(self):
        """返回任务参数，既不采集反馈，也不打开手柄或区域管道。"""
        from .trajectory import setup
        plan, path = setup(self._args)
        return dict(case=self.case, speed_mm_s=self.speed_mm_s, side=self.side, zone=self._args.zone,
                    plan=path or plan)

    def wait(self) -> MotionResult:
        """主线程中预检、人工确认、运行及退出复核。重复 wait 只读结果，不重跑。"""
        from . import trajectory
        with self._condition:
            if self._result:
                return self._result
            if self._started or threading.current_thread() is not threading.main_thread():
                raise RuntimeError("只能在主线程启动一次技能监督")
            self._started = True
        try:
            if self._cancelled:
                result = MotionResult("CANCELLED", message="接管前取消")
            else:
                result = trajectory.run(self._args, task=self)
        except (OSError, RuntimeError, ValueError, KeyboardInterrupt) as exc:
            status = "CANCELLED" if self._cancelled and not self._session_id else "FAILED"
            if status == "FAILED":
                report_failure(trajectory.log, exc)
            result = MotionResult(status, self._session_id, str(exc), *self._reports)
        except BaseException:
            self._finish(MotionResult("FAILED", self._session_id, "监督异常中止", *self._reports))
            raise
        if result.status == "CANCELLED" and result.message:
            trajectory.log.info(f"任务取消，{result.message}")
        return self._finish(result)

    def _finish(self, result):
        result = replace(result, side=self.side, release_verified=self._release_verified)
        with self._condition:
            self._result = result
            self._condition.notify_all()
        return result

    @property
    def result(self) -> Optional[MotionResult]:
        return self._result

    @property
    def mode(self):
        return self._args.mode

    @property
    def side(self):
        return self._side

    @property
    def speed_mm_s(self):
        return self._args.speed_mm_s

    @property
    def zone(self):
        return self._args.zone

    @property
    def case(self):
        return self._args.case

    def snapshot(self) -> Optional[Snapshot]:
        """取最后一次快照。可能已过期，结束后保留作记录。"""
        return self._latest

    def next_snapshot(self, after_ms=0, *, timeout=None) -> Optional[Snapshot]:
        """技能线程等待比 after_ms 新的快照。结束或超时且无新快照时返回 None。"""
        with self._condition:
            self._condition.wait_for(lambda: self._result is not None or
                                     (self._latest is not None and self._latest.stamp_ms > after_ms),
                                     timeout)
            snap = self._latest
            return snap if snap and snap.stamp_ms > after_ms else None

    def _publish(self, snap):
        if snap.side != self.side:
            raise ValueError("实时快照与任务活动侧不符")
        with self._condition:
            self._latest = snap
            self._condition.notify_all()

    def _request(self, code, states):
        # One intent per acknowledged state. Never defer a motion intent across
        # a pause, a new segment, a stale display, or another pending request.
        with self._condition:
            s = self._latest
            if (self._result or self._cancelled or self._ending or not s or s.state not in states
                    or (code != "SPACE" and (self._pending or not 0 <= s.age_ms <= cfg.control_age_ms))):
                return False
            if code == "R" and (not s.can_resume or s.human_required or not s.pause_released or (self._args.case == "STREAM" and not s.aligned)):
                return False
            if code == "S" and s.armed:
                return False
            if code == "T" and (not s.pause_released or self._args.case != "STREAM"):
                return False
            if code == "SPACE" and self._pending and self._pending[0] == "3":
                self._queued_slow = True
            self._pending = (code, s)
            return True

    def start(self):
        return self._request("S", ("IDLE",) if self._args.case == "STREAM" else ("READY",))

    def pause(self):
        return self._request("SPACE", ("READY", "RUNNING", "RESUMING", "IDLE", "PAUSED"))

    def slow(self):
        return self._request("3", ("READY", "RUNNING", "RESUMING", "IDLE"))

    def release(self):
        """只解除本技能的限制。暂停期间保留慢速，恢复另请求。"""
        return self._request("1", ("READY", "RUNNING", "RESUMING", "IDLE", "PAUSED"))

    def align(self):
        return self._request("T", ("PAUSED",))

    def resume(self):
        return self._request("R", ("PAUSED",))

    def cancel(self):
        """请求活动侧受控结束。退出及停稳确认仍以 wait() 为准。"""
        with self._condition:
            if self._result:
                return False
            self._cancelled = True
            return True

    def finish(self):
        """STREAM 在已停稳的 IDLE 主动结束会话，不声称到达外部任意目标。"""
        with self._condition:
            s = self._latest
            if (self._args.case != "STREAM" or self._result or self._cancelled or not s
                    or s.state != "IDLE" or not all(getattr(s, name).steady for name in self._sides)
                    or not 0 <= s.age_ms <= cfg.control_age_ms):
                return False
            self._ending = True
            return True

    def update(self, left_mm=None, right_mm=None, *, active, sample_ms):
        """只传活动侧的采样。单右臂用 right_mm=，双臂须同步。"""
        source = self._args.hand
        if not isinstance(source, StreamInput):
            raise RuntimeError("仅 stream() 的内存输入接受 update()")
        if self._result or self._cancelled or self._ending or not self._latest:
            return False
        return source.put(left_mm, right_mm, active=active, sample_ms=sample_ms)

    def _dispatch(self, now, operator):
        # Encode the same native control enum used by the CLI. Never write
        # terminal input. A manual stop/pause always preempts a skill intent.
        with self._condition:
            self._skill_key = "."
            self._combined_slow, self._queued_slow = self._queued_slow, False
            intent, self._pending = self._pending, None
            if operator == "Q" and not self._cancelled:
                s = self._latest
                self._ending = self.case == "STREAM" and s.state == "IDLE" and s.segment_id > 0
                self._cancelled = not self._ending
            if self._cancelled or self._ending:
                if self._quit_sent:
                    return "."
                self._quit_sent = True
                return "Q"
            if intent is None:
                return operator
            code, old = intent
            if code == "SPACE":
                self._skill_key = code
                return "SPACE"
            if operator == "SPACE":
                if code == "3":
                    self._skill_key = "3"
                return "SPACE"
            s = self._latest
            if (not 0 <= now - old.stamp_ms <= cfg.control_age_ms or s.state != old.state
                    or s.pause_id != old.pause_id or s.segment_id != old.segment_id):
                return operator
            if code == "R" and (not s.can_resume or s.human_required):
                return operator
            if code == "3" or (operator == "." and code in ("1", "R")):
                self._skill_key = code
            if "3" in (code, operator):
                return "3"
            return code if operator == "." else operator

    def _record(self, left, right):
        live = self._args.mode == "live"
        self._valid = False
        self._reports = (None, None)
        reports = {}
        valid = True
        for name, fields in zip(SIDES, (left, right)):
            if name not in self._sides:
                if fields is not None:
                    raise ValueError(f"未选侧 {name} 出现执行记录")
                continue
            if not fields or fields.get("side") != name or fields.get("selection") != self.side:
                raise ValueError(f"{name} 执行记录缺失或活动侧不符")
            reports[name], ok = _arm_result(fields, live, self.speed_mm_s)
            valid &= ok
        self._reports = reports.get("left"), reports.get("right")
        first = reports[self._sides[0]]
        self._valid = (valid and first.reason in ("complete", "operator_quit")
                       and all(r.reason == first.reason and r.committed == first.committed
                               for r in reports.values()))

    def _outcome(self):
        # Called only after END, normal child exit, and this session's records.
        if not self._valid or self._release_verified is not True:
            raise RuntimeError("活动侧发送、停稳或退出记录未通过复核")
        s = self._latest
        if self._cancelled:
            status = "CANCELLED"
        elif self.case == "STREAM" and self._ending:
            status = "ENDED"
        elif any(r and r.reason == "operator_quit" for r in self._reports):
            status = "CANCELLED"
        elif self.mode == "shadow":
            status = "PREVIEWED"
        elif self.case == "HOLD":
            status = "HELD"
        elif self.case in ("CARRY", "PAIR"):
            # Native complete requires measured convergence to the goal. The
            # best-effort UI can drop DONE. Cross-check it when available, but
            # never substitute a stale RUNNING sample for the shutdown audit.
            if s and s.state == "QUIT":
                raise RuntimeError("终点遥测与实测到达记录不一致")
            if s and s.state == "DONE":
                for name in self._sides:
                    arm, goal = getattr(s, name), getattr(s, name + "_goal_mm")
                    if s.progress < 1 or not arm.steady or math.dist(goal, arm.tcp_mm) > cfg.settle_mm:
                        raise RuntimeError(f"{name} 终点遥测与实测到达记录不一致")
            status = "REACHED"
        else:
            raise RuntimeError("缺少活动侧实测到达证据")
        return MotionResult(status, self._session_id, self._cancel_reason, *self._reports, release_verified=True, side=self.side)


@dataclass(frozen=True)
class DualArm:
    """默认双臂。单侧可构造和预检，现场隔离核定前不开放单侧接管。"""
    speed_mm_s: float
    mode: str = "shadow"
    zone: Optional[Path] = None
    side: str = "both"

    def __post_init__(self):
        active_sides(self.side)
        if self.mode not in ("shadow", "live"):
            raise ValueError("技能模式仅支持 shadow 或 live")
        object.__setattr__(self, "speed_mm_s", validate_speed(self.speed_mm_s))
        if self.zone is not None:
            object.__setattr__(self, "zone", Path(self.zone))

    def _task(self, case, path=None, hand=None, *, grasp_demo=False):
        if case in ("CARRY", "PAIR") and path is None:
            raise ValueError("CARRY 和 PAIR 需要显式路径")
        if isinstance(path, dict):
            path = parse_trajectory(path, case, speed_mm_s=self.speed_mm_s, side=self.side)
        elif path is not None:
            path = Path(path)
        return MotionTask(SimpleNamespace(mode=self.mode, speed_mm_s=self.speed_mm_s,
                                          zone=self.zone, case=case, path=path, hand=hand,
                                          side=self.side, grasp_demo=grasp_demo))

    def carry(self, path):
        """传 CARRY 轨迹文件路径或字典，位移相对本轮起点。"""
        return self._task("CARRY", path)

    def pair(self, path, *, grasp_demo=False):
        """传 PAIR 文件路径或字典，每个活动侧一组 base_link 绝对位置。"""
        return self._task("PAIR", path, grasp_demo=grasp_demo)

    def hold(self):
        """保持活动侧原位，无外部轨迹输入。"""
        return self._task("HOLD")

    def stream(self, *, hand=None):
        """传 hand FIFO 或由技能线程调用 update()。两种输入均要求重新授权和激活沿。"""
        return self._task("STREAM", hand=Path(hand) if hand is not None else StreamInput(side=self.side))
