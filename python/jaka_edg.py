"""仅用于双侧固定反馈观测。两个可执行文件均为 FEEDBACK_ONLY 构建。"""
import math
import re
import selectors
import signal
import socket
import struct
import subprocess
import sys
import threading
import time
from contextlib import ExitStack, contextmanager
from dataclasses import dataclass
from typing import Optional, Tuple

from .edg_link import _ENV, _ROOT, _control, _now, arm_fields, ProtocolError
from .safety import SafetyStop, stop_reason

_SIDES = ("left", "right")
_CHANNEL = socket.SOCK_SEQPACKET if sys.platform.startswith("linux") else socket.SOCK_STREAM
_FEEDBACK = struct.Struct("=qq24dq")
_Vec = Tuple[float, ...]


# 与原生 Args 的双侧静止观测参数一致，无外部调参或运动输入。
_HOLD = "41,1640,2,3"
_PROFILE = f"0={_HOLD}|1={_HOLD}|"


@dataclass(frozen=True)
class Feedback:
    side: str
    slot: int
    mono_ns: int
    q: _Vec
    ft: _Vec
    force_N: _Vec
    offset_mm: _Vec
    measured_mm: _Vec
    speed_mm_s: _Vec
    arrival_ns: int
    holding: bool

    @property
    def age_us(self):
        return (self.arrival_ns - self.mono_ns) / 1000


@dataclass
class Stream:
    frames: int = 0
    skipped: int = 0
    last: Optional[Feedback] = None

    def accept(self, side, packet):
        slot, stamp, *x, holding = _FEEDBACK.unpack(packet)
        arrival = _now()
        if slot < 0 or not 0 < stamp <= arrival or not all(map(math.isfinite, x)):
            raise ProtocolError("invalid feedback")
        if holding not in (0, 1) or (holding and any(x[21:])):
            raise ProtocolError("inconsistent hold status")
        if self.last and (slot <= self.last.slot or stamp <= self.last.mono_ns):
            raise ProtocolError("duplicate or reordered feedback")
        self.skipped += slot - (self.last.slot + 1 if self.last else 0)
        self.frames += 1
        self.last = Feedback(side, slot, stamp, tuple(x[:6]), tuple(x[6:12]), tuple(x[12:15]),
                             tuple(x[15:18]), tuple(x[18:21]), tuple(x[21:]), arrival, bool(holding))
        return self.last


@contextmanager
def _manual_interrupt():
    # A flag avoids reentrant locks in a signal handler. Restore application state.
    state = [False]
    main = threading.current_thread() is threading.main_thread()
    if main:
        previous = signal.getsignal(signal.SIGINT)
        def stop(signum, frame):
            state[0] = True
        signal.signal(signal.SIGINT, stop)
    try:
        yield state
    finally:
        if main:
            signal.signal(signal.SIGINT, previous)


def _pump(child, channels, streams, stopped, callback, deadline=None):
    buffers = {k: bytearray() for k in channels}
    with selectors.DefaultSelector() as selector:
        for side, sock in channels.items():
            sock.setblocking(False)
            selector.register(sock, selectors.EVENT_READ, side)
        next_beat = 0.
        stopping = False
        while selector.get_map():
            now = time.monotonic()
            if deadline is not None and now >= deadline:
                raise ProtocolError("观测超时，核对两柜 EDG 状态和注销结果，勿自动重试")
            request = stopped()
            if (request and not stopping) or now >= next_beat:
                stopping |= request
                for item in list(selector.get_map().values()):
                    try:
                        _control(item.fileobj, stopping)
                    except (BrokenPipeError, ConnectionResetError):
                        # Process status and the residual receive buffer are checked below.
                        pass
                next_beat = now + .1
            for item, _ in selector.select(.02):
                side, sock = item.data, item.fileobj
                try:
                    raw = sock.recv(_FEEDBACK.size)
                except BlockingIOError:
                    continue
                except ConnectionResetError:
                    raw = b""
                if not raw:
                    selector.unregister(sock)
                    if buffers[side]:
                        raise ProtocolError("truncated feedback")
                    continue
                buf = buffers[side]
                buf.extend(raw)
                if len(buf) >= _FEEDBACK.size:
                    feedback = streams[side].accept(side, buf[:_FEEDBACK.size])
                    del buf[:_FEEDBACK.size]
                    if callback is not None and not stopping:
                        callback(feedback)
            if child.poll() not in (None, 0):
                raise ProtocolError(f"C++ exited with status {child.returncode}")


def _exit_error(directory, mode):
    """仅用于本轮新建、子进程已退出的会话。退出状态和诊断都不授予执行权限。"""
    stops, details = [], []
    for side in _SIDES:
        try:
            if directory.resolve() != directory:
                raise ValueError("会话目录无效")
            fields = arm_fields(directory, mode, side, axes="hold")
            reason = fields["reason"]
            if (fields["profile"] != _PROFILE or fields["result"] not in ("stopped", "aborted")
                    or not reason or not reason.isprintable() or len(reason) > 256):
                raise ValueError("摘要无效")
            cleanup = " ".join(f"{key}={int(fields[key])}" for key in
                               ("servo_off_rc", "edg_off_rc", "logout_rc", "postcheck", "uncertain"))
            stop = stop_reason(fields)
            if stop:
                stops.append(f"{stop} {cleanup}")
            else:
                details.append(f"{side} reason={reason} {cleanup}")
            frame = fields.get("frame_detail", "")
            if frame and frame.isprintable():
                details.append(frame[:1024])
        except (OSError, KeyError, ValueError, RuntimeError):
            details.append(f"{side} 本轮摘要缺失或无效，清理状态未知")
    error = SafetyStop if stops else ProtocolError
    return error("\n".join([f"{mode} 失败 {directory}，请现场核对控制柜状态", *stops, *details]))


def _capture(program, key, count):
    """观测入口完成构建核验、现场确认后，监督固定周期的双臂回读。"""
    if type(program) is not str or program not in ("feedback", "edg_probe"):
        raise ValueError("仅允许 feedback 或 edg_probe")
    if not isinstance(key, str) or not re.fullmatch(r"[1-9][0-9]{5,18}", key):
        raise ValueError("观测会话编号无效")
    directory = _ROOT / "data" / key
    if directory.parent.resolve() != directory.parent:
        raise ProtocolError("观测目录异常")
    try:
        directory.lstat()
    except FileNotFoundError:
        pass
    else:
        raise ProtocolError("本轮观测目录已存在")
    streams = {side: Stream() for side in _SIDES}
    with _manual_interrupt() as stopped, ExitStack() as stack:
        channels, peers = {}, []
        for side in _SIDES:
            parent, peer = socket.socketpair(socket.AF_UNIX, _CHANNEL)
            channels[side] = stack.enter_context(parent)
            peers.append(stack.enter_context(peer))
            _control(parent, False)
        fds = tuple(p.fileno() for p in peers)
        args = ["./build/" + program, "both", "hold", key, *map(str, fds), _HOLD, _HOLD]
        child = subprocess.Popen(args, cwd=_ROOT, env=_ENV, pass_fds=fds,
                                 stdin=subprocess.DEVNULL)
        for peer in peers:
            peer.close()
        failure = None
        timeout = 15 if program == "feedback" else 48
        try:
            _pump(child, channels, streams, lambda: stopped[0], None, time.monotonic()+timeout)
        except ProtocolError as exc:
            failure = exc
        finally:
            for chan in channels.values():
                chan.close()
            try:
                rc = child.wait(timeout=5 if program == "feedback" else 10)
            except subprocess.TimeoutExpired as exc:
                raise ProtocolError("未确认 EDG 清理完成，现场核对两柜，勿自动重试") from exc
        if rc == 2:
            raise _exit_error(directory, program) from failure
        if failure:
            raise failure
        if rc or stopped[0]:
            raise ProtocolError(f"观测中断，C++ 返回 {rc}")
        for side, stream in streams.items():
            if stream.frames != count or stream.skipped or stream.last.slot != count-1:
                raise ProtocolError(f"{side} 监督接收不完整 {stream.frames}/{count}")
    return directory
