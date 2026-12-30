"""运行事件单向输出。没有设备依赖、运动回调或隐式的停止权限。"""
import atexit
from collections import OrderedDict
import fcntl
import math
import os
from pathlib import Path
import queue
import sys
import threading
import time

_DIRECTORY = Path(__file__).resolve().parents[1] / "logs"
_MAX_BYTES = 2 * 1024 * 1024
_BACKUPS = 3
_INTERVAL = 30.0
_DEBUG = {s.strip() for s in os.getenv("JAKA_DEBUG", "").split(",")}


def _append(line):
    # 多个工位进程可能同时写，持锁期间重新打开当前文件，轮转后不再写旧 inode。
    _DIRECTORY.mkdir(mode=0o700, exist_ok=True)
    fd = os.open(_DIRECTORY, os.O_RDONLY | os.O_DIRECTORY | os.O_NOFOLLOW)
    try:
        fcntl.flock(fd, fcntl.LOCK_EX)
        data = (line + "\n").encode("utf-8", "backslashreplace")
        path = _DIRECTORY / "robot.log"
        if path.exists() and path.lstat().st_size + len(data) > _MAX_BYTES:
            for i in range(_BACKUPS, 0, -1):
                old = path.with_suffix(f".log.{i-1}") if i > 1 else path
                if old.exists():
                    old.replace(path.with_suffix(f".log.{i}"))
        out = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_APPEND | os.O_NOFOLLOW | os.O_NONBLOCK, 0o600)
        with os.fdopen(out, "ab") as f:
            f.write(data)
    finally:
        os.close(fd)


def _terminal(line):
    # A blocked stderr must not hold the interpreter's buffered writer at exit.
    try:
        fd = sys.stderr.fileno()
    except (AttributeError, OSError):
        sys.stderr.write(line + "\n")
    else:
        os.write(fd, (line + "\n").encode("utf-8", "backslashreplace"))


class _Sink:
    """Each destination has its own bounded queue. Only consumers do I/O."""
    def __init__(self, write):
        self.write = write
        self.pending = queue.Queue(512)
        self.lock = threading.Lock()
        self.worker = None
        self.dropped = self.failed = 0
        self.first_stop = None

    def put(self, line, level="INFO"):
        if level == "SAFETY_STOP" and self.first_stop is None:
            self.first_stop = line
        try:
            if self.worker is None or not self.worker.is_alive():
                with self.lock:
                    if self.worker is None or not self.worker.is_alive():
                        thread = threading.Thread(target=self._drain, daemon=True, name="jaka-log")
                        thread.start()
                        self.worker = thread
            # Reserve space for failures and safety events when DEBUG floods.
            reserve = {"ERROR": 4, "SAFETY_STOP": 1, "flush": 0}.get(level, 16)
            if self.pending.qsize() < self.pending.maxsize - reserve:
                self.pending.put_nowait(line)
                return
        except Exception:
            pass
        # A failed thread launch and a queue overflow are both lost events.
        if level != "flush":
            with self.lock:
                self.dropped += 1

    def _drain(self):
        failed = False
        reported = 0
        while True:
            item = self.pending.get()
            if isinstance(item, threading.Event):
                item.set()
            else:
                try:
                    self.write(item)
                    # Coalesce an entire saturated interval at the low-water mark.
                    if self.dropped != reported and self.pending.qsize() <= self.pending.maxsize // 2:
                        total = self.dropped
                        self.write(f"[WARNING] log 队列已恢复，丢弃 {total-reported} 条，累计 {total} 条")
                        reported = total
                except Exception as exc:
                    self.failed += 1
                    if not failed and self is _file:
                        _console.put(f"[WARNING] log 文件写入失败（{type(exc).__name__}），终端继续输出")
                    failed = True
                else:
                    if failed and self is _file:
                        _console.put("[INFO] log 文件写入已恢复")
                    failed = False
            self.pending.task_done()


def _reset_sinks():
    # A forked child cannot use the parent's worker threads or queue locks.
    global _console, _file
    _console = _Sink(lambda line: _terminal(line))
    _file = _Sink(lambda line: _append(line))


_reset_sinks()
os.register_at_fork(after_in_child=_reset_sinks)


def statistics():
    """Per-process snapshot, available even if neither output is writable."""
    return {name: {"dropped": sink.dropped, "write_errors": sink.failed,
                   "first_stop": sink.first_stop, "queued": sink.pending.qsize()}
            for name, sink in (("terminal", _console), ("file", _file))}


@atexit.register
def flush(timeout=0.5):
    """Only for shutdown/tests. Never wait for a sink in a supervision loop."""
    deadline = time.monotonic() + timeout
    for sink in (_file, _console):
        if sink.worker is not None:
            done = threading.Event()
            sink.put(done, "flush")
            done.wait(max(0., deadline - time.monotonic()))


class Logger:
    def __init__(self, module, terminal=None):
        self.module = module
        self.terminal = terminal  # optional, already nonblocking operator tty
        self.debug_enabled = "*" in _DEBUG or module in _DEBUG
        self._active = {}
        self._recent = OrderedDict()

    def _emit(self, level, message, detail=""):
        try:
            flag = "!!! " if level == "SAFETY_STOP" else ""
            line = f"{flag}[{level}] {self.module} {message}"[:4096]
            stamp = time.strftime("%Y-%m-%d %H:%M:%S")
            _file.put(f"{stamp} {line}" + ("\n" + detail[:32768] if detail else ""), level)
            if self.terminal is None:
                _console.put(line, level)
            else:
                self.terminal(line)
        except Exception:
            pass

    def debug(self, message):
        if self.debug_enabled:
            self._emit("DEBUG", message)

    def info(self, message):
        self._emit("INFO", message)

    def _issue(self, level, message, detail=""):
        # Bound diagnostics without a recovery edge, even if sources interleave.
        # Sensors with changing values use condition() with a stable channel key.
        now = time.monotonic()
        key = (level, str(message)[:4096])
        last = self._recent.get(key)
        if last and now-last[0] < _INTERVAL:
            last[1] += 1
            return
        self._recent[key] = [now, 1]
        if len(self._recent) > 128:
            self._recent.popitem(last=False)
        if last:
            message = f"{message}（上个周期 {last[1]} 次）"
        self._emit(level, message, detail)

    def warning(self, message):
        self._issue("WARNING", message)

    def error(self, message, *, detail=""):
        self._issue("ERROR", message, detail)

    def safety_stop(self, message, *, detail=""):
        self._emit("SAFETY_STOP", message, detail)

    def condition(self, key, active, message, *, level="WARNING", recovery="已恢复",
                  occurrences=1, value=None, unit=""):
        """One stable channel per device/reason. A logger belongs to one run."""
        current = self._active.get(key)
        if not active:
            if current:
                self._active.pop(key, None)
                self.info(f"{key} {recovery}（累计 {current['count']} 次{_range(current)}）")
            return
        now = time.monotonic()
        if current is None:
            current = self._active[key] = {"stamp": now, "count": 0}
        count = current["count"]
        current["count"] += occurrences
        if type(value) in (int, float) and math.isfinite(value):
            current.setdefault("first", value)
            current["min"] = min(current.get("min", value), value)
            current["max"] = max(current.get("max", value), value)
            current.update(last=value, unit=unit)
        if count == 0 or now - current["stamp"] >= _INTERVAL:
            suffix = f"（持续，累计 {current['count']} 次{_range(current)}）" if count else ""
            self._emit(level, f"{message}{suffix}")
            current["stamp"] = now


def _range(values):
    if "first" not in values:
        return ""
    return "，首值 {first:g}，范围 {min:g} 至 {max:g}，末值 {last:g} {unit}".format(**values)


def get_logger(module, *, terminal=None):
    return Logger(module, terminal)
