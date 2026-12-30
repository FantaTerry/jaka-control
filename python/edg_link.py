"""EDG 子进程共用的本地控制通道与退出后只读记录校验。"""
import os
import stat
import struct
import time
from pathlib import Path

_ROOT = Path(__file__).resolve().parents[1]
_ENV = {"HOME": "/home/admin", "LC_ALL": "C", "PATH": "/usr/bin:/bin"}
_CONTROL = struct.Struct("=qq")


def _now():
    return time.clock_gettime_ns(time.CLOCK_MONOTONIC)


class ProtocolError(RuntimeError):
    """A worker failed or the feedback stream could not be trusted."""

    def __init__(self, message, *, summary=""):
        super().__init__(message)
        self.summary = summary


def _control(sock, stop):
    msg = _CONTROL.pack(int(stop), _now())
    if sock.send(msg) != len(msg):
        raise ProtocolError("short control write")


def read_record(path, limit):
    # 故障诊断不得阻塞在 FIFO 上，也不跟随链接或读取未写完的大文件。
    if not stat.S_ISDIR(path.parent.lstat().st_mode):
        raise ValueError("记录目录无效")
    fd = os.open(path, os.O_RDONLY | os.O_NONBLOCK | os.O_NOFOLLOW | os.O_CLOEXEC)
    with os.fdopen(fd, "rb") as file:
        info = os.fstat(fd)
        if not stat.S_ISREG(info.st_mode) or info.st_nlink != 1 or not 0 < info.st_size <= limit:
            raise ValueError("记录文件无效")
        raw = file.read(limit + 1)
        if len(raw) != info.st_size:
            raise ValueError("记录文件大小发生变化")
        return raw


def arm_fields(directory, program, side, *, selection="both", axes="xyz"):
    if side not in ("left", "right") or selection not in (side, "both"):
        raise ValueError("摘要不属于活动侧")
    if not stat.S_ISDIR(directory.lstat().st_mode):
        raise ValueError("会话目录无效")
    raw = read_record(directory / side / "summary.txt", 64 * 1024)
    lines = raw.decode("utf8").splitlines()
    fields = dict(line.split("=", 1) for line in lines)
    if (not raw.endswith(b"\n") or len(fields) != len(lines) or fields["program"] != program
            or fields["side"] != side or fields["selection"] != selection or fields["axes"] != axes):
        raise ValueError("摘要不匹配")
    return fields
