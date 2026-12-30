"""Foreground consent belongs to the operator process, never a worker pipe."""
import os
import select
import sys
import termios
import threading
import time
import tty


def foreground(fd=None):
    """Return a stable terminal identity for this foreground process group."""
    if threading.current_thread() is not threading.main_thread():
        raise RuntimeError("授权须由前台主线程操作")
    try:
        fd = sys.stdin.fileno() if fd is None else fd
        out = sys.stdout.fileno()
        group = os.getpgrp()
        if (not os.isatty(fd) or not os.isatty(out) or
                os.tcgetpgrp(fd) != group or os.tcgetpgrp(out) != group):
            raise RuntimeError("确认需要同一前台交互终端")
        st = os.fstat(fd)
        if not os.path.samestat(st, os.fstat(out)):
            raise RuntimeError("输入输出终端不一致")
        return st.st_dev, st.st_ino, st.st_rdev, group
    except (OSError, ValueError, AttributeError) as exc:
        raise RuntimeError("交互终端不可用") from exc


def confirm_y(action, *, expires_ns=None):
    """Require a new Y then Enter. Reject bursts, bracketed paste and lost focus."""
    identity = foreground()
    fd = sys.stdin.fileno()
    saved = termios.tcgetattr(fd)

    def remaining():
        if foreground(fd) != identity:
            raise RuntimeError("前台终端发生变化，已取消")
        if expires_ns is None:
            return None
        delta = expires_ns - time.monotonic_ns()
        if delta <= 0:
            raise RuntimeError("授权已过期")
        return delta / 1e9

    try:
        remaining()
        tty.setcbreak(fd, termios.TCSAFLUSH)
        print(f"{action}，确认请单独按 Y 再回车，其他输入取消 > ", end="", flush=True)
        for keys in ((b"Y", b"y"), (b"\n", b"\r")):
            if not select.select([fd], [], [], remaining())[0]:
                raise RuntimeError("授权已过期")
            remaining()
            key = os.read(fd, 4096)
            if key not in keys:
                raise RuntimeError("已取消，拒绝非确认输入或粘贴")
            if key in (b"Y", b"y"):
                print("Y", end="", flush=True)
        if select.select([fd], [], [], 0)[0]:
            raise RuntimeError("检测到多余输入，已取消")
        remaining()
    except (OSError, EOFError, KeyboardInterrupt) as exc:
        raise RuntimeError("已取消") from exc
    finally:
        termios.tcsetattr(fd, termios.TCSAFLUSH, saved)
        print(flush=True)
