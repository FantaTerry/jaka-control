"""Independent foreground terminal, no devices or live worker."""
import os
from pathlib import Path
import pty
import select
import signal
import sys
import time
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from python import permit


def attempt(chunks, *, expired=False, lost=False):
    pid, fd = pty.fork()
    if pid == 0:
        try:
            if lost:
                real = os.tcgetpgrp
                os.tcgetpgrp = lambda number: real(number)+1
            expiry = time.monotonic_ns() + (0 if expired else 2_000_000_000)
            permit.confirm_y("offline", expires_ns=expiry)
        except RuntimeError:
            os._exit(1)
        except BaseException:
            os._exit(2)
        os._exit(0)
    try:
        for chunk, marker in chunks:
            buf = b""
            while marker not in buf:
                assert select.select([fd], [], [], 3)[0], "prompt missing"
                data = os.read(fd, 1024)
                assert data, "child closed its terminal before prompting"
                buf += data
            os.write(fd, chunk)
        _, status = os.waitpid(pid, 0)
        assert os.WIFEXITED(status) and os.WEXITSTATUS(status) in (0,1), status
        return os.WEXITSTATUS(status) == 0
    finally:
        os.close(fd)
        try:
            if os.waitpid(pid, os.WNOHANG)[0] == 0:
                os.kill(pid, signal.SIGKILL)
                os.waitpid(pid, 0)
        except ChildProcessError:
            pass


def test():
    for key in (b"Y", b"y"):
        assert attempt([(key,b"> "), (b"\n",b"Y")])
    for raw in (b"N", b"\n", b"Y\n", b"YES", b"YY", b"Y\nS\n", b"\033[200~Y\n\033[201~", b"\x03", b"\x04"):
        assert not attempt([(raw,b"> ")]), raw
    assert not attempt([], expired=True)
    assert not attempt([], lost=True)
    with patch("os.isatty", return_value=False):
        try:
            permit.confirm_y("pipe")
            raise AssertionError("accepted non-tty")
        except RuntimeError:
            pass
    print("PASS foreground, single consent, paste, rejected, expired, EOF, interrupt, lost foreground, pipe")


if __name__ == "__main__":
    test()
