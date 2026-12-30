"""Passive Linux counters. No SDK, packet capture, sockets, or import-time sampling."""
from contextlib import contextmanager
import json
import os
from pathlib import Path
import select
import subprocess
import sys
import time


_NIC = ("rx_packets", "rx_bytes", "rx_errors", "rx_dropped", "rx_missed_errors",
        "rx_fifo_errors", "rx_over_errors", "rx_crc_errors", "rx_frame_errors",
        "tx_packets", "tx_bytes", "tx_errors", "tx_dropped", "tx_fifo_errors")
_UDP = ("InDatagrams", "NoPorts", "InErrors", "OutDatagrams", "RcvbufErrors",
        "SndbufErrors", "InCsumErrors", "IgnoredMulti", "MemErrors")
_PORTS = {"left": 10011, "right": 10010}


def _read(path):
    return Path(path).read_text(encoding="ascii")


def _count(value, base=10):
    n = int(value, base)
    if n < 0:
        raise ValueError("negative counter")
    return n


def _udp_totals(text):
    lines = [line.split()[1:] for line in text.splitlines() if line.startswith("Udp:")]
    if len(lines) != 2 or not lines[0] or len(lines[0]) != len(lines[1]):
        raise ValueError("missing or inconsistent Udp header/values")
    return dict(zip(lines[0], map(_count, lines[1])))


def _sockets(text):
    """Queues are hex byte counts in one column. Drops and inode are decimal."""
    lines = text.splitlines()
    if not lines or not {"local_address", "tx_queue", "rx_queue", "inode", "drops"} <= set(lines[0].split()):
        raise ValueError("missing UDP socket header or drops column")
    result = {port: [] for port in _PORTS.values()}
    for line in lines[1:]:
        fields = line.split()
        if not fields:
            continue
        if len(fields) < 13 or ":" not in fields[1]:
            raise ValueError("incomplete UDP socket row")
        port = _count(fields[1].rsplit(":", 1)[1], 16)
        if port in result:
            tx, rx = fields[4].split(":")
            result[port].append((_count(fields[9]), _count(fields[12]), _count(rx, 16), _count(tx, 16)))
    return result


def host_sample():
    """Return a flat sample. UDP totals cover the host namespace, not just EDG.

    Matching socket counters are summed per local port. Compare inodes before
    differencing across samples. An absent socket has no observed drop count.
    """
    row = {"monotonic_ns": time.monotonic_ns()}
    errors = []
    for name in _NIC:
        key = "eno1_" + name
        try:
            row[key] = _count(_read("/sys/class/net/eno1/statistics/" + name))
        except (OSError, ValueError) as exc:
            row[key] = None
            errors.append(f"{key}: {exc}")
    try:
        totals = _udp_totals(_read("/proc/net/snmp"))
        missing = [k for k in _UDP if k not in totals]
        if missing:
            errors.append("missing Udp fields: " + ",".join(missing))
    except (OSError, ValueError) as exc:
        totals = {}
        errors.append(f"/proc/net/snmp: {exc}")
    for name in _UDP:
        row["udp_" + name] = totals.get(name)

    try:
        sockets = _sockets(_read("/proc/net/udp"))
    except (OSError, ValueError) as exc:
        sockets = {}
        errors.append(f"/proc/net/udp: {exc}")
    for side, port in _PORTS.items():
        entries = sockets.get(port)
        prefix = side + "_"
        row[prefix+"port"] = port
        row[prefix+"socket_count"] = len(entries) if entries is not None else None
        row[prefix+"socket_state"] = ("unavailable" if entries is None else
                                      "absent" if not entries else
                                      "bound" if len(entries) == 1 else "multiple")
        row[prefix+"inodes"] = ",".join(str(e[0]) for e in sorted(entries)) if entries else None
        for i, name in enumerate(("drops", "rx_queue", "tx_queue"), 1):
            row[prefix+name] = sum(e[i] for e in entries) if entries else None
    row.update(end_monotonic_ns=time.monotonic_ns(), status="partial" if errors else "ok",
               error=" | ".join(errors) or None)
    return row


def _sample(phase):
    try:
        return dict(host_sample(), phase=phase)
    except Exception as exc:
        return dict(monotonic_ns=time.monotonic_ns(), phase=phase, status="error",
                    error=f"{type(exc).__name__}: {exc}")


def _worker(period_ms):
    """stdin EOF stops sampling. stdout is the exclusively created JSONL file."""
    rows = [_sample("start")]
    sys.stderr.write("R")
    sys.stderr.flush()
    period = period_ms * 1_000_000
    due = rows[0]["monotonic_ns"] + period
    while not select.select([sys.stdin], [], [], max(0, due-time.monotonic_ns())/1e9)[0]:
        rows.append(_sample("sample"))
        due += period
        now = time.monotonic_ns()
        if due <= now:  # Avoid a burst of samples after host scheduling delays.
            due = now + period
    rows.append(_sample("end"))
    for row in rows:
        print(json.dumps(row, separators=(",", ":"), allow_nan=False))
    sys.stdout.flush()
    print(json.dumps(dict(samples=len(rows), partial=sum(r["status"] != "ok" for r in rows))),
          file=sys.stderr, flush=True)


class _Watcher:
    def __init__(self):
        self.samples = self.partial = 0
        self.error = None
        self._out = self._child = None

    def start(self, path, period_ms):
        if type(period_ms) is not int or period_ms <= 0:
            raise ValueError("interval_ms must be a positive integer")
        fd = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_EXCL | os.O_APPEND, 0o600)
        self._out = os.fdopen(fd, "w", encoding="ascii")
        self._child = subprocess.Popen(
            [sys.executable, "-I", "-S", "-B", str(Path(__file__).resolve()), "--worker", str(period_ms)],
            stdin=subprocess.PIPE, stdout=self._out, stderr=subprocess.PIPE, start_new_session=True)
        ready = self._child.stderr
        if not select.select([ready], [], [], 2.)[0] or ready.read(1) != b"R":
            raise RuntimeError("counter process did not confirm initial sample")

    def failure(self, exc):
        message = f"{type(exc).__name__}: {exc}"
        self.error = f"{self.error} | {message}" if self.error else message

    def stop(self):
        child = self._child
        if child is not None:
            try:
                # Closing stdin wakes the worker even in a short capture.
                _, message = child.communicate(timeout=3.)
                if child.returncode:
                    raise RuntimeError(f"counter process rc={child.returncode} {message[-512:]!r}")
                stats = json.loads(message)
                self.samples, self.partial = stats["samples"], stats["partial"]
            except Exception as exc:
                self.failure(exc)
                if child.poll() is None:
                    try:
                        child.kill()
                        child.communicate(timeout=.5)
                    except Exception as cleanup:
                        self.failure(cleanup)
        if self._out is not None:
            with self._out:
                if self.error:
                    print(json.dumps(dict(phase="error", monotonic_ns=time.monotonic_ns(),
                                          status="error", error=self.error)), file=self._out)


@contextmanager
def capture_counters(path, interval_ms=100):
    """Capture in a separate interpreter. Check watcher.error/partial after exit.

    An existing destination is never overwritten. Diagnostic failures must not
    suppress a worker exception or interrupt the controller's own cleanup.
    """
    watch = _Watcher()
    try:
        try:
            watch.start(path, interval_ms)
        except Exception as exc:
            watch.failure(exc)
        yield watch
    finally:
        try:
            watch.stop()
        except Exception as exc:
            watch.failure(exc)


if __name__ == "__main__" and len(sys.argv) == 3 and sys.argv[1] == "--worker":
    _worker(int(sys.argv[2]))
