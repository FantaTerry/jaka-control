"""Read local JSONL FIFOs. This module has no SDK or motion output.

All timestamps use this host's CLOCK_MONOTONIC in milliseconds. A producer
writes one complete UTF-8 line per sample and keeps its writer open. An empty
poll is never a heartbeat. The C++ worker owns expiry and motion limits.
"""
import json
import os
import stat
import sys
import threading
import time
from contextlib import ExitStack

from .external_path import unique_fields, xyz
from .hand_input import HandMapper, hand_sample
from .track_config import cfg
from .track_snapshot import SIDES, active_sides
from .zone_input import ZoneEvidence, zone_request

_MAX_LINE = 2048
_MAX_BATCH = 8192
_MAX_INT = (1 << 63) - 1


def _stamp(value):
    if type(value) is not int or not 0 <= value <= _MAX_INT:
        raise ValueError("需要本机单调时钟的非负整数毫秒值")
    return value


class _Reader:
    """Bound both the read and the JSON work per supervisor iteration."""

    def __init__(self, path, stack, *, zone, side="both"):
        self.side = side
        before = os.lstat(path)
        if not stat.S_ISFIFO(before.st_mode):
            raise ValueError(f"实时输入须为命名管道，不能是文件或符号链接 {path}")
        self.fd = os.open(path, os.O_RDONLY | os.O_NONBLOCK | os.O_NOFOLLOW | os.O_CLOEXEC)
        stack.callback(os.close, self.fd)
        if zone and sys.platform.startswith("linux"):
            # Only Linux supports the deployed FIFO lock. macOS is used for offline fixtures.
            # Concurrent FIFO readers would consume each other's protection frames.
            import fcntl
            fcntl.flock(self.fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        self.info = os.fstat(self.fd)
        if not stat.S_ISFIFO(self.info.st_mode) or not os.path.samestat(before, self.info):
            raise ValueError("实时输入管道已被替换")
        self.zone = zone
        self.raw_batch = {}
        self.max_age = cfg.zone_age_ms if zone else cfg.hand_age_ms
        self.seq = 0
        self.stamp = self.cutoff = -1
        self.buf = b""
        self.skip_partial = False
        self.evidence = ZoneEvidence() if zone else None
        self.source = None
        self.disconnected = False

    def _read(self):
        try:
            data = os.read(self.fd, _MAX_BATCH + 1)
        except BlockingIOError:
            return None
        if len(data) > _MAX_BATCH:
            raise ValueError("实时输入积压超限")
        return data

    def clear(self, now):
        # Keep the sequence and timestamp high-water marks across authorization.
        # A delayed pre-authorization frame must not become a new command.
        # There can be a full pipe after a long operator prompt. Drain it once
        # with a bounded budget, never parsing or dispatching the old backlog.
        self.skip_partial |= bool(self.buf)
        for _ in range(17):
            try:
                data = os.read(self.fd, 65536)
            except BlockingIOError:
                break
            self.skip_partial = bool(data) and not data.endswith(b"\n")
            if not data:
                break
        else:
            raise ValueError("授权时管道持续积压，未完成清空")
        self.buf = b""
        self.cutoff = now

    def _decode(self, line, now):
        if len(line) > _MAX_LINE:
            raise ValueError("实时输入单帧过长")
        raw = json.loads(line.decode("utf-8"), object_pairs_hook=unique_fields)
        if type(raw) is not dict:
            raise ValueError("实时输入须为 JSON 对象")
        stamp = _stamp(raw.get("sample_ms"))
        if stamp <= self.cutoff:
            return None
        seq = raw.get("seq")
        if (type(seq) is not int or not self.seq < seq <= _MAX_INT or
                stamp <= self.stamp or stamp > now):
            raise ValueError("实时输入来自未来或序号/时间戳倒退")
        frame = zone_request(raw) if self.zone else hand_sample(raw, self.side)
        self.seq, self.stamp = seq, stamp
        if self.zone:
            self.raw_batch[seq] = raw
            # A bare state/near pair from an old publisher cannot release a
            # restriction. An explicit intrusion remains an intrusion.
            if not self.evidence.valid(raw, now) and frame["action"] != "PAUSE":
                frame.update(action="PAUSE", scale=0., reason="zone_unknown")
        else:
            token = raw.get("source_id", "")
            if type(token) is not str or self.source is not None and token != self.source:
                raise ValueError("手柄输入来源已变更")
            self.source = token
        # Preserve source ordering even on a late arrival. Never restamp it,
        # renew a lease, use its coordinates, or interpret it as neutral.
        reconnect, self.disconnected = self.disconnected, False
        if reconnect or now - stamp > self.max_age:
            if self.zone:
                return dict(seq=seq, sample_ms=stamp, action="PAUSE", scale=0., reason="monitor_loss")
            return dict(seq=seq, sample_ms=stamp, expired=True)
        return frame

    def poll(self, now):
        data = self._read()
        if data is None:
            return None
        if not data:
            if self.buf:
                raise ValueError("实时输入在一帧中途断开")
            self.skip_partial = False
            self.disconnected = bool(self.seq)
            return None
        lines = (self.buf + data).split(b"\n")
        self.buf = lines.pop()
        if len(self.buf) > _MAX_LINE or len(lines) > 16:
            raise ValueError("实时输入单帧过长或积压过多")
        if self.skip_partial and lines:
            lines.pop(0)
            self.skip_partial = False
        self.raw_batch.clear()
        latest, expired, neutral = None, None, False
        for line in lines:
            frame = self._decode(line, now)
            if frame is None:
                continue
            if frame.get("expired") or frame.get("reason") == "monitor_loss":
                expired = frame
                continue
            if self.zone:
                # A clear result must not hide an intrusion in the same read.
                # For equal severity preserve an actual intrusion over a
                # following unknown. Keep the original sample time.
                if (latest is None or frame["scale"] < latest["scale"] or
                        (frame["scale"] == latest["scale"] and
                         (latest["reason"] != "zone_intrusion" or frame["reason"] == "zone_intrusion"))):
                    latest = frame
            else:
                neutral |= not frame["active"]
                latest = frame
        # Validate the entire batch. A newer clear/active frame in this read
        # cannot hide a loss or rearm a hand that missed a release.
        if expired is not None:
            return expired
        if neutral and latest["active"]:
            latest["ambiguous"] = True
        return latest


class StreamInput:
    """One pending sample for the selected arms, measured in base_link millimetres.

    No producer callbacks on the supervisor thread. Keep release edges and
    loss markers even when several samples arrive before the next poll.
    """

    def __init__(self, side="both"):
        self.side = side
        self.sides = active_sides(side)
        self._lock = threading.Lock()
        self._pending = None
        self._seq = 0
        self._last = self._cutoff = -1

    def __str__(self):
        return "技能连续输入（base_link 毫米，重新激活时按活动侧归零）"

    def put(self, left_mm=None, right_mm=None, *, sample_ms, active):
        stamp = _stamp(sample_ms)
        points = {s + "_mm": list(p) for s, p in zip(SIDES, (left_mm, right_mm)) if p is not None}
        frame = hand_sample(dict(seq=0, sample_ms=stamp, active=active, **points), self.side)
        now = time.monotonic_ns() // 1_000_000
        with self._lock:
            if stamp <= self._cutoff:
                return False
            if not self._last < stamp <= now:
                raise ValueError("技能输入采样时间须严格递增且不能来自未来")
            self._last = stamp
            self._seq += 1
            frame["seq"] = self._seq
            old = self._pending
            if old and now - old["sample_ms"] > cfg.hand_age_ms:
                return False  # Preserve the loss until the supervisor sees it.
            if old and active and (not old["active"] or old.get("ambiguous")):
                frame["ambiguous"] = True
            self._pending = frame
            return now - stamp <= cfg.hand_age_ms

    def clear(self, now):
        with self._lock:
            self._cutoff = now
            self._pending = None

    def poll(self, now):
        with self._lock:
            frame = self._pending
            if frame is None or frame["sample_ms"] > now:
                return None
            self._pending = None
        if now - frame["sample_ms"] > cfg.hand_age_ms:
            return dict(seq=frame["seq"], sample_ms=frame["sample_ms"], expired=True)
        return frame


class TrackInputs:
    """Call reset(now_ms) on authorization and before a new preparation phase.

    The supervisor arms hand input explicitly. C++ arbitrates operator keys and
    zone restrictions independently, and requires fresh neutral feedback for T.
    """

    def __init__(self, *, hand_path=None, zone_path=None, side="both",
                 gain=cfg.hand_gain,
                 left_axes=(cfg.left_axis_1, cfg.left_axis_2, cfg.left_axis_3),
                 right_axes=(cfg.right_axis_1, cfg.right_axis_2, cfg.right_axis_3)):
        self.side = side
        self.sides = active_sides(side)
        if isinstance(hand_path, StreamInput) and hand_path.side != side:
            raise ValueError("技能输入与活动侧不匹配")
        self.paths = hand_path, zone_path
        # The in-process source already uses base_link axes and millimetres.
        # Hand remapping and gain apply only to a physical hand FIFO.
        self.mapping = (None if isinstance(hand_path, StreamInput) else
                        dict(left=list(left_axes), right=list(right_axes), gain=gain))
        self.mapper = HandMapper(self.mapping, self.side)
        self.stack = None
        self.hand = self.zone = None
        self.last = self.after_resume = -1
        self.restriction = None
        self.awaiting = None

    def __enter__(self):
        if self.stack is not None:
            raise RuntimeError("实时输入已打开")
        if self.last >= 0:
            raise RuntimeError("请为新会话建立新的实时输入")
        with ExitStack() as stack:
            hand, zone = self.paths
            if isinstance(hand, StreamInput):
                self.hand = hand
            elif hand is not None:
                self.hand = _Reader(hand, stack, zone=False, side=self.side)
            if zone is not None:
                self.zone = _Reader(zone, stack, zone=True)
            if isinstance(self.hand, _Reader) and self.zone and os.path.samestat(self.hand.info, self.zone.info):
                raise ValueError("手柄和区域不能共用同一管道")
            self.stack = stack.pop_all()
        return self

    def __exit__(self, *exc):
        self.stack.close()
        self.stack = None
        self.hand = self.zone = None

    def reset(self, now_ms=None):
        now = _stamp(time.monotonic_ns() // 1_000_000 if now_ms is None else now_ms)
        if now < max(self.last, self.after_resume):
            raise ValueError("输入时钟倒退")
        for source in (self.hand, self.zone):
            if source:
                source.clear(now)
        self.after_resume = now
        self.restriction = None
        self.mapper = HandMapper(self.mapping, self.side)
        self.awaiting = None

    clear = reset

    def _monitor(self, now):
        if self.zone is None:
            return None, True
        frame = self.zone.poll(now)
        if frame is not None:
            self.restriction = frame
        last = self.restriction
        allowed = (last is not None and not self.zone.disconnected and last["action"] != "PAUSE" and
                   0 <= now - last["sample_ms"] <= cfg.zone_age_ms)
        return frame, allowed

    def sample(self, now_ms, key, positions, state, *, stream, scale=1.0,
               consumed=None, direction=None):
        """Return only new frames. No polling delay, extrapolation, or device calls."""
        if self.stack is None:
            raise RuntimeError("请在 with TrackInputs(...) 内采样")
        now = _stamp(now_ms)
        if now <= self.last or now < self.after_resume:
            raise ValueError("输入时钟须递增")
        if type(scale) not in (float, int) or not 0 <= scale <= 1:
            raise ValueError("实测倍率须在 0 到 1 之间")
        self.last = now
        previous = self.restriction
        monitor, allowed = self._monitor(now)
        if key == "R" and self.zone and (
                not previous or previous["action"] != "ALLOW"
                or now - previous["sample_ms"] > cfg.zone_age_ms
                or self.restriction["action"] != "ALLOW"):
            key = "."  # Clearing a restriction and requesting resume are separate events.
        if (not allowed and key in ("S", "F", "B", "R", "T")) or (
                self.hand and key in ("F", "B")):
            key = "."
        target = None
        if stream:
            if len(positions) != 2 or any((s in self.sides) != (p is not None)
                                          for s, p in zip(SIDES, positions)):
                raise ValueError("当前位置与活动侧不匹配")
            current = {s: dict(xyz=xyz(list(p), s)) for s, p in zip(SIDES, positions) if s in self.sides}
            if self.hand is None:
                raise ValueError("STREAM 需要实时目标输入")
            if key == "R" and state == "PAUSED":
                self.after_resume = now
            frame = self.hand.poll(now)
            waiting = (self.awaiting is not None and state == "IDLE" and
                       consumed is not None and consumed < self.awaiting)
            if not waiting:
                self.awaiting = None
            if frame is not None and (frame.get("expired") or frame.get("ambiguous")):
                # Cancel the physical edge and hold the last requested
                # coordinates while a prior RUNNING snapshot drains.
                self.mapper.anchor = self.mapper.active = None
                self.awaiting = None
                self.after_resume = now
                if key in ("S", "T", "R"):
                    key = "."
                target = dict(seq=frame["seq"], sample_ms=frame["sample_ms"], expired=True)
            elif (frame is not None and waiting and frame["active"] and allowed
                  and not frame.get("ambiguous") and key not in ("Q", "SPACE")):
                # An older IDLE display cannot reject an activation it has
                # not consumed. Keep its anchor, never renew its timestamp.
                pass
            elif frame is not None:
                if state == "RUNNING" and self.mapper.output is None:
                    raise ValueError("手柄尚未建立中立参考点")
                if state == "IDLE" and (not allowed or frame["sample_ms"] <= self.after_resume):
                    frame["ambiguous"] = True
                prev = dict(state=state, **current)
                mapped = self.mapper.target(frame, prev)
                if state == "IDLE":
                    self.awaiting = now if mapped["active"] else None
                if frame["active"] and not mapped["active"]:
                    # A held button filtered by the mapper is never a physical
                    # release. Do not let it establish the native neutral gate.
                    if state == "RUNNING":
                        target = dict(seq=frame["seq"], sample_ms=frame["sample_ms"], expired=True)
                else:
                    target = dict(seq=mapped["seq"], sample_ms=mapped["sample_ms"],
                                  active=mapped["active"], xyz=[mapped.get(s + "_mm") for s in SIDES])
        return dict(monitor=monitor, target=target, key=key or ".")
