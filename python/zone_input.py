"""Map recorded CameraZone results to requests without opening a camera."""

from collections.abc import Mapping
import math
import re

from .track_config import cfg


def thresholds(frame):
    """Values explicitly approved with the camera/ground calibration."""
    near, height = frame.get("near_m"), frame.get("height_m")
    parts, skew = frame.get("body_parts"), frame.get("max_pair_skew_us")
    if (any(type(v) not in (float, int) or not 0 < v < math.inf for v in (near, height))
            or parts not in ("upper", "full") or type(skew) is not int
            or not 0 <= skew <= 1000 * cfg.zone_age_ms):
        raise ValueError("缺少有效的近区、柱高、检测范围或彩深同步阈值")
    return near, height, parts, skew


class ZoneEvidence:
    """Bind this FIFO to one locally verified publisher and RGB-D stream.

    The station still needs a trusted writer. A digest identifies a calibration,
    it does not authenticate a process. Only the native side clears a pause.
    """

    def __init__(self):
        self.binding = self.previous = None

    def valid(self, frame, now):
        try:
            policy = thresholds(frame)
        except ValueError:
            return False
        bound = frame.get("source_id"), frame.get("calibration_sha256"), frame.get("serial"), policy
        if (frame.get("backend") != "orbbec" or type(bound[2]) is not str or not bound[2].strip()
                or not all(type(s) is str and re.fullmatch(r"[a-f0-9]{64}", s) for s in bound[:2])
                or self.binding is not None and bound != self.binding):
            return False
        ids, times = frame.get("frame_no"), frame.get("device_us")
        received = frame.get("received_ms")
        fraction = frame.get("valid_fraction")
        if (not all(type(p) is list and len(p) == 2 for p in (ids, times))
                or not all(type(n) is int and 0 <= n < 2**63 for n in ids + times)
                or abs(times[0] - times[1]) > policy[-1]
                or type(received) is not int or not frame["sample_ms"] <= received <= now
                or type(fraction) not in (int, float) or not 0 < fraction <= 1
                or frame.get("aligned") is not True):
            return False
        current = ids + times
        if self.previous is not None and any(a <= b for a, b in zip(current, self.previous)):
            return False
        self.binding, self.previous = bound, current
        return frame.get("quality_ok") is True


def zone_request(frame, slow_scale=cfg.zone_scale):
    """Translate one CameraZone.read result with a source sequence number.

    The caller checks ordering and age against the original sample clock.
    ALLOW clears only this source's restriction. It never requests motion.
    """
    if not isinstance(frame, Mapping):
        raise ValueError("expected a CameraZone result with seq and sample_ms")
    seq, stamp = frame.get("seq"), frame.get("sample_ms")
    if type(seq) is not int or seq <= 0:
        raise ValueError("seq must be a positive integer")
    if type(stamp) is not int or stamp < 0:
        raise ValueError("sample_ms must be a nonnegative integer")
    if type(slow_scale) not in (float, int) or not 0 < slow_scale <= cfg.zone_scale:
        raise ValueError(f"slow_scale 必须大于 0 且不超过配置中的 zone_scale={cfg.zone_scale}")

    state, near = frame.get("state"), frame.get("near")
    action, scale, reason = "PAUSE", 0.0, "zone_invalid"
    if type(state) is int:
        if state == 1:
            reason = "zone_intrusion"
        elif state == 2:
            reason = "zone_unknown"
        elif state == 0 and near is True:
            action, scale, reason = "SLOW", slow_scale, "zone_near"
        elif state == 0 and near is False:
            action, scale, reason = "ALLOW", 1.0, "zone_clear"
    return dict(seq=seq, sample_ms=stamp, action=action, scale=scale, reason=reason)
