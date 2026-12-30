"""B1 keyboard sample generator, only for replaying existing offline tests."""
import math
from python.external_path import _Sampler, _fraction, xyz
from python.track_config import cfg
from python.track_inputs import TrackInputs


class KeyboardFixture(TrackInputs):
    def __init__(self, axis, distance_mm, leg_ms, **kwargs):
        super().__init__(**kwargs)
        direction = xyz(list(axis), "axis")
        norm = math.hypot(*direction)
        if (not 0 < norm < math.inf or type(distance_mm) not in (float, int) or
                not 0 < distance_mm < math.inf or type(leg_ms) is not int or leg_ms < cfg.min_segment_ms):
            raise ValueError("方向、距离或单程时长无效")
        self.delta = [x / norm * distance_mm * 0.5 for x in direction]
        self.duration = leg_ms * 0.5
        self.target_clock = _Sampler()
        self.origin = self.position = None
        self.sign = 0

    def reset(self, now_ms=None):
        super().reset(now_ms)
        self.origin = self.position = None
        self.sign = 0
        self.target_clock.due = None

    clear = reset

    def sample(self, now_ms, key, positions, state, *, stream, scale=1.0,
               consumed=None, direction=None):
        previous = self.last
        result = super().sample(now_ms, key, positions, state, stream=stream and self.hand is not None,
                                scale=scale, consumed=consumed, direction=direction)
        if stream and self.hand is None:
            current = [xyz(list(p), side) for p, side in zip(positions, ("left","right"))]
            allowed = self.zone is None or (self.restriction is not None and
                self.restriction["action"] != "PAUSE" and
                0 <= now_ms - self.restriction["sample_ms"] <= cfg.zone_age_ms)
            key = "." if key in ("F", "B") and not allowed else result["key"]
            result["key"], result["target"] = self._keyboard(now_ms, key, current, state, now_ms-previous,
                                                            scale, consumed, direction, allowed)
        return result

    def _keyboard(self, now, key, current, state, dt, scale, consumed, direction, allowed):
        # An old IDLE snapshot can arrive after F/B. Only a snapshot that
        # consumed that event may reject it. Never queue another direction.
        waiting = (self.awaiting is not None and consumed is not None and consumed < self.awaiting)
        # Cancel locally as soon as a brake is requested. A stale RUNNING
        # snapshot must not restart this segment or advance its input clock.
        if (key in ("SPACE", "Q") or not allowed or
                (state != "RUNNING" and not (state == "IDLE" and waiting))):
            self.sign = 0
            self.awaiting = None
        if key in ("F", "B") and (state != "IDLE" or waiting):
            key = "."
        start = key in ("F", "B")
        align = state == "PAUSED" and key == "T"
        if start:
            self.origin, self.phase_ms = current, 0.
            self.sign = 1 if key == "F" else -1
            self.awaiting = now
            self.position = current
        elif state == "RUNNING" and self.sign:
            if waiting or (direction is not None and direction != self.sign):
                raise ValueError("键盘方向与已接收的运动段不一致")
            self.awaiting = None
            # An acknowledged source is polled by the real-time supervisor.
            # Do not convert a scheduling stall into queued distance. The
            # worker still owns the independent sample-expiry and stop gates.
            elapsed = min(dt, cfg.sample_ms) if consumed is not None else dt
            self.phase_ms += elapsed * scale
        elif not self.sign and (state != "RUNNING" or self.position is None):
            self.position = current
        frame = self.target_clock.tick(now, force=start or align)
        if frame is None:
            return key, None
        if state == "RUNNING" and self.sign:
            # Integrate the last measured multiplier in wall time. Interpolate
            # the result back to the 20 ms producer grid without losing travel.
            phase = self.phase_ms - (now - frame["sample_ms"]) * scale
            t = min(1., max(0., phase / self.duration))
            u = self.sign * _fraction(t)
            self.position = [[x + u*d for x, d in zip(p, self.delta)] for p in self.origin]
            if t == 1.:
                self.sign = 0
        return key, dict(frame, active=bool(self.sign), xyz=self.position)
