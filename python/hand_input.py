"""Hand positions in millimetres. Map only the selected arms."""
from .external_path import xyz
from .track_snapshot import SIDES, active_sides


def hand_sample(frame, side="both"):
    """Normalize the selected hands. The common reader validates ordering."""
    if type(frame.get("active")) is not bool:
        raise ValueError("手柄 active 须为布尔值")
    selected = active_sides(side)
    out = dict(seq=frame["seq"], sample_ms=frame["sample_ms"], active=frame["active"])
    for name in SIDES:
        key = name + "_mm"
        if name in selected:
            out[key] = xyz(frame.get(key), key)
        elif key in frame:
            raise ValueError("收到未选侧手柄坐标")
    return out


class HandMapper:
    """Calibrate each hand's relative translation and lock TCP orientation in the plant."""

    def __init__(self, mapping=None, side="both"):
        self.sides = active_sides(side)
        if mapping is None:
            mapping = {"left": [1, 2, 3], "right": [1, 2, 3], "gain": 1.0}
        if type(mapping) is not dict or set(mapping) != {"left", "right", "gain"}:
            raise ValueError("hand_map 需指定 left、right、gain")
        self.gain = mapping["gain"]
        if type(self.gain) not in (int, float) or not 0 < self.gain < float("inf"):
            raise ValueError("hand_map 增益须为有限正数")
        self.axes = [mapping[side] for side in self.sides]
        for axes in self.axes:
            if (type(axes) is not list or not all(type(i) is int for i in axes)
                    or sorted(map(abs, axes)) != [1, 2, 3]):
                raise ValueError("各手的轴映射须为带符号的 1、2、3 排列")
        self.active = None
        self.anchor = None
        self.output = None

    def target(self, frame, prev):
        """Consume exactly one new frame. Idle hand movements never move the TCP."""
        current = [prev[side]["xyz"] for side in self.sides]
        hands = [frame[side + "_mm"] for side in self.sides]
        physical = active = frame["active"]
        ambiguous = frame.get("ambiguous", False)
        if prev["state"] != "RUNNING":
            self.output = current
            self.anchor = None
            if prev["state"] == "IDLE":
                active = physical and self.active is False and not ambiguous
                if active:
                    self.anchor = (hands, current)
        elif not active or ambiguous or self.anchor is None:
            # Hold the last requested position through the filter's settling tail.
            self.anchor = None
            active = False
        else:
            reference, start = self.anchor
            self.output = []
            for axes, hand, zero, tcp in zip(self.axes, hands, reference, start):
                point = [p + (1 if a > 0 else -1)*self.gain*(hand[abs(a)-1] - zero[abs(a)-1])
                         for p, a in zip(tcp, axes)]
                self.output.append(xyz(point, "mapped TCP"))
        self.active = physical
        return dict(seq=frame["seq"], sample_ms=frame["sample_ms"],
                    active=active, **{s + "_mm": v for s, v in zip(self.sides, self.output)})
