"""只读本机服务的实测关节快照，后台查询不会占用控制柜。"""
import math
from pathlib import Path
import sys
import threading
import time
from typing import NamedTuple, Optional

# 兼容 zone_rerun.py 和 calib_extrinsic.py 从 camera_zone 目录导入。
if not __package__:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from arm import CABINETS
from camera_zone.jaka_model import ARM_JOINTS
from python.track_config import cfg


# 标定程序读取 n、t 和 deg。沿用反馈首次可见的单调时刻，重复查询不刷新年龄。
class _Row(NamedTuple):
    n: int
    first_ns: int
    q_rad: Optional[tuple]

    @property
    def t(self):
        return self.first_ns / 1e9

    @property
    def deg(self):
        return None if self.q_rad is None else tuple(map(math.degrees, self.q_rad))


class JakaLive:
    def __init__(self, ips):
        self.readers = {}
        for side, ip in ips.items():
            if ip:
                if side not in CABINETS or ip != CABINETS[side][0]:
                    raise ValueError("可视化只能显示工位已登记的机械臂")
                self.readers[side] = _Row(0, 0, None)
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._poll, daemon=True, name="jaka-status")

    def start(self):
        self._thread.start()
        return self

    def stop(self):
        self._stop.set()

    def _poll(self):
        from python.runtime import status
        while not self._stop.is_set():
            try:
                self._update(status().get("snapshot"))
            except (OSError, RuntimeError, ValueError, TypeError, AttributeError, EOFError):
                self._update(None)
            self._stop.wait(cfg.heartbeat_ms / 1000)

    def _update(self, snapshot):
        snapshot = snapshot or {}
        rows = {}
        now = time.monotonic_ns()
        stamp = snapshot.get("stamp_ms")
        for side, last in self.readers.items():
            rows[side] = last._replace(q_rad=None)
            if snapshot.get("side") not in (side, "both"):
                continue
            value = snapshot.get(side) or {}
            first, q = value.get("first_seen_ns"), value.get("q_rad")
            if (type(stamp) is not int or type(first) is not int or first <= 0 or
                    not 0 <= now - first < cfg.telemetry_age_ms * 1_000_000 or
                    not first // 1_000_000 <= stamp <= now // 1_000_000 or
                    not isinstance(q, (tuple, list)) or len(q) != 6 or
                    any(type(x) not in (int, float) or not math.isfinite(x) for x in q)):
                continue
            if first > last.first_ns:
                rows[side] = _Row(last.n + 1, first, tuple(q))
            elif first == last.first_ns and tuple(q) == last.q_rad:
                rows[side] = last
        self.readers = rows

    def _fresh(self):
        now = time.monotonic_ns()
        return {side: row for side, row in self.readers.items()
                if row.q_rad is not None and 0 <= now - row.first_ns < cfg.telemetry_age_ms * 1_000_000}

    def q(self):
        return {name: v for side, row in self._fresh().items()
                for name, v in zip(ARM_JOINTS[side], row.q_rad)}

    def status(self):
        fresh = self._fresh()
        return "   ".join(side + " " + (" ".join(f"{v:+.1f}" for v in fresh[side].deg)
                                       if side in fresh else "无新鲜服务反馈") for side in self.readers)
