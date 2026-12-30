"""双臂共用的轨迹、采样时钟与路径编码，无设备和回放依赖。"""
import json
import math
from pathlib import Path
from .track_config import cfg, validate_speed
from .track_snapshot import active_sides


# 每段两端各 1/8 的平滑变速得到 7/8 有效速度面积。
_RAMP_AREA = 1 - 1 / 8
_MEAN_FRACTION = 0.85   # 按请求峰速的此比例分配平均速度，留出取整余量。
_YAW_SHARE = 0.5        # 同步平移和转腕时，偏航使用一半关节速度、加速度预算。


def _duration_ms(distance, turn_deg, speed_mm_s):
    seconds = max(distance / (_MEAN_FRACTION * speed_mm_s),
                  turn_deg / (_RAMP_AREA * _YAW_SHARE * cfg.joint_speed_deg_s),
                  math.sqrt(12 * turn_deg / (_RAMP_AREA * _YAW_SHARE * cfg.joint_accel_deg_s2)),
                  math.sqrt(12 * distance / (_RAMP_AREA * cfg.accel_mm_s2)),
                  (384 * distance / (_RAMP_AREA * cfg.jerk_mm_s3)) ** (1 / 3))
    if not math.isfinite(seconds) or seconds * 1000 > cfg.check_max_slots * cfg.period_ms:
        raise ValueError("段时长超过路径预检范围")
    return math.ceil(max(cfg.min_segment_ms, seconds * 1000) / cfg.period_ms) * cfg.period_ms


def time_pair(points, yaw_deg, *, speed_mm_s, side="both"):
    """每点按活动侧顺序提供坐标，按最大位移与同步偏航共用同一段时间。"""
    sides = active_sides(side)
    speed = validate_speed(speed_mm_s)
    if not 2 <= len(points) <= cfg.max_knots or len(yaw_deg) != len(points):
        raise ValueError("路径点和偏航数组必须等长")
    knots = []
    stamp = 0
    for i, (pair, yaw) in enumerate(zip(points, yaw_deg)):
        if len(pair) != len(sides) or type(yaw) not in (float, int) or not -cfg.wrist_yaw_deg <= yaw <= cfg.wrist_yaw_deg:
            raise ValueError(f"路径需要 {side} 坐标和有效的偏航角")
        coords = [xyz(list(p), f"points[{i}]") for p in pair]
        if i:
            distance = max(math.dist(a, b) for a, b in zip(knots[-1][1:], coords))
            stamp += _duration_ms(distance, abs(yaw - yaw_deg[i-1]), speed)
        elif yaw != 0:
            raise ValueError("起始偏航必须为零")
        knots.append([stamp, *coords])
    return dict(case="PAIR", frame="base_link", units="mm", knots=knots, yaw_deg=list(yaw_deg))


def peak_mm_s(knots):
    """计算已定时路径各段的最大 TCP 标称峰速。"""
    return max(1000 * math.dist(p, q) / (_RAMP_AREA * (b[0] - a[0]))
               for a, b in zip(knots, knots[1:]) for p, q in zip(a[1:], b[1:]))


def path_packet(trajectory):
    yaw = trajectory.get("yaw_deg")
    lines = ["W"] if yaw is not None else []
    lines.append(str(len(trajectory["knots"])))
    for i, (stamp, *points) in enumerate(trajectory["knots"]):
        lines.append(str(stamp))
        lines.extend(str(x) for point in points for x in point)
        if yaw is not None:
            lines.append(str(yaw[i]))
    return " ".join(lines) + "\n"


def xyz(value, field):
    if (type(value) is not list or len(value) != 3 or
            any(type(x) not in (int, float) for x in value)):
        raise ValueError(f"{field} 必须是三个数值组成的数组")
    try:
        point = [float(x) for x in value]
    except OverflowError as exc:
        raise ValueError(f"{field} 数值超出浮点范围") from exc
    if not all(map(math.isfinite, point)):
        raise ValueError(f"{field} 含非有限数值")
    return point


def parse_trajectory(data, case=None, *, speed_mm_s=None, side="both"):
    """Return a new JSON-compatible dict. PAIR is absolute, CARRY is relative to home."""
    if type(data) is not dict or set(data) - {"yaw_deg", "action_ends"} != {"case", "frame", "units", "knots"}:
        raise ValueError("轨迹需要 case、frame、units、knots，跟踪 PAIR 可选 yaw_deg")
    kind = data["case"]
    if kind not in ("PAIR", "CARRY") or (case is not None and kind != case):
        raise ValueError("轨迹 case 须为 PAIR 或 CARRY，并与所选模式一致")
    if data["frame"] != "base_link" or data["units"] != "mm":
        raise ValueError("轨迹要求 frame=base_link、units=mm")
    sides = active_sides(side)
    speed = validate_speed(speed_mm_s)
    raw = data["knots"]
    if type(raw) is not list or not 2 <= len(raw) <= cfg.max_knots:
        raise ValueError(f"knots 必须是含 2～{cfg.max_knots} 个点的数组")
    extra = {}
    if "action_ends" in data:
        ends = data["action_ends"]
        if (type(ends) is not list or not ends or
                any(type(i) is not int or not 0 < i < len(raw) for i in ends)
                or ends != sorted(set(ends)) or ends[-1] != len(raw)-1):
            raise ValueError("action_ends 必须严格递增，且包含最后一个节点索引")
        extra["action_ends"] = list(ends)
    if "yaw_deg" in data:
        yaw = data["yaw_deg"]
        if kind != "PAIR":
            raise ValueError("仅跟踪 PAIR 支持偏航")
        if type(yaw) is not list or len(yaw) != len(raw):
            raise ValueError("yaw_deg 必须是与 knots 等长的角度数组")
        limit = cfg.wrist_yaw_deg
        if any(type(x) not in (int, float) or not -limit <= x <= limit for x in yaw) or yaw[0] != 0:
            raise ValueError(f"yaw_deg 须以 0 起步，各点相对起始姿态的偏航须在 ±{limit:g}° 内")
        extra["yaw_deg"] = list(yaw)

    names = tuple(f"{s}_mm" for s in sides) if kind == "PAIR" else ("delta_mm",)
    knots = []
    slots = 0
    for i, row in enumerate(raw):
        if type(row) is not list or len(row) != 1 + len(names):
            raise ValueError(f"knots[{i}] 应按 [t_ms, {', '.join(names)}] 排列")
        t = row[0]
        if type(t) is not int or not 0 <= t <= 2147483647:
            raise ValueError(f"knots[{i}] 时间须为 0～2147483647 的整数毫秒值")
        points = [xyz(v, f"knots[{i}].{name}") for v, name in zip(row[1:], names)]
        if not knots:
            if t != 0:
                raise ValueError("首点时间必须为 0 ms")
            if kind == "CARRY":
                tolerance = cfg.path_start_mm
                if math.hypot(*points[0]) > tolerance:
                    raise ValueError(f"CARRY 首点位移距零超过 {tolerance:g} mm")
                points[0] = [0., 0., 0.]  # 与 C++ 一样从锁定值算第一段速度，后续点不平移
        else:
            dt = t - knots[-1][0]
            if dt < cfg.min_segment_ms:
                raise ValueError(f"knots[{i}] 时间须严格递增，每段至少 {cfg.min_segment_ms} ms")
            slots += (dt + cfg.period_ms - 1) // cfg.period_ms
            if slots > cfg.check_max_slots:
                raise ValueError("路径时长超过路径预检范围")
            for name, prev, point in zip(names, knots[-1][1:], points):
                if math.dist(prev, point) * 1000 / (_RAMP_AREA * dt) > speed:
                    raise ValueError(f"第 {i} 段 {name} 峰值速率超过 {speed:g} mm/s")
        knots.append([t, *points])
    return {"case": kind, "frame": "base_link", "units": "mm", "knots": knots, **extra}


def unique_fields(pairs):
    obj = {}
    for key, value in pairs:
        if key in obj:
            raise ValueError(f"JSON 字段重复 {key}")
        obj[key] = value
    return obj


def load_trajectory(path, case=None, *, speed_mm_s=None, side="both"):
    """Load a UTF-8 JSON file, rejecting duplicate keys before validation."""
    with Path(path).open(encoding="utf-8-sig") as fp:
        return parse_trajectory(json.load(fp, object_pairs_hook=unique_fields), case,
                                speed_mm_s=speed_mm_s, side=side)
