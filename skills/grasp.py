"""空载演示的几何与输入检查。无设备操作，不负责时间分配。"""
import math

from python.external_path import xyz
from python.track_config import cfg


# robot-130 会话 1798534693128934155 双侧 post_actual_rad 经 plan_check 正解。
# 单位为 base_link 毫米，顺序为左、右。两腕偏航以本轮各自的起始姿态为零。
HOME = ((569.495217868, 150.575762092, 1055.28635651),
        (569.608550742, -150.81760528, 1053.85457547))
INWARD_MM = 15.0   # 每侧沿两手连线内收的距离
LIFT_MM = 40.0
STAGES = ("起点", "前伸", "抓取位", "内收", "上提", "后收", "回正", "回落", "外展")


def get_grasp_pose():
    """预留给上游的单次输入。返回与 --grasp 文件相同的字典，示例不访问设备。"""
    left, right = _move(HOME, dx=50)
    return dict(frame="base_link", units="mm", left=left, right=right, yaw_deg=5.)


def _move(pair, *, dx=0, dz=0):
    return [[x + dx, y, z + dz] for x, y, z in pair]


def _axis(pair):
    (x, y, _), (rx, ry, _) = pair
    return math.hypot(x - rx, y - ry), math.atan2(y - ry, x - rx)


def _place(center_pair, width, angle):
    """保持中点和各手高度，按右手指向左手的 XY 方位布置两个点。"""
    left, right = center_pair
    x, y = (left[0] + right[0]) / 2, (left[1] + right[1]) / 2
    dx, dy = width / 2 * math.cos(angle), width / 2 * math.sin(angle)
    return [[x + dx, y + dy, left[2]], [x - dx, y - dy, right[2]]]


def waypoints(data):
    """生成左右绝对位置及双腕相对偏航角。"""
    keys = {"frame", "units", "left", "right"}
    if type(data) is not dict or set(data) - {"yaw_deg"} != keys:
        raise ValueError("抓取点需要 frame、units、left、right，可选 yaw_deg")
    if data["frame"] != "base_link" or data["units"] != "mm":
        raise ValueError("抓取点只接受 base_link 毫米坐标")
    pair = [xyz(data[side], side) for side in ("left", "right")]
    yaw = data.get("yaw_deg", 0)
    limit = cfg.wrist_yaw_deg
    if type(yaw) not in (float, int) or not -limit <= yaw <= limit:
        raise ValueError(f"yaw_deg 必须在 ±{limit:g}° 内")
    home_width, normal = _axis(HOME)
    width, angle = _axis(pair)
    # 输入点可能已带偏转，双腕跟随最终连线方向，不能重复叠加 yaw_deg。
    turn = math.degrees(angle - normal) + yaw
    if abs(turn) > limit + 1e-10:
        raise ValueError(f"左右次序不符或抓取连线相对初始方向偏转超过 {limit:g}°")
    turn = min(limit, max(-limit, turn))  # 仅消除边界处 atan2 的舍入误差
    angle += math.radians(yaw)
    closed_width = width - 2 * INWARD_MM
    if not (0 < INWARD_MM and 0 < closed_width < home_width and LIFT_MM > 0):
        raise ValueError("检查抓取间距、内收和上提量，须能内收并在回落后外展")
    forward = sum(p[0] - h[0] for p, h in zip(pair, HOME)) / 2
    if forward <= 0 or any(p[2] + LIFT_MM <= h[2] for p, h in zip(pair, HOME)):
        raise ValueError("抓取中心须在初始中心前方，上提后须高于初始位置")

    approach = _place(pair, width, normal)
    grasp = _place(pair, width, angle) if yaw else pair
    closed = _place(grasp, closed_width, angle)
    lifted = _move(closed, dz=LIFT_MM)
    back = _move(lifted, dx=-forward)
    aligned = _place(back, closed_width, normal)
    lowered = _place(HOME, closed_width, normal)
    points = [HOME, approach, grasp, closed, lifted, back, aligned, lowered, HOME]
    for target in points:
        if any(math.dist(p, h) > 100 for p, h in zip(target, HOME)):
            raise ValueError("空载演示各点距各自初始位置不能超过 100 mm")
    return points, [0., 0., turn, turn, turn, turn, 0., 0., 0.]
