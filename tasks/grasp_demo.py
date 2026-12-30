"""双臂空载演示。几何和估时可离线使用，运行仅接受工位本次已预约的会话。"""
import json
from pathlib import Path

from python.external_path import parse_trajectory, time_pair, unique_fields
from python.track_config import cfg
from skills.grasp import STAGES, get_grasp_pose, waypoints

CONTROL = frozenset({"left", "right"})
REQUIRE = {"base": "isolated", "workspace": "guarded"}


def make_path(grasp=None, *, speed_mm_s=cfg.plan_speed_mm_s):
    """只在未提供输入时使用示例。指定的字典或 JSON 有误即拒绝。"""
    if grasp is None:
        grasp = get_grasp_pose()
    elif isinstance(grasp, (str, Path)):
        grasp = json.loads(Path(grasp).read_text(encoding="utf-8-sig"), object_pairs_hook=unique_fields)
    points, yaw = waypoints(grasp)
    if len(points) != len(STAGES):
        raise ValueError("抓取节点与动作名不一致")
    path = time_pair(points, yaw, speed_mm_s=speed_mm_s)
    path["action_ends"] = list(range(1, len(points)))
    return parse_trajectory(path, "PAIR", speed_mm_s=speed_mm_s)


def run(r):
    """沿用已就绪的双臂。准备前后复核双臂，底盘须在现场独立锁止。"""
    r.check_before_prepare(CONTROL, REQUIRE)
    r.check_after_prepare()
    return r.follow()
