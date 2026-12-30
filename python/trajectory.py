"""执行进程内的轨迹校验、一次授权与监督交接。设备自检由 station 负责。"""
import hashlib
import math
from pathlib import Path
import subprocess
import time
from copy import copy
from contextlib import ExitStack, nullcontext

ROOT = Path(__file__).resolve().parents[1]
from .track_snapshot import active_sides, capture, selected_arms
from .runlog import get_logger
from .edg_link import ProtocolError
from .safety import ready

log = get_logger("track")
CASES = ("HOLD", "CARRY", "PAIR", "STREAM")

# 构建脚本和接管前复核共用。入口、任务、技能和执行端一起校验。底盘独立校验，可选相机不在核心包内。
RUNTIME_FILES = (
    "main.py", "tasks/__init__.py", "tasks/grasp_demo.py",
    "build/BIN_SHA256", "build/vendor.sha256",
    "build/plan_check", "build/track_shadow", "build/track_live", "build/libarm_api.so",
    "vendor/lib/libjakaAPI.so", "tracking.ini", "src/track_values.hpp", "arm.py", "robot.py", "gripper.py",
    "python/station.py", "cameras.py", "chassis.py",
    "skills/__init__.py", "skills/grasp.py",
    "python/__init__.py", "python/trajectory.py", "python/track_config.py", "python/dual_arm.py",
    "python/track_snapshot.py", "python/track_inputs.py", "python/track_supervisor.py",
    "python/external_path.py", "python/hand_input.py", "python/zone_input.py",
    "python/runtime.py", "python/permit.py", "python/edg_link.py", "python/runlog.py", "python/safety.py",
)


def require(ok, reason):
    if not ok:
        raise ValueError(reason)


def setup(args):
    from .external_path import load_trajectory, parse_trajectory
    from .track_config import validate_speed
    require(args.case in CASES, "只接受现有空载跟踪任务")
    require(not any(hasattr(args, name) for name in ("level", "axis", "dist_mm", "leg_ms", "ramp_ms")),
            "不接受旧档位和内置往返参数")
    speed = validate_speed(getattr(args, "speed_mm_s", None))
    side = getattr(args, "side", "both")
    active_sides(side)
    knots = None
    if args.case == "HOLD":
        require(args.path is None and args.hand is None and args.zone is None, "原位保持不接受轨迹或外部切换")
    elif args.case == "STREAM":
        require(args.hand is not None and args.path is None, "STREAM 需要实时输入，不接受预录路径")
    else:
        require(args.path is not None and args.hand is None, "CARRY / PAIR 需要显式路径，不接受手柄")
        loader = parse_trajectory if isinstance(args.path, dict) else load_trajectory
        knots = loader(args.path, args.case, speed_mm_s=speed, side=side)
    return dict(speed_mm_s=speed, side=side), knots


def verify_build():
    import sys
    from .track_config import check
    check()
    manifest = ROOT / "build/tracking.sha256"
    require(manifest.resolve() == manifest and manifest.is_file(), "轨迹构建清单路径异常")
    lines = manifest.read_text(encoding="ascii").splitlines()
    missing = set(RUNTIME_FILES)
    digests = {}
    for line in lines:
        digest, name = line.split("  ", 1)
        require(name in missing, f"轨迹构建清单含未知或重复文件 {name}")
        missing.remove(name)
        digests[name] = digest
        f = ROOT / name
        if name.endswith(".py"):
            module = name[:-3].removesuffix("/__init__").replace("/", ".")
            if module in sys.modules:
                require(getattr(sys.modules[module], "__file__", None) == str(f),
                        f"当前进程已加载其他工程的模块 {module}")
        require(f.resolve() == f and f.is_file() and
                hashlib.sha256(f.read_bytes()).hexdigest() == digest, f"构建后发生变化，请核对并重新编译 {name}")
    require(not missing, f"轨迹构建清单缺少 {', '.join(sorted(missing))}")
    for index, name in (("vendor.sha256", "vendor/lib/libjakaAPI.so"), ("BIN_SHA256", "build/libarm_api.so")):
        require((ROOT / "build" / index).read_text("ascii") == f"{digests[name]}  {name}\n",
                f"库与构建清单不一致 {name}")


def prepare_realtime(*, display=True):
    """只检查本进程及子进程可用的额度，实际 FIFO/RR 由两个 C++ 工作线程设置并回读。"""
    import resource
    from .track_config import cfg
    limit = getattr(resource, "RLIMIT_RTPRIO", None)
    if limit is None:
        raise RuntimeError("当前平台不支持 Linux 实时调度额度，请在 robot130 上运行")
    soft, hard = resource.getrlimit(limit)
    priority = cfg.rt_priority
    if soft != resource.RLIM_INFINITY and soft < priority:
        if hard == resource.RLIM_INFINITY or hard >= priority:
            resource.setrlimit(limit, (priority, hard))
            soft, hard = resource.getrlimit(limit)
    if soft != resource.RLIM_INFINITY and soft < priority:
        detail = (f"实时额度不足，rtprio={soft}/{hard}，需要 {priority}。"
                  "请从新 SSH 会话启动，或保存工作后重启 VSCode 远程服务并重连。"
                  "用 python3 -B main.py rt 核对。")
        if cfg.rt_required:
            raise RuntimeError(detail + "已在读柜前退出。")
        log.warning(detail + "配置允许普通调度。")
    else:
        (print if display else log.debug)(f"实时额度 rtprio={soft}/{hard}，目标优先级 {priority}。实际调度以双侧 scheduler 回读为准。")


def _values(data, side, field):
    arms = selected_arms(data, side)
    for name in active_sides(side):
        values = arms[name].get(field)
        require(isinstance(values, (list, tuple)) and len(values) == 6 and
                all(type(v) in (int, float) and math.isfinite(v) for v in values),
                f"{name} {field} 需要六个有限读数")
        yield from values


def payload(args, config, knots, data):
    from .external_path import path_packet
    from .track_config import cfg, validate_speed
    speed = validate_speed(args.speed_mm_s)
    side = getattr(args, "side", "both")
    require(config == dict(speed_mm_s=speed, side=side), "速度或活动侧与已检查的路径不一致")
    require(bool(knots) == (args.case in ("CARRY", "PAIR")), "路径与任务类型不一致")
    flag = int(args.zone is not None)
    row = [f"V{cfg.schema_version}", side, speed, args.case, flag]
    q = _values(data, side, "q")
    ends = knots.get("action_ends") if knots else None
    actions = "A " + " ".join(map(str, [len(ends), *ends])) + " " if ends else ""
    return (" ".join(map(str, row)) + "\n" + " ".join(map(str, q)) + "\n" +
            (actions + path_packet(knots) if knots else "")).encode("ascii")


def review_packet(binary, data, side, body):
    """同一份已预检正文、活动侧、构建配置和授权时钟一次交给执行器。"""
    from .track_config import cfg
    require(body.startswith(f"V{cfg.schema_version} {side} ".encode("ascii")), "轨迹与授权活动侧不符")
    force = " ".join(map(str, _values(data, side, "ft"))) + "\n"
    boot = Path("/proc/sys/kernel/random/boot_id").read_text().strip()
    header = (f"TRACK-4 {boot} {binary.name} {data['wall']} {data['stamp']} {data['wall']} "
              f"{side} {cfg.digest} Y\n")
    return (header + force).encode("ascii") + body


def _log_profile(profile, case, speed_mm_s, *, side="both"):
    log.debug(f"tracking.ini {profile.digest[:12]}  请求峰速 {speed_mm_s:g} mm/s，"
              f"工位规划上限 {profile.plan_speed_mm_s:g} mm/s，发令上限 {profile.tcp_limit_mm_s:g} mm/s，"
              f"jointVel 投影预警 {profile.feedback_warn_mm_s:g} mm/s。")
    log.debug(f"关节发令上限 {profile.joint_speed_deg_s:g}°/s，关节预警 {profile.joint_warn_deg_s:g}°/s。"
              "反馈超速仅预警，发令限速、静止和停稳检查仍生效。")
    log.debug(f"单臂跟踪硬限 {profile.follow_mm:g} mm / {profile.follow_deg:g}°。")
    if side == "both":
        log.debug(f"双臂发令时差上限 {profile.skew_us/1000:g} ms。")
    log.debug(f"有效反馈帧龄达到 {profile.feedback_timeout_ms} ms 即拒发，重复帧不续期。")
    targets = {
        "CARRY": ("双臂相对误差", profile.carry_relative_mm),
        "PAIR": ("路径误差", profile.pair_path_mm),
        "STREAM": ("目标误差", profile.stream_target_mm),
    }
    if case in targets and (case != "CARRY" or side == "both"):
        label, limit = targets[case]
        log.debug(f"{case} {label} ≤ {limit:g} mm，仅用于任务评价，不改变运行保护。")


def run(args, *, task=None):
    args = copy(args)  # Keep this run's side and mode independent of later caller edits.
    config, knots = setup(args)
    side = config["side"]
    require(task is None or task.side == side, "活动侧与任务不一致")
    require(args.mode in ("live", "shadow"), "无效的跟踪模式")
    require(side == "both",
            "单侧作业尚未核定另一侧隔离、工作空间和公共保护条件，读柜前拒绝接管")
    if args.grasp_demo:
        require(side == "both" and args.case == "PAIR" and args.mode == "live", "抓取演示须使用双臂实机")
        if args.zone is None:
            from tasks.grasp_demo import make_path
            require(knots == make_path(speed_mm_s=args.speed_mm_s), "自定义抓取点须提供有效的 --zone 区域源")
    verify_build()
    prepare_realtime(display=False)
    require(task is not None and task._runtime is not None, "接管须通过工位服务提交 Job")
    require(args == task._args, "任务范围与工位作业不一致")
    task._runtime.check()
    if args.grasp_demo:
        from tasks.grasp_demo import run as grasp
        with ExitStack() as stack:
            return grasp(_GraspSession(stack, args, config, knots, task))
    return _execute(args, config, knots, task)


class _GraspSession:
    """单次工位作业的受限接口。任务不能替换路径、跨作业复用检查或自行上电。"""
    def __init__(self, stack, args, config, knots, task):
        self.stack, self.args, self.task = stack, args, task
        self.config, self.knots = config, knots
        self.source = self.data = None
        self.used = False

    def check_before_prepare(self, control, requirements):
        from .runtime import _grasp_scope
        from .station import begin_grasp
        _grasp_scope(control, requirements)
        require(self.source is None, "不可重复准备")
        self.source = begin_grasp(self.stack, self.args, self.task)

    def check_after_prepare(self):
        from .station import prepared_grasp
        require(self.source is not None and self.data is None, "准备顺序错误")
        self.task._runtime.check()
        self.data = prepared_grasp(self.source, self.task)

    def follow(self):
        require(self.data is not None and not self.used, "需完成两次检查且只能执行一次")
        self.used = True
        return _execute(self.args, self.config, self.knots, self.task, self.source, self.data)


def _grasp_path(args, config, template, data):
    """用本次准备后的关节正解生成首点。HOLD 仅供 plan_check 计算，不提交给执行器。"""
    from .external_path import parse_trajectory, time_pair
    from .track_config import cfg
    probe = copy(args)
    probe.case, probe.path, probe.zone = "HOLD", None, None
    result = subprocess.run([str(ROOT / "build/plan_check")], cwd=ROOT,
                            input=payload(probe, config, None, data), capture_output=True)
    require(result.returncode == 0, "双臂起点正解失败 " + result.stderr.decode(errors="replace"))
    fields = result.stdout.splitlines()[0].split()
    require(len(fields) == 9 and fields[:3] == [b"base_link", b"origin", b"mm"], "起点坐标格式不符")
    xyz = list(map(float, fields[3:]))
    require(all(map(math.isfinite, xyz)), "双臂起点无效")
    current = [xyz[:3], xyz[3:]]
    points = [row[1:] for row in template["knots"]]
    home, yaw = points[0], template["yaw_deg"]
    if args.grasp_start == "current":
        # 两臂分别复用原九点相对位移，末点回到本轮实测位置。
        points = [[[x + (v - h) for x, v, h in zip(now, target, ref)]
                   for now, target, ref in zip(current, pair, home)] for pair in points]
    elif args.grasp_start != "preset":
        raise ValueError("未知的空载演示起点")
    # 九点动作的相对行程不包含前面的定姿移位。整条轨迹一起预检和授权。
    require(all(math.dist(p, ref) <= 100 for pair in points for p, ref in zip(pair, points[0])),
            "九点动作超出所选起点 100 mm 范围")
    if args.grasp_start == "preset" and any(math.dist(a, b) > cfg.path_start_mm for a, b in zip(current, home)):
        points = [current, *points]
        yaw = [0., *yaw]
    path = time_pair(points, yaw, speed_mm_s=args.speed_mm_s)
    path["action_ends"] = list(range(1, len(points)))
    return parse_trajectory(path, "PAIR", speed_mm_s=args.speed_mm_s)


def _execute(args, config, knots, task, source=None, data=None):
    from .track_inputs import TrackInputs
    from .track_config import cfg
    side = config["side"]
    log.info(f"{args.mode} {args.case} {args.speed_mm_s:g} mm/s，读取并预检 {side}")
    _log_profile(cfg, args.case, args.speed_mm_s, side=side)
    if source is None:
        data = capture(side=side)
    manual = ready(data, side=side)
    template = knots
    start = getattr(args, "grasp_start", None)
    if start is not None:
        knots = _grasp_path(args, config, template, data)
    for name in active_sides(side):
        a = data["arms"][name]
        log.debug(f"{name} q rad {a['q']} TCP 用户系 mm/rad {a['tcp']} 腕力 {a.get('ft')}")
    # 仅对自动生成的空载路径调整计时。授权前用同一组关节读数重新预检，绝不重发运动。
    original = knots
    for factor in (1, 2, 4):
        if factor > 1:
            from .external_path import parse_trajectory
            rows = [[t * factor, *pair] for t, *pair in original["knots"]]
            knots = parse_trajectory(dict(original, knots=rows), "PAIR", speed_mm_s=args.speed_mm_s)
        task._runtime.check()
        body = payload(args, config, knots, data)
        probe = subprocess.run([str(ROOT / "build/plan_check")], cwd=ROOT, input=body,
                               capture_output=True, check=False)
        if (not args.grasp_demo or start not in ("current", "preset") or
                probe.returncode != 2 or probe.stderr.strip() != b"planned_joint_speed"):
            break
    require(probe.returncode == 0, "起点和已知目标检查失败 " + probe.stderr.decode(errors="replace"))
    log.debug(probe.stdout.decode(errors="replace").strip())
    from . import track_supervisor
    require(not task._cancelled, "接管已取消")
    binary = ROOT / "build" / ("track_" + args.mode)
    inputs = nullcontext(source) if source is not None else TrackInputs(
        hand_path=args.hand, zone_path=args.zone, side=side)
    with inputs as source:
        yaw = knots.get("yaw_deg") if knots else None
        orientation = (f"手腕绕 base_link Z 偏转 {min(yaw):+.3f}° 至 {max(yaw):+.3f}°，请核实夹爪旋转扫过的空间"
                       if yaw and any(yaw) else "锁定起始姿态")
        ident = str(data["wall"])
        review = review_packet(binary, data, side, body)
        action = [
            f"会话 {ident}，{side} {args.case}，请求峰速 {args.speed_mm_s:g} mm/s，配置 {cfg.digest}",
            "接管伺服并发令" if args.mode == "live" else "启停 EDG，零伺服发令",
            f"基座安装间距 223 mm，{orientation}",
            f"区域 {str(args.zone)!r}" if args.zone else "无相机区域输入，须有独立工作区防护",
        ]
        if args.grasp_demo:
            if start == "current":
                action.append("双臂从各自当前位置开始，结束后返回各自起点。须核实转腕、内收时两臂及夹爪之间的净空。")
            elif start == "preset":
                if len(knots["knots"]) > len(template["knots"]):
                    first, home = knots["knots"][:2]
                    left, right = (math.dist(a, b) for a, b in zip(first[1:], home[1:]))
                    action.append(f"保持当前腕姿同步直线移至预设起点，左臂 {left:.1f} mm，右臂 {right:.1f} mm。"
                                  "随后执行九点动作并返回预设起点。须核实本次移位全程两臂互不干涉且沿途无障碍。")
                else:
                    action.append("双臂已在预设起点容差内，无移位段。")
            if factor > 1:
                action.append(f"为满足单轴限速，各段时长已调整为原来的 {factor} 倍，计划用时 {knots['knots'][-1][0]/1000:.1f} 秒。")
            action.append("本次演示不连接或监测底盘。现场须已独立锁止底盘、隔离其他驱动源，并保持至交还。仅当前静止不得确认。")
        for name in manual:
            action.append(f"{name} {data['arms'][name]['ip']} 模式查询 rc=2。须在该柜示教器核实为实机，无法核实请取消。")
        if knots:
            points = knots["knots"]
            action.append(f"base_link 路径 {len(points)} 点，末点（ms、mm）{points[-1]}，计划 SHA256 {hashlib.sha256(body).hexdigest()}")
        elif args.hand:
            action.append(f"手柄 {str(args.hand)!r}，仅预检起点，后续目标逐拍校验，累计行程不受限，需新的中立和激活沿")
        else:
            action.append(f"原位保持 {cfg.hold_slots*cfg.period_ms/1000:g} 秒")
        action.append("逐柜核对 REAL、空载、静止、无待恢复任务、无其他控制端。核实整段净空、独立防护与急停。确认后自动开始。")
        expires = data["stamp"] + cfg.review_ms * 1_000_000
        require(data["stamp"] <= time.monotonic_ns() < expires, "复核已过期")
        runtime = task._runtime
        runtime.authorize("\n".join(action), hashlib.sha256(review).hexdigest(), expires)
        require(not task._cancelled, "接管已取消")
        verify_build()
        require(task._runtime is runtime and args == task._args and
                setup(args) == (config, template) and payload(args, config, knots, data) == body,
                "确认期间任务范围或路径发生变化，请重新提交")
        task._runtime.check()
        require(data["stamp"] <= time.monotonic_ns() < expires, "确认已过期")
        task._review_until_ns = expires
        log.info(f"会话 {ident}，记录目录 data/{ident}")
        try:
            track_supervisor.run(binary, review, ident, source, args.case=="STREAM", task=task, side=side)
            result = task._outcome()
        except ProtocolError:
            raise
        except (OSError, RuntimeError, ValueError, KeyboardInterrupt) as exc:
            raise RuntimeError(f"未确认正常结束，核实 {side} 停止、伺服和 EDG 状态。{exc}") from exc
    log.info(f"{ident} {result.status}，{side} 退出与位置复核通过")
    return result
