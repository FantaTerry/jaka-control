"""接管前检查与保护事件解释。实时拒发、制动、接续和锁存由原执行器决定。"""
import math

from .edg_link import ProtocolError, read_record


class SafetyStop(ProtocolError):
    """保护已触发。不能由此推断已经停稳或交还控制权。"""


def _rotation_ok(rpy, target, tolerance):
    # Same physical rotation as the C++ preflight, including equivalent Euler encodings.
    def quat(angles):
        x, y, z = (a/2 for a in angles)
        a, b, c = map(math.cos, (x,y,z))
        d, e, f = map(math.sin, (x,y,z))
        return (a*b*c+d*e*f, d*b*c-a*e*f, a*e*c+d*b*f, a*b*f-d*e*c)
    return abs(sum(x*y for x,y in zip(quat(rpy), quat(target)))) >= math.cos(tolerance/2)


def ready(data, *, side="both"):
    """返回模式接口不可用的侧名，供前台提示。设备检查失败一律拒绝。"""
    from .track_snapshot import selected_arms

    manual = []
    for name, arm in selected_arms(data, side).items():
        check_feedback(name, arm)
        if arm.get("mode_rc") == 2 and "mode" not in arm:
            manual.append(name)
        elif "mode_rc" in arm or type(arm.get("mode")) is not int or arm["mode"] != 0:
            raise ValueError(f"{name} 未确认 REAL，mode={arm.get('mode')}，禁止接管")
    return tuple(manual)


def check_feedback(side, arm):
    """仅检查设备反馈。模式须单独核实，本函数不签发运动许可。"""
    from .track_config import cfg
    tool = 2 if side == "left" else 1
    status = arm["status"]
    expected = dict(online=1, powered=1, enabled=1, inpos=1, error=0, estop=0, protective=0,
                    limit=0, drag=0, tool_id=tool, user_id=1, ft_status=1, ft_error=0)
    issues = [f"{k}={status.get(k)}（须为 {v}）" for k, v in expected.items() if status.get(k) != v]
    if not arm["idle"] or issues:
        if not arm["idle"]:
            issues.append("须空闲 " + arm.get("reason", ""))
        raise ValueError(f"{side} 未就绪，" + "，".join(issues))
    if arm["sensor"] != dict(enabled=1, reference="sensor"):
        raise ValueError(f"{side} 腕力模式 {arm['sensor']}，须启用传感器系")
    ft = arm.get("ft", ())
    if len(ft) != 6 or not all(map(math.isfinite, ft)):
        raise ValueError(f"{side} 腕力分量 {len(ft)}/6，须恢复完整读数")
    force, torque = math.hypot(*ft[:3]), math.hypot(*ft[3:])
    if not (force <= cfg.preload_n and torque <= cfg.preload_nm):
        raise ValueError(f"{side} 空载腕力 {force:g} N / {torque:g} N·m，须 ≤{cfg.preload_n:g} N / {cfg.preload_nm:g} N·m")
    for name in ("q", "q_end"):
        q = arm.get(name, ())
        if len(q) != 6 or not all(map(math.isfinite, q)):
            raise ValueError(f"{side} {name} 关节读数无效，须取得六轴完整读数")
    drift = max(abs(x-y) for x, y in zip(arm["q"],arm["q_end"]))
    if not drift <= math.radians(cfg.reference_deg):
        raise ValueError(f"{side} 读取期间关节变化 {math.degrees(drift):g}°，须静止且 ≤{cfg.reference_deg:g}°")
    frames = arm["frames"]
    mass, *cog = frames["payload_kg_mm"]
    if not (frames["user_id"] == 1 and frames["tool_id"] == tool and
            all(len(frames[k]) == 6 and all(map(math.isfinite, frames[k])) for k in ("user", "tool")) and
            math.dist(frames["user"][:3], (0,111.5,0)) <= cfg.frame_mm and
            math.dist(frames["tool"][:3], (0,0,180)) <= cfg.frame_mm and
            _rotation_ok(frames["user"][3:], (math.pi,math.pi,0) if side=="left" else (0,0,0), cfg.frame_rad) and
            _rotation_ok(frames["tool"][3:], (0,0,math.radians(45 if side=="left" else 135)), cfg.frame_rad) and
            abs(mass-2.) <= cfg.payload_kg_tol and math.dist(cog,(0,0,50)) <= cfg.centroid_mm):
        raise ValueError(f"{side} 工装配置不符 {frames}，须复核用户系 1、工具 {tool} 及负载")


def _number(fields, key):
    value = fields.get(key, "")
    try:
        if len(value) <= 40 and value.isascii() and value.isprintable() and math.isfinite(float(value)):
            return value
    except ValueError:
        pass
    return "未知"


def report_evidence(log, directory, side, fields):
    """Optional traces are distinct from the release and motion receipts."""
    if "record_coverage" not in fields:
        return
    try:
        raw = read_record(directory / side / "evidence.txt", 512)
        lines = raw.decode("ascii").splitlines()
        receipt = dict(line.split("=", 1) for line in lines)
        first, dropped = int(receipt["first_saved_slot"]), int(receipt["history_dropped"])
        state = receipt["capture_state"]
        if (not raw.endswith(b"\n") or len(lines) != len(receipt) or min(first, dropped) < 0
                or first != int(fields["first_saved_slot"])):
            raise ValueError("invalid evidence")
        if state == "off":
            return
        if state == "full" and not first and not dropped and fields["record_coverage"] == "full":
            return
        reason = {"quota": "已达录制配额", "no_space": "剩余空间不足",
                  "failed": "诊断写入失败", "empty": "无可录制数据",
                  "tail": f"仅保留尾段，首拍 {first}，覆盖原始读数 {dropped} 条"}.get(state, "记录不一致")
    except (OSError, KeyError, ValueError):
        reason = "缺少可核验的录制回执"
    log.warning(f"会话 {directory.name} {side} 逐拍证据不完整，{reason}")


def stop_reason(fields):
    """Only use this run's verified summary. Never substitute a peak or an old sample."""
    reason = fields["reason"]
    stage = fields.get("fault_stage", "")
    side = fields["side"]
    first = fields.get("first_failure_side", "-1")
    if first in ("0", "1") and ("left", "right")[int(first)] != side:
        return ""  # Consequential peer exits are already in the raw report.
    if fields.get("result") != "aborted" or reason in {
            "manual_stop", "operator_quit", "cancelled_before_start", "peer_lost",
            "interrupted", "interrupted_stop", "unknown_error", "event_link", "display_disconnected"}:
        return ""
    if not reason.isascii() or not reason.isprintable() or len(reason) > 128:
        return ""
    metric = fields.get("fault_metric", "")
    if metric and metric.isascii() and metric.isidentifier() and len(metric) <= 48:
        op = {"gt": ">", "ge": "≥", "lt": "<", "le": "≤"}.get(fields.get("fault_op"), "?")
        joint = fields.get("fault_joint")
        axis = f"J{joint} " if joint in tuple("123456") else ""
        value = f"{axis}{metric} {_number(fields, 'fault_actual')} {op} {_number(fields, 'fault_limit')}"
    elif reason == "following_error":
        value = " ".join(f"{key}={_number(fields, key)}" for key in (
            "follow_mm", "follow_limit_mm", "follow_joint", "follow_deg", "follow_limit_deg"))
        value += "，同一目标拍须同时满足位置和关节限值"
    elif fields.get("first_layer_stop") == "1":
        value = "离散保护触发，实测值与限值未知"
    else:
        return ""
    if metric in {"force_N", "torque_Nm", "repeated_slots"}:
        restore = "排除外力并复核空载腕力"
    elif reason in {"feedback_timeout", "feedback_pair_stamp", "no_fresh_feedback",
                    "late_read", "missed_slot", "send_skew", "cadence", "joint_cadence"}:
        restore = "恢复活动侧反馈和发令时序"
    else:
        restore = "排除故障并复核起点与运动限值"
    stage = stage if stage.isascii() and stage.isidentifier() and len(stage) <= 40 else "未知"
    slot = _number(fields, "last_control_slot")
    return (f"{side} {reason}，{value}，阶段 {stage}，末拍 {slot}，已终止本轮。"
            f"恢复须{restore}，核实活动侧停稳、伺服和 EDG 状态后重新授权")


# 自动制动仍可能发送保持目标，禁止把它显示为已停机或可自动复位。
_PAUSES = {
    "zone_intrusion": "区域 state=1，须清空区域并等待放行",
    "zone_unknown": "区域 state=2，须恢复有效区域判定并等待放行",
    "monitor_pause": "区域 PAUSE，须排查无效输入并等待放行",
    "base_moving": "底盘出现运动",
    "base_stale": "底盘静止证据已过期",
    "base_unknown": "底盘状态或来源未确认",
    "monitor_loss": "区域帧中断或失效，须恢复有效输入（帧龄 ≤{zone_age_ms} ms）",
    "target_loss": "目标帧中断或失效，须恢复连续输入并重新对齐",
    "hand_jump": "手柄或技能目标跳变，须检查映射、速度并重新对齐",
    "target_jump": "目标跳变，须检查目标速度并重新对齐",
    "supervision_stale": "监督回执过期，须恢复回执（年龄 ≤{control_age_ms} ms）",
}


def report_state(log, state, reason, scale, message):
    if state == "BRAKING" and reason in _PAUSES:
        from .track_config import cfg
        tip = _PAUSES[reason].format(zone_age_ms=cfg.zone_age_ms, control_age_ms=cfg.control_age_ms)
        recovery = "停稳后退出本轮，复查底盘并重新授权" if reason.startswith("base_") else "停稳后按提示人工接续"
        log.warning(f"{message} 倍率={scale:.3g}。{tip}，{recovery}")
    else:
        log.info(message)


def report_failure(log, exc):
    """Report at the caller boundary exactly once, after cleanup."""
    # The same exception can reach both a skill boundary and the CLI.
    if getattr(exc, "_jaka_reported", False):
        return
    exc._jaka_reported = True
    show = log.safety_stop if isinstance(exc, SafetyStop) else log.error
    summary = getattr(exc, "summary", "")
    show(summary or str(exc) or "操作中断，请核实设备状态", detail=str(exc) if summary else "")
