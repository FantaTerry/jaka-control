"""Ordinary RPC snapshots. No EDG, servo, camera or device setters."""
import time

SIDES = ("left", "right")


def active_sides(side):
    """保留物理侧名。禁止由在线设备数量推断或缩小本次选择。"""
    if type(side) is not str or side not in (*SIDES, "both"):
        raise ValueError("side 须为 left、right 或 both")
    return SIDES if side == "both" else (side,)


def selected_arms(data, side):
    sides = active_sides(side)
    arms = data.get("arms")
    if type(arms) is not dict or set(arms) != set(sides):
        raise ValueError(f"快照与活动侧 {side} 不符")
    return arms


def read_arm(arm, *, state=None):
    """读取设备反馈。普通自检不查询控制柜模式。"""
    if state is None:
        state = arm.status()
    data = dict(status=state, ip=arm.ip, t=time.monotonic_ns())
    # 本机单调时钟上各项 RPC 返回时刻，不充当控制柜采样时刻。
    received = data["received_ns"] = dict(status=data["t"])

    def save(field, value):
        data[field] = value
        received[field] = time.monotonic_ns()

    save("q", arm.joints())
    save("tcp", arm.tcp())
    save("frames", arm.frames())
    try:
        save("idle", arm.idle(powered_off=True) if not state["powered"] else arm.idle())
    except RuntimeError as err:
        data.update(idle=False, reason=str(err))
    save("sensor", arm.sensor())
    if state["ft_status"] == 1 and state["ft_error"] == 0:
        save("ft", arm.wrench(3))
    save("q_end", arm.joints())
    data["end"] = time.monotonic_ns()
    return data


def capture(*, side="both"):
    """接管前另查模式。仅保留接口返回 2 的例外，不伪造模式标志。"""
    from arm import Arm, ArmError
    out = dict(stamp=time.monotonic_ns(), wall=time.time_ns(), arms={})
    for name in active_sides(side):
        with Arm(name) as arm:
            row = read_arm(arm)
            try:
                row["mode"] = arm.mode()
            except ArmError as exc:
                if exc.stage != "mode" or exc.rc != 2:
                    raise
                row["mode_rc"] = exc.rc
            row["end"] = row["received_ns"]["mode"] = time.monotonic_ns()
            out["arms"][name] = row
    return out
