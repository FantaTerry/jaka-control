"""One validated tracking profile for the Python UI and the native binaries."""
import argparse
from collections import namedtuple
import configparser
import hashlib
import math
import json
import os
from pathlib import Path
import tempfile

ROOT = Path(__file__).resolve().parents[1]
INI = ROOT / "tracking.ini"
HEADER = ROOT / "src" / "track_values.hpp"


# 校验边界沿用旧代码已有的范围。工位实际许可值只读 tracking.ini，缺失或越界均拒绝。
SCHEMA = {
    "station": dict(station_wait_ms=(1000,60000), station_poll_ms=(50,500),
        station_confirm_ms=(5000,300000), grip_force=(20,100), grip_speed=(1,100),
        grip_init_wait_ms=(2000,10000), grip_fault_register=(-1,65535)),
    "trajectory": dict(schema_version=(2,2), plan_speed_mm_s=(.01,26.),
        tcp_limit_mm_s=(.01,30.), feedback_warn_mm_s=(.01,30.),
        joint_speed_deg_s=(.01,4.), joint_warn_deg_s=(.01,4.), path_start_mm=(1e-7,1.),
        accel_mm_s2=(1.,200.), jerk_mm_s3=(1.,4000.), joint_accel_deg_s2=(1.,40.),
        brake_budget_mm=(.1,10.),
        min_segment_ms=(64,1000), max_knots=(2,10000),
        check_max_slots=(1000,1000000), slow_scale=(.01,.30), blend_ms=(80,1000),
        hold_slots=(250,2500)),
    "targets": dict(carry_relative_mm=(1e-6,1e5), pair_path_mm=(1e-6,1e5),
        stream_target_mm=(1e-6,1e5), goal_time_ms=(100,60000)),
    "following": dict(follow_window=(1,8), follow_mm=(1e-7,1.), follow_deg=(1e-7,1.),
        feedback_rpy_rad=(1e-7,math.radians(1.))),
    "settling": dict(settle_mm=(1e-7,1.), settle_deg=(1e-7,1.), align_mm=(1e-7,1.),
        post_deg=(1e-7,1.), post_mm=(1e-7,1.),
        settle_rad_s=(1e-6,.001), settle_speed=(.001,.10), settle_slots=(25,125),
        settle_timeout_slots=(125,1250),
        post_wait_ms=(200,1000)),
    "kinematics": dict(wrist_yaw_deg=(0.,5.), joint_margin_deg=(2.,10.), branch_deg=(20.,45.), rpy_cos_min=(.25,.9),
        status_vel_tol=(1e-10,1e-6)),
    "reference": dict(reference_interval_ms=(300,1000), reference_window_ms=(1000,3000),
        reference_deg=(1e-7,1.), reference_mm=(1e-7,1.), status_deg=(1e-7,1.),
        stationary_deg=(1e-7,1.), stationary_mm=(1e-7,1.), frame_mm=(1e-7,1.),
        frame_rad=(1e-7,math.radians(1.)), centroid_mm=(1e-7,1.), home_mm=(1e-7,1.),
        home_rad=(1e-7,math.radians(1.)), probe_deg=(1e-7,1.), probe_tol_mm=(1e-7,1.),
        probe_tol_rad=(1e-7,math.radians(1.)),
        still_rad_s=(1e-6,.001),
        baseline_speed=(.001,1.), baseline_slots=(125,250),
        payload_kg_tol=(1e-6,.001), probe_mm=(1.,4.)),
    "wrench": dict(preload_n=(.01,2.), preload_nm=(.01,.35), channel_n=(.01,.8),
        channel_nm=(.01,.2), zero_n=(.01,.6), zero_nm=(.01,.15),
        cut_n=(.1,15.), cut_nm=(.01,2.5), frozen_n=(.1,2.), frozen_slots=(2,32)),
    "inputs": dict(**{f"{arm}_axis_{k}":(-3,3) for arm in ("left","right") for k in (1,2,3)},
        hand_gain=(.00001,1.), hand_jump_speed=(.01,30.), sample_ms=(10,40),
        filter_slots=(2,20), stream_smooth_slots=(2,20), zone_scale=(.01,.30), hand_age_ms=(10,80),
        zone_clear_ms=(0,60000), zone_age_ms=(10,80), control_age_ms=(8,80),
        telemetry_age_ms=(16,200), first_status_ms=(100,5000), zone_wait_ms=(100,5000),
        heartbeat_ms=(8,100), heartbeat_timeout_ms=(50,500), cleanup_ms=(2000,30000),
        review_ms=(10000,300000)),
    "feedback": dict(feedback_timeout_ms=(16,40), sample_period_us=(1000,4000),
        prepare_us=(250,3750), sample_guard_us=(50,750), history_frames=(4096,131072)),
    "timing": dict(phase_align=(0,1), phase_bracket_us=(100,2000), min_cadence_us=(7600,7999), max_cadence_us=(8001,10000),
        skew_us=(1,1000), sync_fast_us=(0,100), timer_slack_ns=(1,50000), qualify_ms=(250,1000), pair_lock_ms=(200,2000),
        pair_align_ms=(200,1000), cpu_count=(2,256), left_cpu=(0,255),
        right_cpu=(0,255), cpu_width=(1,32), control_cpus=(1,31),
        rt_priority=(0,20), rt_required=(0,1), rt_cpu_ms=(50,200), record_slots=(4096,32768)),
    "fixed": dict(period_ms=(8,8), late_us=(2000,2000)),
}


def _record(name, schema):
    return namedtuple(name, [key for section in schema.values() for key in section] + ["digest"])


Values = _record("Values", SCHEMA)


GROUPS = {
    "trajectory": dict(dynamics="accel_mm_s2 jerk_mm_s3 joint_accel_deg_s2", braking="blend_ms brake_budget_mm"),
    "station": dict(grip="grip_force grip_speed grip_init_wait_ms",
        station_ms="station_wait_ms station_poll_ms station_confirm_ms"),
    "inputs": dict(left_map="left_axis_1 left_axis_2 left_axis_3", right_map="right_axis_1 right_axis_2 right_axis_3",
        hand="hand_gain hand_jump_speed", stream_windows="filter_slots stream_smooth_slots",
        source_ms="hand_age_ms zone_age_ms", supervisor_ms="control_age_ms telemetry_age_ms",
        heartbeat="heartbeat_ms heartbeat_timeout_ms", startup_ms="first_status_ms zone_wait_ms",
        session_ms="review_ms cleanup_ms"),
    "feedback": dict(sampling_us="sample_period_us prepare_us sample_guard_us"),
    "settling": dict(speed="settle_rad_s settle_speed", samples="settle_slots settle_timeout_slots"),
    "wrench": dict(preload="preload_n preload_nm", channel="channel_n channel_nm", zero="zero_n zero_nm",
        cut="cut_n cut_nm", frozen="frozen_n frozen_slots"),
    "kinematics": dict(angles="joint_margin_deg branch_deg rpy_cos_min"),
    "reference": dict(rpc_ms="reference_interval_ms reference_window_ms", baseline="baseline_speed baseline_slots"),
    "timing": dict(phase="phase_align phase_bracket_us", cadence_us="min_cadence_us max_cadence_us",
        sync_us="skew_us sync_fast_us", qualification_ms="qualify_ms pair_lock_ms pair_align_ms",
        cores="cpu_count left_cpu right_cpu", cpu_group="cpu_width control_cpus",
        realtime="rt_priority rt_required rt_cpu_ms"),
    "targets": dict(quality_mm="carry_relative_mm pair_path_mm stream_target_mm"),
}


def _expand(p, *, groups=GROUPS, schema=SCHEMA):
    for group, mappings in groups.items():
        if group not in p:
            continue
        section = p[group]
        for label, fields in mappings.items():
            if label not in section:
                continue
            names, data = fields.split(), section.pop(label).split()
            if len(data) != len(names) or any(name in section for name in names):
                raise ValueError(f"tracking.ini [{group}] {label} 须独立填写 {len(names)} 列")
            section.update(zip(names, data))
    if "fixed" not in p:
        p["fixed"] = {key:str(bounds[0]) for key, bounds in schema["fixed"].items()}


def _parse(raw):
    p = configparser.ConfigParser(interpolation=None, inline_comment_prefixes=("#",))
    p.optionxform = str
    try:
        p.read_string(raw.decode("utf-8-sig"))
    except (UnicodeError, configparser.Error) as exc:
        raise ValueError(f"tracking.ini 格式错误 {exc}") from exc
    return p


def _read_values(raw, p, schema, record):
    if p.defaults() or set(p.sections()) != set(schema):
        raise ValueError(f"tracking.ini 分组不符 {set(p.sections()) ^ set(schema)}")
    values = {}
    for section, fields in schema.items():
        if set(p[section]) != set(fields):
            raise ValueError(f"tracking.ini [{section}] 缺失或多余 {set(p[section]) ^ set(fields)}")
        for name, (lower, upper) in fields.items():
            try:
                x = type(lower)(p[section][name])
            except ValueError as exc:
                raise ValueError(f"tracking.ini {name} 格式无效") from exc
            if not lower <= x <= upper:
                raise ValueError(f"tracking.ini {name} 允许范围 [{lower}, {upper}]")
            values[name] = x
    c = record(**values, digest=hashlib.sha256(raw).hexdigest())
    if c.period_ms*1000 % c.sample_period_us or c.sample_guard_us >= c.sample_period_us:
        raise ValueError("tracking.ini 反馈采样间隔须整除控制周期，且大于预采余量")
    if "prepare_us" in schema["feedback"]:
        if not c.sample_guard_us < c.prepare_us <= c.sample_period_us - 250:
            raise ValueError("tracking.ini prepare_us 须大于采样余量，且距离上一周期至少 250 μs")
        if c.control_cpus >= c.cpu_width:
            raise ValueError("tracking.ini 每组 CPU 须分别给控制线程和 SDK 至少预留一个核")
        if c.rt_required and not c.rt_priority:
            raise ValueError("tracking.ini 强制实时调度时 rt_priority 须大于 0")
    if 0 <= c.grip_fault_register <= 514:
        raise ValueError("未确认故障寄存器须使用 -1，禁止与已有状态寄存器重叠")
    if c.station_poll_ms >= c.station_wait_ms:
        raise ValueError("工位回读时间不一致")
    for side in ("left","right"):
        if sorted(abs(values[f"{side}_axis_{i}"]) for i in (1,2,3)) != [1,2,3]:
            raise ValueError(f"tracking.ini {side} 轴映射错误")
    if not (c.settle_mm <= c.follow_mm and
            c.settle_deg <= c.follow_deg and c.settle_slots < c.settle_timeout_slots and
            c.settle_slots < c.baseline_slots < c.hold_slots and
            c.reference_interval_ms < c.reference_window_ms):
        raise ValueError("tracking.ini 跟踪、停稳或起点参数不一致")
    age = c.control_age_ms if hasattr(c, "control_age_ms") else c.manual_age_ms
    if not (c.blend_ms % c.period_ms == 0 and c.heartbeat_ms*2 <= c.heartbeat_timeout_ms and
            min(c.hand_age_ms,c.zone_age_ms,age) >= c.sample_ms+c.period_ms and
            c.telemetry_age_ms < c.heartbeat_timeout_ms):
        raise ValueError("tracking.ini 轨迹或通道时序不一致")
    if hasattr(c, "control_age_ms") and not c.sample_ms+2*c.period_ms <= c.control_age_ms < c.telemetry_age_ms:
        raise ValueError("监督暂停须早于失联退出")
    if (abs(c.left_cpu-c.right_cpu) < c.cpu_width or
            max(c.left_cpu,c.right_cpu)+c.cpu_width > c.cpu_count):
        raise ValueError("tracking.ini CPU 分组重叠或越界")
    if not (c.zero_n <= c.preload_n < c.cut_n and c.zero_nm <= c.preload_nm < c.cut_nm):
        raise ValueError("tracking.ini 腕力阈值不一致")
    return c


def _check_dynamics(c, plan):
    slots = math.floor(min(c.blend_ms, 2000*c.brake_budget_mm/plan) / c.period_ms)
    seconds = slots*c.period_ms/1000
    stream_delay = (c.filter_slots+c.stream_smooth_slots-2)*.5*c.period_ms/1000
    dt = c.period_ms/1000
    # STREAM input can stop abruptly. Bound both running-mean derivatives.
    n, m = c.filter_slots, c.stream_smooth_slots
    if (plan > c.accel_mm_s2 * max(n, m) * dt or
            2 * plan > c.jerk_mm_s3 * n * m * dt**2 or
            1.5*plan > c.accel_mm_s2*seconds or 6*plan > c.jerk_mm_s3*seconds**2 or
            plan*stream_delay > c.brake_budget_mm):
        raise ValueError("平滑时间、指令余程和动力学配置不一致")


def load(raw):
    p = _parse(raw)
    _expand(p)
    c = _read_values(raw, p, SCHEMA, Values)
    # 按最小发令间隔复核全周期的最大规划步长。实测预警不参与发令资格。
    if c.plan_speed_mm_s * c.period_ms * 1000 > c.tcp_limit_mm_s * c.min_cadence_us:
        raise ValueError("规划峰速与 TCP 发令时序预算不一致")
    if c.history_frames * c.sample_period_us < c.record_slots * c.period_ms * 1000:
        raise ValueError("原始读取记录的时间覆盖范围小于控制记录")
    if 0 < c.zone_clear_ms < c.zone_age_ms:
        raise ValueError("净空窗口不得短于源有效期，未核定填 0")
    _check_dynamics(c, c.plan_speed_mm_s)
    return c


def render(c):
    if type(c) is not Values or c != cfg:
        raise ValueError("仅允许从当前已校验的 tracking.ini 生成编译配置")
    lines = ["// Generated from tracking.ini. Do not edit.", "#pragma once", "namespace trackcfg {"]
    for name, value in c._asdict().items():
        if name == "digest":
            lines.append(f'inline constexpr char digest[] = "{value}";')
        else:
            kind = "int" if type(value) is int else "double"
            lines.append(f"inline constexpr {kind} {name} = {value!r};")
    if c.digest != hashlib.sha256(RAW).hexdigest():
        raise ValueError("tracking.ini 配置摘要不一致")
    # Preserve exactly the validated bytes in every session, even after later edits.
    lines.append("inline constexpr char snapshot[] = " + json.dumps(RAW.decode("utf-8"), ensure_ascii=False) + ";")
    return ("\n".join(lines) + "\n}\n").encode("utf-8")


def check():
    if INI.read_bytes() != RAW or not HEADER.is_file() or HEADER.read_bytes() != render(cfg):
        raise ValueError("tracking.ini 与编译配置不一致，请核对并执行 bash build.sh")


RAW = INI.read_bytes()
cfg = load(RAW)


def validate_speed(speed_mm_s, profile=cfg):
    """校验任务请求，不降级、不截断，也不改写保护预算。"""
    if (type(speed_mm_s) not in (float, int) or not 0 < speed_mm_s <= profile.plan_speed_mm_s
            or not math.isfinite(speed_mm_s)):
        raise ValueError(f"speed_mm_s 须为正数且不超过工位规划上界 {profile.plan_speed_mm_s:g} mm/s")
    return float(speed_mm_s)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--generate", action="store_true")
    if parser.parse_args().generate:
        content = render(cfg)
        if not HEADER.is_file() or HEADER.read_bytes() != content:
            with tempfile.NamedTemporaryFile(dir=HEADER.parent, delete=False) as f:
                f.write(content)
            os.replace(f.name, HEADER)
    check()
    print("跟踪配置已校验", cfg.digest)
