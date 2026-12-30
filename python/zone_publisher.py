"""Publish CameraZone results to a local FIFO only after explicit approval.

Run from the project root with python3 -B -m python.zone_publisher --help.
The verified JSON pins ok=true, serial, backend, four ordered corners3d in
RGB optical metres, near_m, height_m, body_parts and max_pair_skew_us.
The operator must verify the physical placement remains unchanged.
"""
import argparse
import hashlib
import secrets
from contextlib import contextmanager
import json
import math
import os
from pathlib import Path
import stat
import sys
import time

from .external_path import unique_fields, xyz
from .permit import confirm_y
from .runlog import get_logger
from .track_config import cfg
from .zone_input import ZoneEvidence, thresholds

log = get_logger("zone")


def _calibration(path, backend, serial):
    if not stat.S_ISREG(path.lstat().st_mode):
        raise ValueError("请指定独立的现场区域标定文件")
    raw = path.read_bytes()
    calibration = json.loads(raw, object_pairs_hook=unique_fields)
    if (not serial.strip() or type(calibration) is not dict or calibration.get("ok") is not True
            or calibration.get("serial") != serial or calibration.get("backend") != backend):
        raise ValueError("区域标定未通过核验或与指定相机不匹配")
    corners = calibration.get("corners3d")
    if type(corners) is not list or len(corners) != 4:
        raise ValueError("需要四个彩色光学系地面角点，单位米")
    points = [xyz(p, "corners3d") for p in corners]
    if any(p[2] <= 0 for p in points):
        raise ValueError("区域角点必须在相机前方")

    # Reject degenerate or crossing boundaries before a camera can be opened.
    # Ground vertices are projected onto one fitted plane by the calibration tool.
    edges = [[y-x for x, y in zip(a, b)] for a, b in zip(points, points[1:]+points[:1])]
    normals = []
    for a, b in zip(edges, edges[1:]+edges[:1]):
        cross = [a[i-2]*b[i-1] - a[i-1]*b[i-2] for i in range(3)]
        length = math.hypot(*cross)
        if not 0 < length < math.inf:
            raise ValueError("区域角点重复或共线")
        normals.append([x/length for x in cross])
    if any(math.dist(n, normals[0]) > 1e-4 for n in normals[1:]):
        raise ValueError("区域须是按边界顺序排列的共面凸四边形")
    near, height, parts, skew = thresholds(calibration)
    profile = dict(serial=serial, backend=backend, calibration_sha256=hashlib.sha256(raw).hexdigest(),
                   near_m=near, height_m=height, body_parts=parts, max_pair_skew_us=skew)
    return points, profile


@contextmanager
def _writer(path):
    info = path.lstat()
    if not stat.S_ISFIFO(info.st_mode):
        raise ValueError("区域输出必须为已有命名管道，不接受普通文件或符号链接")
    fd = os.open(path, os.O_WRONLY | os.O_NONBLOCK | os.O_NOFOLLOW | os.O_CLOEXEC)
    try:
        if not os.path.samestat(info, os.fstat(fd)):
            raise ValueError("命名管道已被替换")
        yield fd
    finally:
        os.close(fd)


def _age_ms(stamp, received):
    # 两个年龄分别在自己的时钟域内计算，设备时间只用于核对配对。
    elapsed = time.monotonic_ns() // 1_000_000 - stamp
    age = time.time() - received
    if elapsed < 0 or not math.isfinite(age) or age < 0:
        raise ValueError("相机时间戳无效")
    return max(elapsed, age * 1000)


def _publish(camera, zone, fd, profile, *, calibration_file=None):
    # 不把上一条采集流的异常归到下一台相机。
    events = get_logger("zone")
    seq, last_stamp, last_received = 0, 0, 0
    profile = dict(profile, source_id=secrets.token_hex(32))
    evidence = ZoneEvidence()
    while True:
        frame = camera.read()
        stamp = getattr(frame, "sample_ms", None)
        received = getattr(frame, "t_sys", None)
        if (type(stamp) is not int or stamp <= last_stamp or
                type(received) not in (int, float) or not received > last_received):
            raise ValueError("缺少可信采样时间或收到重复帧")
        last_stamp, last_received = stamp, received
        age = _age_ms(stamp, received)
        result = None
        if age <= cfg.zone_age_ms:
            result = zone.read(frame)
            # 开流或推理期间换了标定也必须重新核验。检查耗时计入原帧年龄。
            if calibration_file is not None and (
                    not stat.S_ISREG(calibration_file.lstat().st_mode) or
                    hashlib.sha256(calibration_file.read_bytes()).hexdigest() != profile["calibration_sha256"]):
                raise ValueError("区域标定已变化，停止发布并重新核验")
            age = _age_ms(stamp, received)
        if age > cfg.zone_age_ms:
            events.condition("stale", True,
                             f"区域帧龄 {age:.1f} ms > {cfg.zone_age_ms} ms，暂停发布，等待新鲜帧",
                             value=age, unit="ms")
            continue
        if (type(result) is not dict or type(result.get("sample_ms")) is not int
                or result["sample_ms"] != stamp):
            raise ValueError("区域结果与源帧时间不一致")
        state, near = result.get("state"), result.get("near")
        invalid = type(state) is not int or state not in (0, 1, 2) or type(near) is not bool
        seq += 1
        packet = dict(profile, seq=seq, sample_ms=stamp,
                      frame_no=list(frame.frame_no), device_us=list(frame.device_us),
                      received_ms=frame.received_ms, aligned=frame.aligned,
                      valid_fraction=frame.valid_fraction, quality_ok=result.get("quality_ok") is True)
        if (frame.backend != profile["backend"] or frame.serial != profile["serial"]
                or zone.thresholds != thresholds(profile)
                or not evidence.valid(packet, time.monotonic_ns() // 1_000_000)):
            if state != 2:
                invalid = True
        if invalid:
            state, near = 2, False
        packet.update(state=state, near=near, quality_ok=state != 2)
        # One small, atomic JSON line. Never queue, retry or send the previous result.
        line = (json.dumps(packet, allow_nan=False, separators=(",", ":")) + "\n").encode()
        if os.write(fd, line) != len(line):
            raise RuntimeError("区域管道写入不完整")
        # 只报告数据质量，动作判定留给接收端。写成功后才能报告恢复。
        events.condition("stale", False, "", recovery="已恢复发布新鲜区域帧")
        if state == 2:
            reason = "区域字段无效" if invalid else result.get("reason", "未提供原因")
            events.condition("unknown", True, f"区域无法判定，{reason}")
        else:
            events.condition("unknown", False, "", recovery="区域判定恢复")


def main(argv=None):
    parser = argparse.ArgumentParser(description="独立区域监控。默认只检查标定，不开相机。",
                                     allow_abbrev=False)
    parser.add_argument("--backend", choices=("orbbec", "realsense"), default="orbbec")
    parser.add_argument("--serial", required=True, help="固定相机的序列号")
    parser.add_argument("--zone-file", type=Path, required=True,
                        help="已核验的区域 JSON，包含 ok、serial、backend、corners3d")
    parser.add_argument("--fifo", type=Path, help="已由接收进程打开的本地命名管道")
    parser.add_argument("--publish", action="store_true", help="人工确认后开相机并持续发布")
    args = parser.parse_args(argv)
    verified = _calibration(args.zone_file, args.backend, args.serial)
    points, profile = verified
    if not args.publish:
        print("区域文件与相机标识检查通过。未验证实际安装，未开相机。")
        return
    if args.fifo is None:
        parser.error("--publish 必须指定 --fifo")
    if args.backend == "realsense":
        raise ValueError(f"当前 RealSense 后端未提供 SDK 接收时间，无法核验 {cfg.zone_age_ms} ms 帧龄")
    unverified = {"MIN_GOOD_LMS_UPPER", "HIP_NEAR_M", "MIN_PRESENCE", "EDGE_MARGIN",
                  "MAX_BODY_R", "POSE_CONF", "Q_DEPTH_VALID", "Q_NEAR_COVER", "Q_TEXTURE",
                  "MAX_PERSONS", "JT_MAX_SPEED", "JT_TOL_M"} & os.environ.keys()
    if unverified:
        raise ValueError(f"区域检测参数有未核验的环境覆盖 {sorted(unverified)}")
    print(f"固定相机 {args.backend} {args.serial}，区域 {args.zone_file}，输出 {args.fifo}")
    print(f"核定靠近距离 {profile['near_m']:g} m，柱高 {profile['height_m']:g} m，"
          f"范围 {profile['body_parts']}，彩深同步偏差 ≤ {profile['max_pair_skew_us']} μs")
    print(f"仅发布监控结果，不保存图像。中断或超过 {cfg.zone_age_ms} ms 将失去新鲜区域数据。")
    confirm_y("已复核相机位置、区域标定和独立防护，开始采集")
    with _writer(args.fifo) as fd:
        from cameras import Camera, CameraZone
        with CameraZone(args.zone_file, max_age_ms=cfg.zone_age_ms,
                        max_pair_skew_us=profile["max_pair_skew_us"]) as zone:
            if (zone.ground.corners3d.tolist() != points or zone.thresholds != thresholds(profile)
                    or _calibration(args.zone_file, args.backend, args.serial) != verified):
                raise ValueError("标定内容或生效阈值与核对结果不符")
            with Camera(args.backend, serial=args.serial) as camera:
                if camera.serial != args.serial or camera.backend != args.backend:
                    raise ValueError("实际相机与标定不匹配")
                log.info(f"区域发布已启动，{args.backend} {args.serial}")
                _publish(camera, zone, fd, profile, calibration_file=args.zone_file)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        log.info("区域发布已停止")
        sys.exit(1)
    except (ValueError, RuntimeError, OSError, ImportError) as exc:
        log.error(f"区域发布未完成，{exc}")
        sys.exit(1)
