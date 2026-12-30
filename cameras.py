"""显式读相机和工位区域。只观察，不连接机械臂，不产生运动许可。"""

import argparse
from contextlib import ExitStack
from copy import copy
from importlib.util import find_spec
import json
import math
import time
import zlib

from python.runlog import get_logger

log = get_logger("camera")


def _ms():
    return time.monotonic_ns() // 1_000_000


def check_observation(name, *, frame=None, profile=None, now_ms=None):
    """检查已有受信发布器的原始 JSON 帧。由唯一读者检查序列和批内最严限制。"""
    from python.zone_input import ZoneEvidence, cfg, thresholds, zone_request
    if name not in ("camera", "zone"):
        raise ValueError("请选择 camera 或 zone")
    if frame is None:
        # 只检查模块路径，不加载 SDK、不枚举 USB、不抢占现有流。
        modules = ("numpy", "cv2", "pyorbbecsdk") if name == "camera" else ("numpy", "cv2", "mediapipe")
        try:
            missing = [key for key in modules if find_spec(key) is None]
        except (ImportError, ValueError, OSError) as exc:
            return "UNKNOWN", "无法检查相机依赖", str(exc)
        if missing:
            return "UNKNOWN", "缺少本机依赖", ", ".join(missing)
        return "SKIPPED", "无在用的可信采集证据", "未开流，需由已有发布器提供新帧"
    now = _ms() if now_ms is None else now_ms
    try:
        request = zone_request(frame)
        age = now - request["sample_ms"]
        detail = f"帧龄 {age} ms，上限 {cfg.zone_age_ms} ms"
        if not 0 <= age <= cfg.zone_age_ms:
            return "UNKNOWN", "源帧过期或时间异常", detail
        if profile is not None and (any(frame.get(key) != profile[key]
                                        for key in ("backend", "serial", "calibration_sha256"))
                                    or thresholds(frame) != thresholds(profile)):
            return "FAIL", "相机、标定或阈值与工位声明不符", detail
        if not ZoneEvidence().valid(frame, now):
            return "UNKNOWN", "来源、彩深同步或画面质量未获确认", detail
        detail += (f"，{frame['backend']} {frame['serial']}，帧号 {frame['frame_no']}，"
                   f"有效深度 {frame['valid_fraction']:.1%}，标定 {frame['calibration_sha256'][:12]}")
        if name == "camera":
            return "PASS", "彩深配对有效", detail
        if request["reason"] == "zone_intrusion":
            return "FAIL", "区域有侵入，须退出并重新确认", detail
        if request["action"] == "PAUSE":
            return "UNKNOWN", "区域观测无效", detail
        return "PASS", "检测到靠近，需限速" if frame["near"] else "当前帧未检出侵入", detail
    except (TypeError, ValueError, KeyError, OverflowError) as exc:
        return "UNKNOWN", "区域帧格式不完整", str(exc)


def list_cameras(backend=None):
    """枚举设备及序列号，不开流。未指定品牌时允许只装一个 SDK。"""
    if backend not in (None, "orbbec", "realsense"):
        raise ValueError("backend 只支持 orbbec 或 realsense")
    devices = []
    for kind in ([backend] if backend else ["orbbec", "realsense"]):
        try:
            if kind == "orbbec":
                from camera_zone.camera_backend import _ob_context
                devs = _ob_context().query_devices()
                for i in range(devs.get_count()):
                    dev = devs.get_device_by_index(i)
                    info = dev.get_device_info()
                    devices.append(dict(backend=kind, serial=str(info.get_serial_number()),
                                        name=str(info.get_name())))
            else:
                import pyrealsense2 as rs
                ctx = rs.context()
                for dev in ctx.query_devices():
                    devices.append(dict(backend=kind,
                                        serial=dev.get_info(rs.camera_info.serial_number),
                                        name=dev.get_info(rs.camera_info.name)))
        except Exception as exc:
            if backend:
                raise
            log.condition(kind, True, f"{kind} 枚举失败，{exc}")
        else:
            log.condition(kind, False, "", recovery=f"{kind} 枚举恢复")
    return devices


class Camera:
    """connect() 才开流。单次 read() 同时取 BGR、对齐后的米制深度和内参。"""

    def __init__(self, backend, serial=None, width=848, height=480, fps=30):
        self.backend = backend
        self.serial = str(serial) if serial else None
        self.mode = width, height, fps
        self._cam = None
        self._startup_deadline = 0

    def connect(self):
        if self._cam is not None:
            return self
        from camera_zone.camera_backend import Orbbec, RealSense
        devices = list_cameras(self.backend)
        if self.serial:
            devices = [d for d in devices if d["serial"] == self.serial]
        if len(devices) != 1 or not devices[0]["serial"]:
            raise RuntimeError(f"{self.backend} 匹配到 {len(devices)} 台，请核对设备和序列号")
        self.serial = devices[0]["serial"]
        driver = {"orbbec": Orbbec, "realsense": RealSense}[self.backend]
        self._cam = driver(*self.mode, serial=self.serial)
        self._startup_deadline = _ms() + 3000
        return self

    def read(self):
        if self._cam is None:
            raise RuntimeError("请先调用 connect()")
        frame = self._cam.read()
        # Orbbec 一次只等 200 ms，开流后首对 RGB-D 往往更慢。仅等首帧。
        while frame is None and _ms() < self._startup_deadline:
            frame = self._cam.read()
        self._startup_deadline = 0
        if frame is None:
            raise TimeoutError("没有读到配对的彩色和深度帧")
        size = (frame.intr.height, frame.intr.width)
        if (frame.color is None or frame.depth is None or frame.color.shape != size + (3,)
                or frame.depth.shape != size):
            raise ValueError("彩色、深度或相机内参的尺寸不一致")
        # 设备时钟只用于核对彩深同步。以 SDK 两帧较早的主机接收时刻
        # 估算单调时间，向较早方向取整，不能通过读取排队旧帧来续期。
        read_ms = _ms()
        if type(frame.received_ms) is not int or not 0 < frame.received_ms <= read_ms:
            raise ValueError("相机时间与主机时间不一致")
        if not frame.serial or frame.serial != self.serial or frame.backend != self.backend:
            raise ValueError("采集帧与打开的相机身份不符")
        frame.sample_ms = 0  # 无 SDK 接收时间只供显示，不用出队时刻刷新帧龄
        if frame.t_sys is not None:
            age = time.time() - frame.t_sys
            if not math.isfinite(age) or age < 0 or frame.t_sys <= 0:
                raise ValueError("相机时间与主机时间不一致")
            frame.sample_ms = min(frame.received_ms, read_ms - math.ceil(1000 * age))
        return frame

    def close(self):
        if self._cam is not None:
            self._cam.close()
            self._cam = None

    __enter__ = connect

    def __exit__(self, *args):
        self.close()


class CameraZone:
    """复用 CameraZone 的人体、手部和区域判定。一台相机对应一个实例。

    state 0 表示没检出侵入（near 另报靠近），1 表示侵入，2 表示不确定。
    旧标定只供比对。无论 state 为何，均不代表允许移动。
    """

    def __init__(self, zone_file=None, max_age_ms=500, *, max_pair_skew_us=0):
        from camera_zone import zone_monitor as z
        if z.POSE_BACKEND != "mp":
            raise ValueError("本包请使用 POSE_BACKEND=mp")
        if not math.isfinite(max_age_ms) or max_age_ms <= 0:
            raise ValueError("max_age_ms 必须为正数")
        if type(max_pair_skew_us) is not int or not 0 <= max_pair_skew_us <= max_age_ms*1000:
            raise ValueError("彩深同步偏差上限无效")
        self._z = z
        self.max_pair_skew_us = max_pair_skew_us
        self.ground = z.Ground.load(zone_file or z.ZONE_FILE)
        pts = self.ground.corners3d
        if (pts.shape != (4, 3) or not z.np.isfinite(pts).all() or (pts[:, 2] <= 0).any()
                or z.cv2.contourArea(self.ground.poly2d.astype("float32")) <= 0):
            raise ValueError("区域四个角点无效，请重新标定")
        self.max_age_ms = max_age_ms
        self._last_ms = -1
        self._source = self._clock = self._image = None
        self._observation = z.Observation(max_age_ms)
        self._resources = ExitStack()
        try:
            self._pose = z.make_pose()
            self._resources.callback(self._pose.close)
            self._hands = z.make_hands()
            self._resources.callback(self._hands.close)
        except BaseException:
            self.close()
            raise

    @property
    def thresholds(self):
        z = self._z
        return z.NEAR_M, z.ZONE_H, z.BODY_PARTS, self.max_pair_skew_us

    def read(self, frame):
        z = self._z
        stamp = getattr(frame, "sample_ms", 0)

        def unknown(why):
            return dict(state=2, label="看不清", near=False, edge_m=None,
                        sample_ms=stamp, reason=why)

        if self._pose is None:
            return unknown("区域监测已关闭")
        if type(stamp) is not int or stamp <= 0 or stamp <= self._last_ms or not 0 <= _ms() - stamp <= self.max_age_ms:
            return unknown("缺帧、重复帧或帧时间无效")
        self._last_ms = stamp
        try:
            intr = frame.intr
            source = (frame.backend, frame.serial, intr.width, intr.height,
                      intr.fx, intr.fy, intr.ppx, intr.ppy, *intr.coeffs)
            if (not frame.backend or not frame.serial or self._source is not None and source != self._source
                    or not all(math.isfinite(x) for x in source[2:]) or intr.fx <= 0 or intr.fy <= 0
                    or frame.depth.shape != (intr.height, intr.width)
                    or frame.color.shape != frame.depth.shape + (3,)
                    or type(frame.t_sys) not in (int, float) or not math.isfinite(frame.t_sys) or frame.t_sys <= 0
                    or type(frame.received_ms) is not int
                    or not stamp <= frame.received_ms <= _ms()):
                return unknown("相机来源改变或缺少可信接收时间")
            ids, times = frame.frame_no, frame.device_us
            if (frame.aligned is not True or len(ids) != 2 or len(times) != 2
                    or not all(type(i) is int and i >= 0 for i in (*ids, *times))
                    or abs(times[0] - times[1]) > self.max_pair_skew_us):
                return unknown("彩深帧未对齐或不同步")
            clock = (*ids, *times, frame.t_sys)
            if self._clock and any(a <= b for a, b in zip(clock, self._clock)):
                return unknown("彩深帧号或采集时钟未前进")
            self._source, self._clock = source, clock
            # 帧号变化并不能排除驱动反复返回相同图像。
            signature = tuple(zlib.crc32(z.np.ascontiguousarray(x)) for x in (frame.color, frame.depth))
            frozen = self._image and any(a == b for a, b in zip(signature, self._image))
            self._image = signature
            if frozen:
                return unknown("彩色或深度图像冻结")
            ok, why = z.frame_quality(frame.depth, frame.color)
            if not ok:
                return unknown(why)
            image = z.mp.Image(image_format=z.mp.ImageFormat.SRGB,
                               data=z.cv2.cvtColor(frame.color, z.cv2.COLOR_BGR2RGB))
            poses = self._pose.detect_for_video(image, stamp).pose_landmarks
            hands = self._hands.detect_for_video(image, stamp).hand_landmarks
            # 不启用过滤静止目标的 MotionGate。站着不动的人仍参与判断。
            # Observation replaces its association list on commit. Never let
            # a late result discard an earlier unresolved near-zone occupant.
            candidate = copy(self._observation)
            label, why, info = candidate.read(poses, hands, frame.depth, frame.intr,
                                              self.ground, stamp)
            if _ms() - stamp > self.max_age_ms:
                return unknown("推理结束时该帧已过期")
            self._observation = candidate
            if label in ("手伸入", "占用"):
                state = 1
            elif label == "看不清":
                return unknown(why)
            elif label in ("空闲", "旁边有人"):
                state = 0
            else:
                return unknown(f"未知判定 {label}")
            edge = info.get("edge_m")
            if edge is not None and not math.isfinite(edge):
                return unknown("边界距离无效")
            return dict(state=state, label=label, near=label == "旁边有人",
                        edge_m=float(edge) if edge is not None else None,
                        sample_ms=stamp, reason=why, quality_ok=True)
        except Exception as exc:
            return unknown(f"无法判断区域：{exc}")

    def close(self):
        self._pose = self._hands = None
        self._resources.close()

    def __enter__(self):
        return self

    def __exit__(self, *args):
        self.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", choices=["list", "read", "zone"])
    parser.add_argument("--backend", choices=["orbbec", "realsense"])
    parser.add_argument("--serial")
    parser.add_argument("--frames", type=int, default=1)
    parser.add_argument("--zone-file")
    args = parser.parse_args()
    if args.action == "list":
        print(json.dumps(list_cameras(args.backend), ensure_ascii=False))
        return
    if not args.backend or args.frames < 1:
        parser.error("读帧需要 --backend，且 --frames 至少为 1")
    with ExitStack() as stack:
        zone = stack.enter_context(CameraZone(args.zone_file)) if args.action == "zone" else None
        cam = stack.enter_context(Camera(args.backend, args.serial))
        for _ in range(args.frames):
            f = cam.read()
            result = zone.read(f) if zone else dict(bgr=f.color.shape, depth_m=f.depth.shape)
            result.update(backend=f.backend, serial=f.serial, sample_ms=f.sample_ms,
                          received_ms=f.received_ms, frame_no=f.frame_no, device_us=f.device_us,
                          aligned=f.aligned, valid_fraction=round(f.valid_fraction, 3))
            print(json.dumps(result, ensure_ascii=False), flush=True)


if __name__ == "__main__":
    main()
