"""离线检查。两家相机和识别器均替换为本地假对象，不访问 USB 或控制柜。"""
from pathlib import Path
from contextlib import redirect_stdout
import io
import json
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import cameras
from zone_fixture import verified

try:
    import numpy as np
    from camera_zone import camera_backend as cb
except ImportError:
    cb = None


def frame(stamp=1000):
    rng = np.random.default_rng(stamp)
    color = rng.integers(0, 255, (240, 424, 3), dtype=np.uint8)
    depth = np.full((240, 424), 2.35, dtype=np.float32)
    depth[0, 0] = 1 + stamp / 10000
    return cb.Frame(color, depth, cb.Intrinsics(250, 250, 212, 120, 424, 240),
                    t=0.1, sample_ms=stamp, serial="b", backend="orbbec",
                    t_sys=100 + stamp / 1000, frame_no=(stamp, stamp),
                    device_us=(stamp*1000, stamp*1000), received_ms=stamp, aligned=True)


@unittest.skipIf(cb is None, "需要 NumPy、OpenCV")
class CameraTests(unittest.TestCase):
    def test_view_uses_only_fresh_selected_service_snapshot(self):
        from camera_zone import jaka_live as viewer
        with patch("socket.create_connection", side_effect=AssertionError("direct TCP")) as tcp, \
                patch("arm.load_library", side_effect=AssertionError("SDK")) as sdk, \
                patch.object(viewer.time, "monotonic_ns", return_value=1_000_000_000) as clock:
            left = dict(first_seen_ns=clock.return_value, q_rad=[.25] * 6)
            snap = dict(stamp_ms=1000, side="left", left=left, right=left)
            live = viewer.JakaLive({s: c[0] for s, c in viewer.CABINETS.items()})
            live._update(snap)
            self.assertEqual(live.q(), {f"left_joint_{i}": .25 for i in range(1, 7)})
            self.assertIsNone(live.readers["right"].deg)
            self.assertAlmostEqual(live.readers["left"].deg[0], np.degrees(.25))
            live._update(snap)
            self.assertEqual(live.readers["left"].n, 1)
            clock.return_value += viewer.cfg.telemetry_age_ms * 1_000_000
            self.assertFalse(live.q())
            live._update(snap | {"stamp_ms":clock.return_value//1_000_000})
            self.assertFalse(live.q())
            self.assertEqual(live.readers["left"].n, 1)
            self.assertIn("无新鲜", live.status())
            for invalid in (None, snap | {"left":dict(first_seen_ns=clock.return_value, q_rad=[float("nan")]*6)},
                            snap | {"left":dict(first_seen_ns=clock.return_value+1, q_rad=[.25]*6)}):
                live._update(invalid)
                self.assertFalse(live.q())
            with self.assertRaisesRegex(ValueError, "已登记"):
                viewer.JakaLive({"left": "other"})
            tcp.assert_not_called()
            sdk.assert_not_called()

    def test_pick_device_connect_once_and_close(self):
        devices = [dict(serial="a"), dict(serial="b")]
        with patch.object(cameras, "list_cameras", return_value=devices), \
                patch.object(cb, "Orbbec") as driver:
            for serial in [None, "missing"]:
                with self.assertRaises(RuntimeError):
                    cameras.Camera("orbbec", serial).connect()
            driver.assert_not_called()
            cam = cameras.Camera("orbbec", "b")
            with self.assertRaises(RuntimeError):
                cam.read()
            driver.return_value.read.side_effect = [frame(), None]
            with cam as c:
                self.assertIs(c.connect(), cam)
                driver.assert_called_once_with(848, 480, 30, serial="b")
                self.assertEqual(c.read().depth.shape, (240, 424))
                with self.assertRaises(TimeoutError):
                    c.read()
            cam.close()
            driver.return_value.close.assert_called_once()

    def test_unaligned(self):
        with patch.object(cameras, "list_cameras", return_value=[dict(serial="rs")]), \
                patch.object(cb, "RealSense") as driver:
            f = frame()
            f.depth = f.depth[1:]
            driver.return_value.read.return_value = f
            with cameras.Camera("realsense") as cam, self.assertRaises(ValueError):
                cam.read()

    def test_pair_uses_older_host_receipt_and_rejects_missing_or_future(self):
        camera = cb.Orbbec.__new__(cb.Orbbec)
        camera.pipe, camera.serial, camera.t0, camera.scale = Mock(), "b", 0, .001
        camera.ob = SimpleNamespace(OBFormat=SimpleNamespace())
        camera.intr = cb.Intrinsics(250, 250, 1, 1, 2, 2)
        pair = camera.pipe.wait_for_frames.return_value
        rgb, depth = pair.get_color_frame.return_value, pair.get_depth_frame.return_value
        for f in (rgb, depth):
            f.get_height.return_value = f.get_width.return_value = 2
            f.get_index.return_value, f.get_timestamp_us.return_value = 7, 7000
        rgb.get_data.return_value = bytes(12)
        depth.get_data.return_value = np.full((2,2), 1200, dtype=np.uint16).tobytes()
        rgb.get_system_timestamp_us.return_value = 99_990_000
        with patch.object(cb, "LATEST_ONLY", False), patch.object(cb.time, "time", return_value=100):
            for stamp, expected in [(99_980_000, 99.98), (100_100_000, None), (None, None)]:
                depth.get_system_timestamp_us.return_value = stamp
                self.assertEqual(camera.read().t_sys, expected)

    def test_host_time_and_identity(self):
        cam = cameras.Camera("orbbec", serial="b")
        cam._cam = Mock()
        sample = frame(1000)
        cam._cam.read.return_value = sample
        with patch.object(cameras, "_ms", return_value=1100), patch.object(cameras.time, "time", return_value=101.125):
            self.assertEqual(cam.read().sample_ms, 975)
            sample.t_sys = 101.126
            with self.assertRaises(ValueError):
                cam.read()
            sample.t_sys, sample.serial = 101.120, "other"
            with self.assertRaises(ValueError):
                cam.read()
            sample.t_sys, sample.serial = None, "b"
            self.assertEqual(cam.read().sample_ms, 0)
            sample.serial = ""
            with self.assertRaises(ValueError):
                cam.read()


class ObservationCheck(unittest.TestCase):
    def test_no_source_never_enumerates_or_opens_a_camera(self):
        with patch.object(cameras, "list_cameras") as devices, patch.object(cameras, "Camera") as camera:
            for name in ("camera", "zone"):
                with patch.object(cameras, "find_spec", return_value=None):
                    self.assertEqual(cameras.check_observation(name)[0], "UNKNOWN")
                with patch.object(cameras, "find_spec", return_value=object()):
                    self.assertEqual(cameras.check_observation(name)[0], "SKIPPED")
            devices.assert_not_called()
            camera.assert_not_called()

    def test_source_age_policy_and_region_are_distinct(self):
        packet = verified(dict(sample_ms=100, state=0, near=False))
        def check(name="zone", now=180, **changes):
            return cameras.check_observation(name, frame=dict(packet, **changes),
                                             profile=packet, now_ms=now)[0]
        self.assertEqual(check(), "PASS")
        self.assertEqual(check("camera", state=1), "PASS")
        self.assertEqual(check(state=1), "FAIL")
        self.assertEqual(check(state=2), "UNKNOWN")
        self.assertEqual(check(serial="other"), "FAIL")
        self.assertEqual(check(near_m=1), "FAIL")
        for options in (dict(now=181), dict(now=99), dict(aligned=False), dict(quality_ok=False),
                        dict(device_us=[100,101]), dict(received_ms=181), dict(valid_fraction=0)):
            self.assertEqual(check(**options), "UNKNOWN")


@unittest.skipIf(cb is None, "需要 NumPy、OpenCV")
class ZoneTests(unittest.TestCase):
    def setUp(self):
        try:
            from camera_zone import zone_monitor as z
        except ImportError as exc:
            self.skipTest(str(exc))
        self.pose, self.hands = Mock(), Mock()
        self.pose.detect_for_video.return_value.pose_landmarks = []
        self.hands.detect_for_video.return_value.hand_landmarks = []
        clock = patch.object(cameras, "_ms", return_value=1100)
        clock.start()
        self.addCleanup(clock.stop)
        with patch.object(z, "make_pose", return_value=self.pose), \
                patch.object(z, "make_hands", return_value=self.hands):
            self.zone = cameras.CameraZone()
        self.addCleanup(self.zone.close)

    def test_missing_covered_repeated_expired(self):
        self.assertEqual(self.zone.read(None)["state"], 2)
        self.assertEqual(self.zone.read(frame(400))["state"], 2)
        f = frame()
        f.color.fill(0)
        self.assertEqual(self.zone.read(f)["state"], 2)
        f = frame(1001)
        f.depth.fill(0)
        self.assertEqual(self.zone.read(f)["state"], 2)
        self.pose.detect_for_video.assert_not_called()
        good = frame(1002)
        out = self.zone.read(good)
        self.assertEqual(out["state"], 0)
        self.assertNotIn("allow", out)
        self.assertEqual(self.zone.read(good)["state"], 2)

    def test_hand_only_and_uncertain_pose(self):
        self.hands.detect_for_video.return_value.hand_landmarks = [[object()]]
        self.assertEqual(self.zone.read(frame())["state"], 2)
        self.hands.detect_for_video.return_value.hand_landmarks = []
        self.pose.detect_for_video.return_value.pose_landmarks = [
            [SimpleNamespace(x=0.5, y=0.5, visibility=0.1)] * 33]
        out = self.zone.read(frame(1001))
        self.assertEqual(out["state"], 2)
        self.assertIn("关键点", out["reason"])

    def test_failed_tuning_cannot_replace_ground(self):
        from camera_zone import zone_tune as tune
        with tempfile.TemporaryDirectory() as tmp, patch.object(tune, "OUT", tmp), \
             patch.object(tune, "preview", side_effect=OSError("fixture")), \
             patch.object(tune, "open_camera") as opening, patch.object(sys, "argv", ["tune", "--save"]), \
             redirect_stdout(io.StringIO()):
            original = Path(tune.CFG_FILE).read_bytes()
            self.assertEqual(tune.main(), 1)
            self.assertEqual(list(Path(tmp).iterdir()), [])
            candidate = tune.save_cfg(dict(ok=True), self.zone.ground.corners3d)
            self.assertFalse(json.loads(Path(candidate).read_text())["ok"])
            self.assertEqual(Path(tune.CFG_FILE).read_bytes(), original)
            opening.assert_not_called()

    def test_tuning_never_overwrites_approved_or_linked_paths(self):
        from camera_zone import zone_tune as tune
        with tempfile.TemporaryDirectory() as tmp, patch.object(tune, "OUT", tmp):
            approved = Path(tmp)/"approved.json"
            raw = '{"ok":true}'
            approved.write_text(raw)
            candidate = Path(tmp)/"zone_config.candidate.json"
            candidate.symlink_to(approved)
            with self.assertRaises(ValueError):
                tune.save_cfg({}, self.zone.ground.corners3d)
            self.assertEqual(approved.read_text(), raw)
            candidate.unlink()
            candidate.write_text(raw)
            with self.assertRaises(ValueError):
                tune.save_cfg({}, self.zone.ground.corners3d)
            self.assertEqual(candidate.read_text(), raw)
            with patch.object(self.zone._z, "HERE", tmp), patch.object(self.zone._z, "ZONE_FILE", approved):
                path = self.zone.ground.save_candidate()
            self.assertFalse(json.loads(Path(path).read_text())["ok"])
            self.assertEqual(approved.read_text(), raw)

    def test_body_outside_and_hand_inside_then_other_hand(self):
        self.pose.detect_for_video.return_value.pose_landmarks = [
            [SimpleNamespace(x=.75, y=.6, visibility=1)]*33]
        hands = self.hands.detect_for_video.return_value
        hands.hand_landmarks = [[SimpleNamespace(x=.52, y=.6)]*21]
        result = self.zone.read(frame())
        self.assertEqual(result["label"], "手伸入", result)
        hands.hand_landmarks = [[SimpleNamespace(x=.8, y=.6)]*21]
        result = self.zone.read(frame(1001))
        self.assertEqual(result["state"], 2, result)
        self.assertIn("手部", result["reason"])

    def test_intrinsic_change_and_live_thresholds(self):
        self.assertEqual(self.zone.read(frame())["state"], 0)
        sample = frame(1001)
        sample.intr.fx += 10
        self.assertEqual(self.zone.read(sample)["state"], 2)
        with patch.object(self.zone._z, "NEAR_M", 1.25):
            self.assertEqual(self.zone.thresholds[0], 1.25)

    def test_camera_replacement_pairing_and_stuck_images(self):
        reference = frame()
        self.assertEqual(self.zone.read(reference)["state"], 0)
        for n, (field, value) in enumerate((
                ("serial", "other"), ("aligned", False), ("frame_no", (1000, 1002)),
                ("device_us", (1_003_000, 1_003_001)), ("t_sys", None),
                ("device_us", (999_000, 999_000)), ("color", reference.color)), 1001):
            with self.subTest(field=field):
                sample = frame(n)
                setattr(sample, field, value)
                self.assertEqual(self.zone.read(sample)["state"], 2)
        self.assertEqual(self.pose.detect_for_video.call_count, 1)

    def test_capacity_and_replacement_at_constant_count(self):
        poses = self.pose.detect_for_video.return_value
        a = [SimpleNamespace(x=.45, y=.6, visibility=1)] * 33
        b = [SimpleNamespace(x=.9, y=.6, visibility=1)] * 33
        poses.pose_landmarks = [a] * (self.zone._z.MAX_PERSONS + 1)
        self.assertIn("容量", self.zone.read(frame())["reason"])
        poses.pose_landmarks = [a]
        self.assertEqual(self.zone.read(frame(1001))["state"], 1)
        poses.pose_landmarks = [b]
        reply = self.zone.read(frame(1002))
        self.assertEqual(reply["state"], 2)
        self.assertIn("替换", reply["reason"])

    def test_late_clear_does_not_commit_association(self):
        from camera_zone.zone_monitor import Observation
        marker = [np.array([0., 0., 1.])]
        self.zone._observation.tracked = marker
        def late(observation, *args):
            observation.tracked = []
            return "空闲", "", {}
        with patch.object(Observation, "read", late), \
             patch.object(cameras, "_ms", side_effect=[1000, 1000, 1501]):
            self.assertIn("过期", self.zone.read(frame())["reason"])
        self.assertIs(self.zone._observation.tracked, marker)

    def test_missing_hand_depth_cannot_clear_on_valid_body(self):
        self.pose.detect_for_video.return_value.pose_landmarks = [
            [SimpleNamespace(x=.8, y=.6, visibility=1)]*33]
        self.hands.detect_for_video.return_value.hand_landmarks = [[SimpleNamespace(x=.3, y=.5)]*21]
        sample = frame()
        # A single missing centre pixel can be concealed by its 7x7 median.
        sample.depth[120, int(.3 * sample.depth.shape[1])] = 0
        near = ("旁边有人", "", dict(each=[dict(limb_pts=10, hand_pts=21)]))
        with patch.object(self.zone._z, "judge_multi", return_value=near):
            result = self.zone.read(sample)
            self.assertEqual(result["state"], 2)
            self.assertIn("深度", result["reason"])
            self.hands.detect_for_video.return_value.hand_landmarks = []
            self.assertEqual(self.zone.read(frame(1001))["state"], 2)

    def test_intrusion_and_loss(self):
        # 真实的三维投影与区域判定，只替换计算关键点的模型。
        poses = self.pose.detect_for_video.return_value
        poses.pose_landmarks = [[SimpleNamespace(x=0.45, y=0.6, visibility=1)] * 33]
        out = self.zone.read(frame())
        self.assertEqual(out["state"], 1, out)
        self.assertGreater(out["edge_m"], 0)
        poses.pose_landmarks = []
        self.assertEqual(self.zone.read(frame(1001))["state"], 2)
        self.zone.close()
        self.assertEqual(self.zone.read(frame(1002))["state"], 2)
        self.pose.close.assert_called_once()
        self.hands.close.assert_called_once()


if __name__ == "__main__":
    unittest.main()
