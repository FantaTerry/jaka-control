"""Test the operator boundary and JSONL path without importing camera drivers."""
from contextlib import ExitStack, redirect_stdout, redirect_stderr
import io
import json
import os
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import MagicMock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from python import zone_publisher as publisher
from python.track_inputs import TrackInputs
from zone_fixture import verified


class PublisherTest(unittest.TestCase):
    def setUp(self):
        stack = ExitStack()
        self.addCleanup(stack.close)
        root = Path(stack.enter_context(tempfile.TemporaryDirectory()))
        self.pipe = root/"zone"
        os.mkfifo(self.pipe, 0o600)
        self.file = root/"calibration.json"
        corners = [[0, 1, 1], [1, 1, 1], [1, 1, 2], [0, 1, 2]]
        self.data = dict(ok=True, serial="fixture", backend="orbbec", corners3d=corners,
                         near_m=.5, height_m=2.2, body_parts="upper", max_pair_skew_us=0)
        self.file.write_text(json.dumps(self.data), encoding="utf8")
        self.args = ["--serial", "fixture", "--zone-file", str(self.file)]
        self.publish = self.args + ["--publish", "--fifo", str(self.pipe)]
        self.reader = stack.enter_context(TrackInputs(zone_path=self.pipe))
        self.cameras = MagicMock()
        self.camera = self.cameras.Camera.return_value.__enter__.return_value
        self.camera.serial, self.camera.backend = "fixture", "orbbec"
        self.zone = self.cameras.CameraZone.return_value.__enter__.return_value
        self.zone.ground.corners3d.tolist.return_value = corners
        self.zone.thresholds = .5, 2.2, "upper", 0
        stack.enter_context(patch.dict(sys.modules, {"cameras": self.cameras}))
        self.confirm = stack.enter_context(patch.object(publisher, "confirm_y"))
        self.clock = stack.enter_context(patch.object(publisher, "time"))
        self.clock.monotonic_ns.return_value = 1000_000_000
        self.clock.time.return_value = 100.
        stack.enter_context(redirect_stdout(io.StringIO()))
        stack.enter_context(redirect_stderr(io.StringIO()))

    def read(self):
        return self.reader.sample(1001, "S", None, "READY", stream=False)

    def test_default_and_cancel_do_not_open_devices(self):
        publisher.main(self.args)
        self.confirm.assert_not_called()
        self.confirm.side_effect = RuntimeError("cancelled")
        with self.assertRaisesRegex(RuntimeError, "cancelled"):
            publisher.main(self.publish)
        self.cameras.Camera.assert_not_called()
        self.cameras.CameraZone.assert_not_called()
        self.assertEqual(self.read()["key"], ".")

    def test_reject_unverified_wrong_or_degenerate_ground(self):
        for bad in [dict(ok=False), dict(serial="other"), dict(backend="other"),
                    dict(near_m=None), dict(height_m=-1), dict(max_pair_skew_us=80001),
                    dict(body_parts="maybe"), dict(corners3d=[[1, 1, 2]] * 4),
                    dict(corners3d=[[0, 1, 1], [1, 1, 2], [1, 1, 1], [0, 1, 2]])]:
            self.file.write_text(json.dumps(dict(self.data, **bad)), encoding="utf8")
            with self.assertRaises(ValueError):
                publisher.main(self.publish)
        self.confirm.assert_not_called()
        self.cameras.Camera.assert_not_called()

    def test_reject_regular_file_before_opening_camera(self):
        before = self.file.read_bytes()
        with self.assertRaises(ValueError):
            publisher.main(self.publish[:-1] + [str(self.file)])
        self.assertEqual(self.file.read_bytes(), before)
        self.cameras.Camera.assert_not_called()

    def emit(self, result, **changes):
        sample = verified(dict(sample_ms=975, state=0, t_sys=99.975))
        sample.update(changes)
        self.camera.read.side_effect = [SimpleNamespace(**sample),
                                        TimeoutError("end of fixture")]
        self.zone.read.return_value = dict(sample_ms=975, quality_ok=True, **result)
        with self.assertRaisesRegex(TimeoutError, "end of fixture"):
            publisher.main(self.publish)
        self.cameras.CameraZone.assert_called_once_with(self.file, max_age_ms=80, max_pair_skew_us=0)
        self.cameras.Camera.return_value.__exit__.assert_called_once()
        self.cameras.CameraZone.return_value.__exit__.assert_called_once()
        return self.read()

    def test_original_capture_time_reaches_consumer(self):
        result = self.emit(dict(state=0, near=True))
        self.assertEqual(result["monitor"], dict(seq=1, sample_ms=975, action="SLOW",
                                                 scale=.3, reason="zone_near"))

    def test_invalid_result_is_unknown(self):
        result = self.emit(dict(state=0, near=0))
        self.assertEqual(result["monitor"]["action"], "PAUSE")
        self.assertEqual(result["key"], ".")

    def test_wrong_serial_on_frame_blocks_clearance(self):
        result = self.emit(dict(state=0, near=False), serial="other")
        self.assertEqual(result["monitor"]["reason"], "zone_unknown")
        self.assertEqual(result["key"], ".")

    def test_mismatch_in_effective_thresholds_before_camera(self):
        self.zone.thresholds = .1, 2.2, "upper", 0
        with self.assertRaisesRegex(ValueError, "生效阈值"):
            publisher.main(self.publish)
        self.cameras.Camera.assert_not_called()

    def test_calibration_change_during_confirmation(self):
        self.confirm.side_effect = lambda *_: self.file.write_text(
            json.dumps(dict(self.data, body_parts="full")))
        with self.assertRaisesRegex(ValueError, "标定"):
            publisher.main(self.publish)
        self.cameras.Camera.assert_not_called()

    def test_change_during_inference_cannot_publish_clear(self):
        packet = verified(dict(sample_ms=975, state=0, t_sys=99.975))
        self.camera.read.return_value = SimpleNamespace(**packet)
        def observe(_):
            self.file.write_text(json.dumps(dict(self.data, serial="other")))
            return dict(sample_ms=975, state=0, near=False, quality_ok=True)
        self.zone.read.side_effect = observe
        with self.assertRaisesRegex(ValueError, "标定已变化"):
            publisher.main(self.publish)
        self.assertIsNone(self.read()["monitor"])

    def test_unverified_threshold_override(self):
        with patch.dict(os.environ, Q_DEPTH_VALID="0"), self.assertRaisesRegex(ValueError, "覆盖"):
            publisher.main(self.publish)
        self.confirm.assert_not_called()
        self.cameras.Camera.assert_not_called()

    def test_full_fifo_never_retries_old_clear(self):
        packet = verified(dict(sample_ms=975, state=0, t_sys=99.975))
        self.camera.read.return_value = SimpleNamespace(**packet)
        self.zone.read.return_value = dict(sample_ms=975, state=0, near=False, quality_ok=True)
        with patch.object(publisher.os, "write", side_effect=BlockingIOError()) as write, \
                self.assertRaises(BlockingIOError):
            publisher.main(self.publish)
        self.assertEqual(write.call_count, 1)
        self.assertIsNone(self.read()["monitor"])

    def test_late_inference_never_renews_clearance(self):
        self.clock.monotonic_ns.side_effect = [1_000_000_000, 1_065_000_000]
        result = self.emit(dict(state=0, near=False))
        self.assertIsNone(result["monitor"])
        self.assertEqual(result["key"], ".")

    def test_no_trustworthy_source_does_not_publish(self):
        self.camera.read.return_value = SimpleNamespace(sample_ms=999, t_sys=None)
        with self.assertRaises(ValueError):
            publisher.main(self.publish)
        self.zone.read.assert_not_called()
        self.assertIsNone(self.read()["monitor"])


if __name__ == "__main__":
    unittest.main()
