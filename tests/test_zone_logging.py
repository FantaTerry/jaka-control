"""区域帧质量事件与控制输入分开验证，不加载相机 SDK。"""
from contextlib import ExitStack
import json
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from python import runlog, zone_publisher as publisher
from zone_fixture import verified


class ZoneLogging(unittest.TestCase):
    def setUp(self):
        stack = ExitStack()
        self.addCleanup(stack.close)
        directory = Path(stack.enter_context(tempfile.TemporaryDirectory()))
        stack.enter_context(patch.object(runlog, "_DIRECTORY", directory))
        stack.callback(runlog.flush)
        self.lines, self.packets = [], []
        logger = runlog.get_logger("zone", terminal=self.lines.append)
        stack.enter_context(patch.object(publisher, "get_logger", return_value=logger))
        stack.enter_context(patch.object(publisher, "os", SimpleNamespace(write=self.write)))
        self.time = stack.enter_context(patch.object(publisher, "time"))
        self.time.time.return_value = 100.

    def write(self, fd, line):
        self.packets.append(json.loads(line))
        return len(line)

    def publish(self, age, state):
        def frames():
            for i in range(1, 1003):
                delay = age if i <= 1000 else 0
                self.time.monotonic_ns.return_value = (i + delay) * 1_000_000
                yield SimpleNamespace(**verified(dict(sample_ms=i, t_sys=99.98 + i / 100_000, state=0)))

        def observe(frame):
            value = state if frame.sample_ms <= 1000 else 0
            return dict(sample_ms=frame.sample_ms, near=False, reason="镜头遮挡",
                        state=value, quality_ok=value != 2)

        with self.assertRaises(StopIteration):
            publisher._publish(SimpleNamespace(read=frames().__next__),
                               SimpleNamespace(read=observe, thresholds=(.5, 2.2, "upper", 0)),
                               -1, verified(dict(state=0, sample_ms=1)))
        self.assertEqual(len(self.lines), 2, self.lines[:5])
        self.assertIn("[WARNING]", self.lines[0])
        self.assertIn("[INFO]", self.lines[1])
        self.assertIn("恢复", self.lines[1])
        self.assertIn("1000", self.lines[1])
        self.assertEqual([p["state"] for p in self.packets[-2:]], [0, 0])

    def test_expired_frames_do_not_refresh_lease(self):
        self.publish(publisher.cfg.zone_age_ms + 1, 0)
        self.assertEqual([p["sample_ms"] for p in self.packets], [1001, 1002])
        self.assertEqual([p["seq"] for p in self.packets], [1, 2])

    def test_unknown_frames_are_never_suppressed_with_the_warning(self):
        self.publish(0, 2)
        self.assertIn("镜头遮挡", self.lines[0])
        self.assertEqual([p["state"] for p in self.packets[:-2]], [2] * 1000)


if __name__ == "__main__":
    unittest.main()
