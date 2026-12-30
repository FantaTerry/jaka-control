"""离线命令入口。测试只使用内存设备和临时目录内的伪造会话。"""
from contextlib import redirect_stdout
from io import StringIO
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from unittest import TestCase, main
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import cameras
from python import jaka_edg as edg, runlog, runtime, station


class WorkshopLogging(TestCase):
    def test_one_failed_sensor_does_not_cancel_other_reads_or_print_twice(self):
        def read(side, *_):
            return {side:station.Finding("UNKNOWN", "sensor unavailable" if side=="left" else "other"),
                    side+"_grip":station._grip_finding({"feedback_state":"cache_only"})}
        with patch.object(runtime.Robot, "check", side_effect=station.check), \
             patch.object(station, "_system", return_value=station.Finding("PASS", "fixture")), \
             patch.object(station, "_bounded_side", side_effect=read) as reader, \
             patch.object(station, "_base_finding", return_value=station.Finding("UNKNOWN", "base")) as base, \
             patch.object(cameras, "check_observation", return_value=("UNKNOWN","camera","")) as camera, \
             redirect_stdout(StringIO()) as output:
            self.assertEqual(runtime.cli(["check", "all"]), 2)
        self.assertEqual([call.args[0] for call in reader.call_args_list], ["left", "right"])
        base.assert_called_once()
        self.assertEqual([call.args[0] for call in camera.call_args_list], ["camera", "zone"])
        self.assertEqual(output.getvalue().count("sensor unavailable"), 1)

    def test_camera_failure_1000_times_does_not_block_other_backend_or_recovery(self):
        # 发布器的 1000 个未知帧和恢复由 test_zone_logging 覆盖。这里检查设备枚举。
        lines = []
        log = runlog.get_logger("camera", terminal=lines.append)
        orbbec = Mock()
        orbbec.return_value.query_devices.return_value.get_count.return_value = 0
        realsense = Mock()
        realsense.return_value.query_devices.return_value = []
        modules = {"camera_zone.camera_backend": SimpleNamespace(_ob_context=orbbec),
                   "pyrealsense2": SimpleNamespace(context=realsense)}
        with patch.dict(sys.modules, modules), patch.object(cameras, "log", log), patch.object(runlog, "_file"):
            orbbec.side_effect = RuntimeError("sensor unavailable")
            for _ in range(1000):
                self.assertEqual(cameras.list_cameras(), [])
            orbbec.side_effect = None
            cameras.list_cameras()
            cameras.list_cameras()
        self.assertEqual(realsense.call_count, 1002)
        self.assertEqual(len(lines), 2)
        self.assertIn("[WARNING]", lines[0])
        self.assertIn("sensor unavailable", lines[0])
        self.assertIn("枚举恢复", lines[1])
        self.assertIn("1000 次", lines[1])

    def test_only_fresh_matched_summary_can_report_protection(self):
        with TemporaryDirectory() as tmp, patch.object(edg, "_ROOT", Path(tmp).resolve()), \
             patch.object(edg, "_pump"), \
             patch.object(edg.subprocess, "Popen") as popen:
            folder = edg._ROOT / "data" / "123456" / "left"
            def finish(timeout):
                folder.mkdir(parents=True)
                fields = dict(program="feedback", side="left", selection="both", axes="hold",
                              profile="0=41,1640,2,3|1=41,1640,2,3|", reason="force_limit", result="aborted",
                              servo_off_rc=-99999, edg_off_rc=0, logout_rc=0, postcheck=0, uncertain=0,
                              fault_metric="force_N", fault_actual=16, fault_op="gt", fault_limit=15)
                (folder / "summary.txt").write_text("".join(f"{k}={v}\n" for k, v in fields.items()))
                return 2

            child = popen.return_value
            child.returncode = child.poll.return_value = 2
            child.wait.side_effect = finish
            with self.assertRaisesRegex(edg.SafetyStop, "force_N 16 > 15"):
                edg._capture("feedback", "123456", 375)
            child.wait.side_effect = None
            child.wait.return_value = 2
            with self.assertRaises(edg.ProtocolError) as stale:
                edg._capture("feedback", "123456", 375)
            self.assertNotIsInstance(stale.exception, edg.SafetyStop)
            self.assertNotIn("force_N", str(stale.exception))
            popen.assert_called_once()
            mismatch = edg._exit_error(folder.parent, "edg_probe")
            self.assertNotIsInstance(mismatch, edg.SafetyStop)


if __name__ == "__main__":
    main()
