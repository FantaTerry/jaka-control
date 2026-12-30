"""No network or vendor library needed."""
import ctypes as ct
from pathlib import Path
import sys
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from gripper import Gripper
from python.track_config import cfg


class TestGripper(unittest.TestCase):
    def setUp(self):
        self.arm = Mock()
        self.h = self.arm.handle = ct.c_void_p(3)
        self.write = self.arm.lib.pgi_write_v2
        self.write.side_effect = self.write_command
        self.tio = [1, 0, 1, 0, 1, 1, 115200, 8, 1, 78, 1]
        self.rows = self.signals()
        self.arm.lib.pgi_read.side_effect = self.read_tio
        self.arm.lib.pgi_feedback.side_effect = self.feedback
        self.g = Gripper(self.arm)

    def write_command(self, handle, reg, value, unloaded, initialized, evidence):
        self.assertIs(handle, self.h)
        evidence[:] = 3, 1
        return 0

    @staticmethod
    def verified(initialized):
        return dict(tio_matches=True, feedback_verified=True, fresh=True, sample_age_ms=5,
                    initialized=initialized, fault=0, grip_state=1)

    @staticmethod
    def signals(init=0, grip=0, pos=0, hz=5):
        return [(1, 3, 512, init, hz), (1, 3, 513, grip, hz), (1, 3, 514, pos, hz)]

    def read_tio(self, handle, data, count):
        self.assertIs(handle, self.h)
        self.assertEqual(count, 11)
        data[:] = self.tio
        return 0

    def feedback(self, handle, data, size, count):
        self.assertIs(handle, self.h)
        self.assertEqual(size, 256 * 5)
        ct.cast(count, ct.POINTER(ct.c_int))[0] = len(self.rows)
        for i, row in enumerate(self.rows[:256]):
            data[i*5:i*5+5] = row
        return 0

    def test_read_and_close_never_write(self):
        status = self.g.read()
        self.arm.lib.pgi_feedback.assert_not_called()
        self.assertTrue(status["tio_matches"])
        for field in ("position", "fault", "initialized", "last_commanded_position"):
            self.assertIsNone(status[field])
        self.g.close()
        self.g.close()
        with self.assertRaises(RuntimeError):
            self.g.read()
        self.write.assert_not_called()
        self.arm.close.assert_not_called()

    def test_cache_only_never_reports_verified(self):
        self.rows = [(1, 4, 103, 900, 5), (2, 3, 514, 100, 1)] + self.signals(1, 1, 300)
        info = self.g.read_feedback()
        self.assertEqual(info["feedback_state"], "cache_only")
        self.assertEqual(info["status_cache"], dict(init_state=1, grip_state=1,
                                                  position=300, fault=None))
        self.assertFalse(info["feedback_verified"])
        self.assertIsNone(info["sample_age_ms"])
        self.assertIsNone(info["fresh"])
        self.assertEqual(info["source"], "cabinet_tio_cache")
        self.assertEqual(info["read_ns"], info["cache_read_ns"])
        for field in ("position", "fault", "initialized", "grip_state"):
            self.assertIsNone(info[field])
        self.write.assert_not_called()

    def test_tio_mismatch_unsupported_and_failed_reads(self):
        getter = self.arm.lib.pgi_feedback
        self.tio[-1] = 0
        self.assertEqual(self.g.read_feedback()["feedback_state"], "tio_mismatch")
        getter.assert_not_called()
        self.tio[-1] = 1
        self.rows = self.rows * 86
        self.assertEqual(self.g.read_feedback()["feedback_state"], "unavailable")
        getter.side_effect = None
        getter.return_value = -7
        self.assertEqual(self.g.read_feedback()["feedback_state"], "unavailable")
        self.arm.lib.pgi_feedback = None
        self.assertEqual(self.g.read_feedback()["feedback_state"], "unsupported")
        self.write.assert_not_called()

    def test_invalid_or_inactive_read_signals_block_init(self):
        rows = self.rows
        for self.rows in ([], rows + rows[:1], rows[:2] + [(1, 4, 103, 300, 5)],
                          rows[:2] + [(2, 3, 514, 100, 5)], self.signals(pos=1001),
                          self.signals(init=3), self.signals(grip=-1), self.signals(hz=0)):
            with self.subTest(rows=self.rows):
                self.assertEqual(self.g.read_feedback()["feedback_state"], "invalid_mapping")
                with self.assertRaises(RuntimeError):
                    self.g.initialize(unloaded=True)
        self.write.assert_not_called()

    def test_unsafe_cache_blocks_init(self):
        for self.rows in (self.signals(1), self.signals(2), self.signals(grip=2),
                          self.signals(grip=3)):
            with self.assertRaises(RuntimeError):
                self.g.initialize(unloaded=True)
        with patch("python.track_config.cfg", cfg._replace(grip_fault_register=600)), \
                patch("python.track_config.check"):
            self.rows = self.signals()
            self.assertEqual(self.g.read_feedback()["feedback_state"], "invalid_mapping")
            self.rows.append((1, 3, 600, 4, 5))
            self.assertEqual(self.g.read_feedback()["status_cache"]["fault"], 4)
            with self.assertRaises(RuntimeError):
                self.g.initialize(unloaded=True)
        self.write.assert_not_called()

    def test_cache_and_manual_declaration_do_not_authorize_writes(self):
        with self.assertRaises(RuntimeError):
            self.g.initialize(unloaded=True)
        self.rows = self.signals(1, 1, 300)
        with self.assertRaises(RuntimeError):
            self.g.set_position(500, initialized=True, unloaded=True)
        self.write.assert_not_called()

    def test_missing_fault_stale_or_unknown_state_denies_write(self):
        for field, value in (("fresh", False), ("sample_age_ms", None), ("fault", None),
                             ("initialized", None), ("grip_state", 2), ("sample_age_ms", float("nan"))):
            with self.subTest(field=field):
                self.g.read_feedback = Mock(return_value=dict(self.verified(False), **{field:value}))
                with self.assertRaises(RuntimeError):
                    self.g.initialize(unloaded=True)
        self.write.assert_not_called()

    @patch("gripper.time.sleep")
    def test_owner_lost_during_parameter_precheck(self, sleep):
        calls = 0
        def feedback():
            nonlocal calls
            calls += 1
            if calls == 3:
                self.arm.check_writable.side_effect = RuntimeError("owner_lost")
            return self.verified(calls > 1)
        self.g.read_feedback = feedback
        with self.assertRaisesRegex(RuntimeError, "owner_lost"):
            self.g.initialize(unloaded=True)
        self.write.assert_called_once()
        self.assertEqual(self.write.call_args.args[1], 0x0100)

    @patch("gripper.time.sleep")
    def test_lost_verification_stops_after_one_request(self, sleep):
        self.g.read_feedback = Mock(side_effect=[self.verified(False), self.g.read_feedback()])
        with self.assertRaisesRegex(RuntimeError, "勿重发"):
            self.g.initialize(unloaded=True)
        self.assertEqual(self.write.call_count, 1)
        self.assertEqual(self.write.call_args.args[1], 0x100)

    @patch("gripper.time.sleep")
    def test_init_and_position(self, sleep):
        self.g.read_feedback = Mock(return_value=self.verified(False))
        sleep.side_effect = lambda _: setattr(self.g.read_feedback, "return_value", self.verified(True))
        result = self.g.initialize(unloaded=True)
        self.assertTrue(result["initialized"])
        self.assertTrue(result["parameters_sent"])
        self.assertTrue(result["init_transition_seen"])
        self.assertTrue(result["feedback_verified"])
        sleep.assert_called_once_with(cfg.grip_init_wait_ms / 1000)
        with self.assertRaises(RuntimeError):
            self.g.initialize(unloaded=True)
        receipt = self.g.set_position(500, initialized=True, unloaded=True)
        self.assertEqual(receipt, {"sent": True, "target": 500, "position": None})
        self.g.close()
        self.assertEqual([a.args[1:-1] for a in self.write.call_args_list], [
            (0x100, 1, 1, 0), (0x101, cfg.grip_force, 1, 1),
            (0x104, cfg.grip_speed, 1, 1), (0x103, 500, 1, 1)])

    def test_invalid_arguments_and_no_implicit_consent(self):
        for params in ({}, {"unloaded": 1}, {"unloaded": True, "speed": 0},
                       {"unloaded": True, "force": 19}):
            with self.assertRaises(ValueError):
                self.g.initialize(**params)
        for pos in (-1, 1001, False, 50.0):
            with self.assertRaises(ValueError):
                self.g.set_position(pos, initialized=True, unloaded=True)
        for params in ({}, {"initialized": True}, {"unloaded": True}):
            with self.assertRaises(ValueError):
                self.g.set_position(500, **params)
        self.write.assert_not_called()

    def test_error_stops_init_without_retry(self):
        self.g.read_feedback = Mock(return_value=self.verified(False))
        def uncertain(*args):
            self.write_command(*args)
            return -71
        self.write.side_effect = uncertain
        with self.assertRaisesRegex(RuntimeError, "-71"):
            self.g.initialize(unloaded=True)
        self.g.close()
        other = Gripper(self.arm)
        other.read_feedback = Mock(return_value=self.verified(False))
        with self.assertRaises(RuntimeError):
            other.initialize(unloaded=True)
        self.assertEqual(self.write.call_count, 1)

    def test_no_use_after_session_change_or_thread_error(self):
        self.arm.handle = ct.c_void_p(self.h.value)  # New login may reuse the address.
        with self.assertRaises(RuntimeError):
            self.g.read()
        self.arm.handle = self.h
        self.arm.check_connected.side_effect = RuntimeError("wrong thread")
        with self.assertRaisesRegex(RuntimeError, "wrong thread"):
            self.g.set_position(500, initialized=True, unloaded=True)
        self.write.assert_not_called()


if __name__ == "__main__":
    unittest.main()
