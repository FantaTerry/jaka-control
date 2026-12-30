"""Use real SDK messages with a mocked transport. No network or robot."""
from pathlib import Path
import sys
import unittest
import tempfile
import threading
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
import chassis
from chassis import Chassis, BaseUnavailable, reserve_stationary, read_base

try:
    site = ROOT / "build/chassis_site"
    sys.path.insert(0, str(site if site.is_dir() else next((ROOT / "devices/chassis").glob("sros*.whl"))))
    from sros_sdk_py.main_pb2 import SystemState
except ImportError as exc:
    raise unittest.SkipTest("Install chassis dependencies first") from exc
finally:
    sys.path.pop(0)


class ChassisTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        reserve = patch("chassis._BASE_LOCK", Path(tmp.name)/"reservation")
        reserve.start()
        self.addCleanup(reserve.stop)
        owner = patch("arm._station_fd", return_value=7)
        self.owner = owner.start()
        self.addCleanup(owner.stop)
        client = patch("sros_sdk_py.SrpClient")
        self.sdk = client.start().return_value
        self.addCleanup(client.stop)
        s = self.s = SystemState()
        s.sys_state = s.SYS_STATE_IDLE
        s.emergency_state = s.STATE_EMERGENCY_NONE
        s.operation_state = s.OPERATION_AUTO
        s.oba_enable_state = s.OBA_ENABLED
        s.manual_control_oba_state = True
        s.control_mutex_lock_state = s.UNLOCKED
        s.new_movement_task_state = s.NEW_MOVEMENT_TASK_STATE_READY
        s.fleet_mode = s.FLEET_MODE_OFFLINE
        s.mc_state.state = s.mc_state.MC_IDLE
        self.sdk.fetch_system_state.return_value = s
        self.sdk.get_current_system_state.return_value = s
        self.confirmed = dict(watchdog_confirmed=True, unloaded_confirmed=True)

    def test_readonly_and_failed_fetch(self):
        with Chassis() as base:
            self.assertEqual(base.state()["emergency"], "STATE_EMERGENCY_NONE")
            self.assertIsNone(base.state()["pose_mm_mrad"])
            self.sdk.fetch_system_state.return_value = None
            with self.assertRaises(ConnectionError):
                base.state()
        self.sdk.set_remote_control.assert_not_called()
        self.sdk.set_remote_control_speed.assert_not_called()
        self.sdk.disconnect.assert_called_once()

    def test_failed_connect(self):
        self.sdk.connect.return_value = False
        with self.assertRaises(ConnectionError):
            Chassis().connect()
        self.sdk.disconnect.assert_called_once()

    def test_incompatible_protobuf(self):
        with patch("google.protobuf.__version__", "5.29.6"):
            with self.assertRaisesRegex(RuntimeError, "protobuf 5.29.6"):
                Chassis().connect()
        self.sdk.connect.assert_not_called()

    def test_refuse(self):
        with Chassis() as base:
            for flags in ({}, dict(watchdog_confirmed=True), dict(unloaded_confirmed=True),
                          dict(watchdog_confirmed=True, unloaded_confirmed=1)):
                with self.assertRaises(RuntimeError):
                    base.jog(20, 0, 30, **flags)
            for args in [(20, 1, 100), (1, 0, 151), (51, 0, 10), (True, 0, 1)]:
                with self.assertRaises(ValueError):
                    base.jog(*args, **self.confirmed)
            self.s.emergency_state = self.s.STATE_EMERGENCY_RECOVERABLE
            with self.assertRaises(RuntimeError):
                base.jog(20, 0, 30, **self.confirmed)
        self.sdk.set_remote_control.assert_not_called()
        self.sdk.release_emergency_stop.assert_not_called()
        self.sdk.set_remote_control_speed.assert_not_called()

    def test_zero_reply_and_cached_push_cannot_claim_stationary(self):
        self.s.req_seq = 17
        with Chassis() as base:
            with patch("chassis._ms", side_effect=[100, 106, 201, 202]):
                first = base.state()
                again = base.state()
        self.assertEqual(first["request_ms"], 100)
        self.assertEqual(first["response_age_ms"], 6)
        for state in (first, again):
            self.assertIsNone(state["stationary"])
            self.assertIsNone(state["ready_stationary"])
            self.assertIsNone(state["sample_ms"])
            self.assertIsNone(state["age_ms"])
            self.assertIn("采样", state["reason"])
            self.assertEqual(state["operation"], "OPERATION_AUTO")
        # No upper-layer assumption converts a new req_seq to new sensor data.
        self.s.req_seq += 1
        self.assertIsNone(read_base()["ready_stationary"])
        with self.assertRaisesRegex(BaseUnavailable, "采样"):
            with reserve_stationary():
                self.fail("unverified SRP zero authorized the grasp")
        self.sdk.get_current_system_state.assert_not_called()
        self.assert_read_only()

    def assert_read_only(self):
        self.sdk.set_remote_control.assert_not_called()
        self.sdk.set_remote_control_speed.assert_not_called()
        self.sdk.set_remote_control_oba.assert_not_called()
        self.sdk.emergency_stop.assert_not_called()
        self.sdk.release_emergency_stop.assert_not_called()

    def test_no_remote_takeover_even_with_claims(self):
        # A stalled command or lost mode receipt cannot be made safe by the
        # 150-ms intent limit. Neither operation is started in this build.
        self.sdk.set_remote_control.side_effect = TimeoutError("mode acknowledgement lost")
        self.sdk.set_remote_control_speed.side_effect = AssertionError("speed send would block")
        with Chassis() as base:
            for args in ((-21, 0, 1), (0, 80, 150)):
                with self.assertRaisesRegex(RuntimeError, "独立失令停车"):
                    base.jog(*args, **self.confirmed)
        self.assert_read_only()

    def test_missing_oba(self):
        self.s.oba_enable_state = self.s.OBA_DISABLED
        self.assertFalse(read_base()["ready_stationary"])
        self.assert_read_only()

    def test_no_takeover_manual_active_jobs_or_cargo(self):
        s = self.s
        with Chassis() as base:
            for obj, field, value in [(s, "operation_state", s.OPERATION_MANUAL),
                                      (s, "load_state", s.LOAD_FULL),
                                      (s, "emergency_state", s.STATE_EMERGENCY_RECOVERABLE),
                                      (s.running_mission, "state", s.running_mission.MISSION_STATUS_PAUSED),
                                      (s.movement_state, "state", s.movement_state.MT_WAIT_FOR_START),
                                      (s.action_state, "state", s.action_state.AT_RUNNING)]:
                old = getattr(obj, field)
                setattr(obj, field, value)
                with self.subTest(field=field):
                    self.assertFalse(base.state()["ready_stationary"])
                setattr(obj, field, old)
        self.assert_read_only()

    def test_moving_refuses_reservation(self):
        for field in ("v_x", "v_y", "w"):
            setattr(self.s.mc_state, field, 1)
            self.assertFalse(read_base()["stationary"])
            with self.assertRaises(BaseUnavailable) as fault:
                with reserve_stationary():
                    self.fail("moving base")
            self.assertEqual(fault.exception.reason, "base_moving")
            setattr(self.s.mc_state, field, 0)
        self.assert_read_only()

    def test_stale_read_and_disconnected(self):
        with Chassis() as base:
            with patch("chassis._ms", side_effect=[1, 301]):
                with self.assertRaises(BaseUnavailable) as fault:
                    base.state()
                self.assertEqual(fault.exception.reason, "base_stale")
            self.sdk.is_connected.side_effect = [True, False]
            with self.assertRaises(ConnectionError):
                base.state()
        self.assert_read_only()

    def test_blocked_reader_is_bounded_and_read_only(self):
        gate, stopped = threading.Event(), threading.Event()
        self.sdk.disconnect.side_effect = stopped.set
        self.sdk.fetch_system_state.side_effect = lambda: gate.wait(2) and self.s
        with patch("chassis._READ_S", 0.03):
            try:
                with self.assertRaises(TimeoutError):
                    read_base()
                self.assertFalse(gate.is_set())
            finally:
                gate.set()
            self.assertTrue(stopped.wait(1))
        self.assert_read_only()

    @staticmethod
    def fact(stamp, **extra):
        state = dict(ready_stationary=True, stationary=True, operation="OPERATION_AUTO",
                     sample_ms=stamp, source="synthetic", vx_mm_s=0, vy_mm_s=0, w_mrad_s=0)
        state.update(extra)
        return state

    def test_reservation_rejects_jog_and_frozen_monitor(self):
        frozen, gate = threading.Event(), threading.Event()
        def poll():
            if not frozen.is_set():
                frozen.set()
            else:
                gate.wait(1)
            return self.fact(100)
        try:
            with patch("chassis._ms", return_value=100) as clock, patch.object(Chassis, "state", side_effect=poll):
                with reserve_stationary() as guard:
                    self.assertEqual(guard.state()["source"], "synthetic")
                    self.assertEqual(guard.sample_ms(), 100)
                    with self.assertRaisesRegex(RuntimeError, "BUSY"):
                        Chassis().jog(20, 0, 10, **self.confirmed)
                    with self.assertRaisesRegex(RuntimeError, "BUSY"):
                        with reserve_stationary():
                            self.fail()
                    clock.return_value = 399
                    self.assertEqual(guard.sample_ms(), 100)
                    clock.return_value = 400
                    with self.assertRaises(BaseUnavailable) as fault:
                        guard.sample_ms()
                    self.assertEqual(fault.exception.reason, "base_stale")
                    gate.set()
                with self.assertRaises(BaseUnavailable):
                    guard.sample_ms()
        finally:
            gate.set()
        self.assert_read_only()

    def test_monitor_rejects_disconnection_and_movement(self):
        for result, reason in ((ConnectionError("lost"), "base_unknown"),
                               (self.fact(110, w_mrad_s=-2), "base_moving")):
            with self.subTest(reason=reason), patch("chassis._ms", return_value=120), \
                    patch.object(Chassis, "state", side_effect=[self.fact(100), result]):
                closed = threading.Event()
                self.sdk.disconnect.side_effect = closed.set
                with reserve_stationary() as guard:
                    self.assertTrue(closed.wait(2))
                    with self.assertRaises(BaseUnavailable) as fault:
                        guard.sample_ms()
                    self.assertEqual(fault.exception.reason, reason)
        self.assert_read_only()

    def test_changing_source_and_stale_frames_latch(self):
        for stamp, now, reason, changes in [
            (100, 101, "base_stale", {}), (99, 101, "base_stale", {}),
            (120, 101, "base_stale", {}), (400, 400, "base_stale", {}),
            (120, 120, "base_moving", {"vy_mm_s": -1}),
            (120, 120, "base_unknown", {"source": "reconnected"}),
            (120, 120, "base_unknown", {"sample_ms": None}),
            (120, 120, "base_unknown", {"ready_stationary": False}),
            (120, 120, "base_unknown", {"operation": "OPERATION_MANUAL"}),
            (120, 120, "base_unknown", {"vx_mm_s": None})]:
            with self.subTest(stamp=stamp, now=now, changes=changes):
                guard = chassis._Reservation()
                with patch("chassis._ms", return_value=100) as clock:
                    guard._accept(self.fact(100))
                    clock.return_value = now
                    with self.assertRaises(BaseUnavailable) as error:
                        guard._accept(self.fact(stamp, **changes))
                    self.assertEqual(error.exception.reason, reason)
                    # A later valid value must never unsuspend a failed task.
                    with self.assertRaises(BaseUnavailable) as error:
                        guard.sample_ms()
                    self.assertEqual(error.exception.reason, reason)

    def test_blocked_monitor_does_not_block_readout(self):
        blocked, gate = threading.Event(), threading.Event()
        def read():
            if started.is_set():
                blocked.set()
                gate.wait(2)
                raise ConnectionError()
            started.set()
            return self.fact(100)
        started = threading.Event()
        with patch("chassis._ms", return_value=100) as clock, patch.object(Chassis,"state",side_effect=read):
            with reserve_stationary() as guard:
                try:
                    self.assertTrue(blocked.wait(1))
                    clock.return_value = 400
                    with self.assertRaises(BaseUnavailable) as error:
                        guard.sample_ms()
                    self.assertEqual(error.exception.reason, "base_stale")
                finally:
                    gate.set()

    def test_explicit_stop_rejects_unknown_mode(self):
        with Chassis() as base, self.assertRaisesRegex(RuntimeError, "停车未确认"):
            base.stop()
        self.assert_read_only()

    def test_no_station_reservation_no_start_but_stop_is_independent(self):
        self.owner.side_effect = RuntimeError("无预约")
        with self.assertRaisesRegex(RuntimeError, "无预约"), reserve_stationary():
            self.fail()
        self.sdk.connect.assert_not_called()
        self.s.operation_state = self.s.OPERATION_MANUAL
        with chassis._base_lock(), Chassis() as base, self.assertRaisesRegex(RuntimeError, "停车未确认"):
            base.stop()
        self.sdk.set_remote_control_speed.assert_called_once_with(0, 0, 0)
        self.sdk.set_remote_control.assert_not_called()

    def test_no_stop_confirmation_from_raw_zero(self):
        self.s.operation_state = self.s.OPERATION_MANUAL
        with Chassis() as base, self.assertRaisesRegex(RuntimeError, "停车未确认"):
            base.stop()
        self.sdk.set_remote_control_speed.assert_called_once_with(0, 0, 0)
        self.sdk.set_remote_control.assert_not_called()
        self.sdk.emergency_stop.assert_not_called()

    def test_unknown_motion_cannot_be_silently_switched_back(self):
        self.s.operation_state = self.s.OPERATION_MANUAL
        self.sdk.set_remote_control_speed.side_effect = TimeoutError("send failed")
        with Chassis() as base, self.assertRaisesRegex(RuntimeError, "停车未确认"):
            base.stop()
        self.sdk.set_remote_control.assert_not_called()
        self.sdk.release_emergency_stop.assert_not_called()
        self.sdk.emergency_stop.assert_called_once()

    def test_motion_after_zero_triggers_old_fallback_and_never_confirms_stop(self):
        self.s.operation_state = self.s.OPERATION_MANUAL
        self.s.mc_state.v_x = -4
        with patch("chassis.time.sleep"), Chassis() as base:
            with self.assertRaisesRegex(RuntimeError, "软件急停"):
                base.stop()
        self.assertEqual(self.sdk.set_remote_control_speed.call_count, 5)
        self.sdk.emergency_stop.assert_called_once()
        self.sdk.set_remote_control.assert_not_called()

    def test_blocked_stop_no_confirmation(self):
        self.s.operation_state = self.s.OPERATION_MANUAL
        gate = threading.Event()
        self.sdk.set_remote_control_speed.side_effect = lambda *args: gate.wait(2)
        with patch("chassis._STOP_S", 0.05), Chassis() as base:
            try:
                with self.assertRaisesRegex(RuntimeError, "停车未确认"):
                    base.stop()
                self.sdk.set_remote_control_speed.assert_called_once_with(0, 0, 0)
                with self.assertRaisesRegex(RuntimeError, "BUSY"):
                    base.stop()
                self.sdk.set_remote_control_speed.assert_called_once_with(0, 0, 0)
            finally:
                gate.set()
        self.sdk.set_remote_control.assert_not_called()


if __name__ == "__main__":
    unittest.main()
