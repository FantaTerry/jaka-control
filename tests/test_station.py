"""工位服务的设备准备与回读。只用内存替身，无 SDK、设备、网络或真实延时。"""
from contextlib import ExitStack, redirect_stdout, redirect_stderr
import io
from pathlib import Path
import sys
from unittest import TestCase, main as run_tests
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import arm
from python import station
from python.track_config import cfg


class Cabinet:
    def __init__(self, side, events):
        self.side, self.ip, self.events = side, "mock", events
        self.state = (0, 0)
        self.ft = 0
        self.fault = self.busy = False
        self.cache = dict(init_state=0, grip_state=0, position=0, fault=None)
        self.tio_ok = True
        self.transition = True
        self.verified = True
        self.lost_after_init = False

    def mode(self):
        return 0

    def __enter__(self):
        self.events.append(("connect", self.side))
        return self

    def __exit__(self, *exc):
        self.events.append(("close", self.side))

    def status(self):
        return dict(online=1, powered=self.state[0], enabled=self.state[1],
                    error=int(self.fault), estop=0, protective=0, limit=0, drag=0)

    def idle(self, *, powered_off=False):
        if self.busy:
            raise RuntimeError("busy")
        return True

    def sensor(self):
        return dict(enabled=self.ft, reference="sensor")

    def power_on(self):
        assert self.state == (0, 0)
        self.events.append(("power-on", self.side))
        self.state = (1, 0)

    def enable(self):
        assert self.state == (1, 0)
        self.events.append(("enable", self.side))
        self.state = (1, 1)

    def disable(self):
        assert self.state == (1, 1)
        self.events.append(("disable", self.side))
        self.state = (1, 0)

    def power_off(self):
        assert self.state == (1, 0)
        self.events.append(("power-off", self.side))
        self.state = (0, 0)

    def sensor_on(self):
        assert self.state == (1, 1) and not self.ft
        self.events.append(("sensor-on", self.side))
        self.ft = 1


class Grip:
    def __init__(self, cabinet):
        self.arm = cabinet

    def read_feedback(self):
        if self.arm.verified:
            return dict(tio_matches=self.arm.tio_ok, feedback_verified=True, fresh=True,
                        sample_age_ms=5, initialized=bool(self.arm.cache["init_state"]),
                        grip_state=1, fault=0, source="mock_device", status_cache=self.arm.cache.copy())
        return dict(tio_matches=self.arm.tio_ok, feedback_verified=False, initialized=None,
                    feedback_state="cache_only", status_cache=self.arm.cache.copy())

    def initialize(self, *, unloaded):
        assert unloaded and self.arm.state == (1, 1)
        self.arm.events.append(("init", self.arm.side))
        if self.arm.transition:
            self.arm.cache.update(init_state=1, grip_state=1)
        if self.arm.lost_after_init:
            self.arm.verified = False
        return dict(self.read_feedback(), sent=True, parameters_sent=self.arm.transition,
                    init_transition_seen=self.arm.transition)

    def close(self):
        pass


class Station(TestCase):
    def setUp(self):
        self.events = []
        self.arms = {s: Cabinet(s, self.events) for s in station.SIDES}
        self.left, self.right = self.arms.values()
        stack = self.enter = ExitStack()
        self.addCleanup(stack.close)
        self.output = stack.enter_context(redirect_stdout(io.StringIO()))
        stack.enter_context(redirect_stderr(io.StringIO()))
        self.login = stack.enter_context(patch.object(station, "Arm", side_effect=self.arms.get))
        self.bounded = station._bounded_side
        stack.enter_context(patch.object(station, "_bounded_side", station._side_rows))
        self.child = stack.enter_context(patch.object(station.subprocess, "run", side_effect=AssertionError))
        stack.enter_context(patch("gripper.Gripper", Grip))
        self.gate = Mock()
        self.confirm = self.gate.authorize
        self.log = stack.enter_context(patch.object(station, "log"))
        legacy = stack.enter_context(patch("python.permit.confirm_y", side_effect=AssertionError("重复确认")))
        self.addCleanup(legacy.assert_not_called)
        self.chassis = stack.enter_context(patch("chassis.read_base", return_value=dict(ready_stationary=True, reason="")))
        self.cameras = stack.enter_context(patch("cameras.check_observation",
                                                      return_value=("SKIPPED", "无源", "")))
        self.clock = 0.
        stack.enter_context(patch.object(station, "time", Mock(monotonic=lambda: self.clock,
                                                              monotonic_ns=lambda: int(self.clock*1e9),
                                                              sleep=self.advance)))

    def advance(self, seconds):
        self.clock += seconds

    def manage(self, action, group="arms", *, sensor_on=False):
        return station.manage(action, group, runtime=self.gate, sensor_on=sensor_on)

    def writes(self):
        return [e for e in self.events if e[0] not in ("connect", "close")]

    def test_scoped_check_reads_only_selected_devices(self):
        station.check("grippers").display(detail=True)
        self.assertIn("status_cache", self.output.getvalue())
        self.chassis.assert_not_called()
        self.cameras.assert_not_called()
        station.check("base")
        station.check("camera")
        self.chassis.assert_called_once_with()
        self.cameras.assert_called_once_with("camera", frame=None)
        self.child.assert_not_called()
        self.assertEqual(self.writes(), [])
        self.confirm.assert_not_called()

    def test_bad_options_or_missing_owner_rejected_before_login(self):
        for action, group, sensor_on in (("status", "arms", False), ("init-grippers", None, False),
                                         ("up", "both", False), ("down", "arms", True), ("up", "left", 1),
                                         ("enable", "left", False), ("power-off", "right", False)):
            with self.subTest(action=action, group=group), self.assertRaises(ValueError):
                self.manage(action, group, sensor_on=sensor_on)
        with self.assertRaises(TypeError):
            station.manage("up", "arms")
        with self.assertRaisesRegex(RuntimeError, "工位服务"):
            station.manage("up", "arms", runtime=None)
        self.gate.check.side_effect = RuntimeError("owner_lost")
        with self.assertRaisesRegex(RuntimeError, "owner_lost"):
            self.manage("up")
        self.login.assert_not_called()
        self.confirm.assert_not_called()
        self.gate.begin_write.assert_not_called()

    def test_base_stop_propagates_failure_without_retry_or_arm_login(self):
        with patch("chassis.Chassis") as factory:
            base = factory.return_value.__enter__.return_value
            base.stop.side_effect = RuntimeError("停车未确认")
            with self.assertRaisesRegex(RuntimeError, "停车未确认"):
                station.stop_base()
            factory.assert_called_once_with()
            self.assertEqual([call[0] for call in base.method_calls], ["stop"])
            factory.return_value.__exit__.assert_called_once()
        self.login.assert_not_called()
        self.confirm.assert_not_called()

    def test_staged_up_and_down(self):
        self.manage("up")
        self.manage("up")
        self.manage("down")
        self.manage("down")
        self.assertEqual(self.writes(), [(phase, side) for phase in
                         ("power-on", "enable", "disable", "power-off") for side in station.SIDES])
        self.assertEqual(self.confirm.call_count, 2)
        self.assertEqual(self.events[-2:], [("close", "right"), ("close", "left")])

    def test_service_one_approval_for_explicit_stages_and_noop_does_not_write(self):
        runtime = Mock()
        runtime.begin_write.side_effect = lambda: self.assertEqual(self.writes(), [])
        result = station.manage("up", "left", sensor_on=True, runtime=runtime)
        self.assertEqual(result, dict(power={"left":(1, 1)}, changed=True))
        self.assertEqual(self.writes(), [("power-on","left"), ("enable","left"), ("sensor-on","left")])
        self.confirm.assert_not_called()
        runtime.authorize.assert_called_once()
        hint, digest, expiry = runtime.authorize.call_args.args
        self.assertIn("left power-on", hint)
        self.assertIn("腕力", hint)
        self.assertNotIn("right", hint)
        self.assertRegex(digest, "^[a-f0-9]{64}$")
        self.assertEqual(expiry, cfg.station_confirm_ms * 1_000_000)
        runtime.begin_write.assert_called_once()
        runtime.reset_mock()
        result = station.manage("up", "left", sensor_on=True, runtime=runtime)
        self.assertEqual(result, dict(power={"left":(1, 1)}, changed=False))
        runtime.authorize.assert_not_called()
        runtime.begin_write.assert_not_called()

    def test_service_rejects_changed_mode_expired_grant_and_lost_owner(self):
        runtime = Mock()
        runtime.authorize.side_effect = lambda *_: setattr(self.left, "mode", lambda: 1)
        with self.assertRaisesRegex(RuntimeError, "REAL"):
            station.manage("up", "left", runtime=runtime)
        runtime.begin_write.assert_not_called()
        self.left.mode = lambda: 0
        runtime.authorize.side_effect = lambda *_: self.advance(cfg.station_confirm_ms / 1000)
        with self.assertRaisesRegex(RuntimeError, "过期"):
            station.manage("up", "left", runtime=runtime)
        runtime.begin_write.assert_not_called()
        self.assertFalse(self.writes())
        runtime.authorize.side_effect = None
        def check():
            if self.writes():
                raise RuntimeError("owner_lost")
        runtime.check.side_effect = check
        with self.assertRaisesRegex(RuntimeError, "owner_lost"):
            station.manage("up", "arms", runtime=runtime)
        runtime.begin_write.assert_called_once()
        self.assertEqual(self.writes(), [("power-on", "left")])
        self.assertEqual(self.events[-2:], [("close", "right"), ("close", "left")])

    def test_service_requires_marker_before_gripper_and_separates_grants(self):
        self.left.state = self.right.state = (1,1)
        runtime = Mock()
        runtime.begin_write.side_effect = OSError("marker unavailable")
        for side in station.SIDES:
            with self.assertRaisesRegex(OSError, "marker"):
                station.manage("init-grippers", side, runtime=runtime)
        self.assertFalse(self.writes())
        self.assertEqual(len({c.args[1] for c in runtime.authorize.call_args_list}), 2)
        self.confirm.assert_not_called()

    def test_service_reservation_survives_only_the_dedicated_check_child(self):
        with patch("arm._station_fd", return_value=17) as fd:
            self.child.side_effect = None
            self.child.return_value.stdout = '{"left":{"status":"UNKNOWN","reason":"fixture"}}'
            found = self.bounded("left", True, False)
            self.assertEqual(found["left"].reason, "fixture")
            self.assertEqual(self.child.call_args.kwargs["pass_fds"], (17,))
            fd.side_effect = RuntimeError("无预约")
            with self.assertRaisesRegex(RuntimeError, "无预约"):
                self.bounded("left", True, False)
            self.child.assert_called_once()

    def test_mixed_state_only_runs_missing_steps(self):
        self.left.state = (1, 0)
        self.manage("up")
        self.assertEqual(self.writes(), [("power-on","right"), ("enable","left"), ("enable","right")])
        self.assertNotIn("left power-on", self.confirm.call_args.args[0])
        self.manage("down")
        self.assertEqual(self.writes()[3:], [("disable","left"), ("disable","right"),
                                             ("power-off","left"), ("power-off","right")])
        self.assertEqual(self.confirm.call_count, 2)

    def test_partial_failure_no_retry_or_rollback(self):
        self.right.power_on = Mock(side_effect=RuntimeError("SDK failure"))
        with self.assertRaisesRegex(RuntimeError, "SDK failure"):
            self.manage("up")
        self.right.power_on.assert_called_once()
        self.assertEqual(self.writes(), [("power-on", "left")])
        self.assertEqual(self.events[-2:], [("close", "right"), ("close", "left")])
        self.log.warning.assert_called_once()
        message = self.log.warning.call_args.args[0]
        self.assertIn("'powered': 1", message)
        self.assertIn("'powered': 0", message)

    def test_readback_timeout_is_not_a_retry(self):
        self.left.power_on = Mock()
        with self.assertRaises(TimeoutError):
            self.manage("up")
        self.left.power_on.assert_called_once()
        self.assertFalse(self.writes())

    def test_confirmation_and_expiry(self):
        self.confirm.side_effect = RuntimeError("cancel")
        with self.assertRaisesRegex(RuntimeError, "cancel"):
            self.manage("up")
        self.confirm.side_effect = lambda *_: self.advance(cfg.station_confirm_ms / 1000)
        with self.assertRaisesRegex(RuntimeError, "过期"):
            self.manage("up")
        self.confirm.side_effect = lambda *_: setattr(self.right, "state", (1, 1))
        with self.assertRaisesRegex(RuntimeError, "变化"):
            self.manage("up")
        self.assertFalse(self.writes())

    def test_both_prechecked_and_no_grip_release(self):
        self.right.busy = True
        with self.assertRaisesRegex(RuntimeError, "busy"):
            self.manage("up")
        self.right.busy = False
        self.left.state = self.right.state = (1, 1)
        self.right.cache["grip_state"] = 2
        with self.assertRaisesRegex(RuntimeError, "夹持"):
            self.manage("down")
        self.assertFalse(self.writes())

    def test_grip_may_be_moving(self):
        self.left.state = self.right.state = (1, 1)
        self.right.cache.update(init_state=1, grip_state=0)
        with self.assertRaisesRegex(RuntimeError, "动作"):
            self.manage("down")
        self.assertFalse(self.writes())

    def test_opt_in_only(self):
        self.right.ft = 1
        self.manage("up", sensor_on=True)
        self.assertEqual(self.writes()[4:], [("sensor-on", "left")])
        self.manage("init-grippers", "right")
        self.assertEqual(self.writes()[4:], [("sensor-on", "left"), ("init", "right")])
        self.assertEqual(self.confirm.call_count, 2)
        self.assertIn("初始化请求结果", self.log.debug.call_args.args[0])
        self.assertIn("夹爪可能开合", self.confirm.call_args.args[0])

    def test_grip_pair_validation(self):
        self.left.state = self.right.state = (1, 1)
        self.right.tio_ok = False
        with self.assertRaisesRegex(RuntimeError, "TIO"):
            self.manage("init-grippers", "arms")
        self.assertFalse(self.writes())
        self.right.tio_ok = True
        self.left.transition = False
        with self.assertRaisesRegex(RuntimeError, "未确认"):
            self.manage("init-grippers", "arms")
        self.assertEqual(self.writes(), [("init", "left")])

    def test_unconfirmed_readback_stops_before_second_gripper(self):
        self.left.state = self.right.state = (1, 1)
        self.left.lost_after_init = True
        with self.assertRaisesRegex(RuntimeError, "初始化未知"):
            self.manage("init-grippers", "arms")
        self.confirm.assert_called_once()
        self.assertEqual(self.writes(), [("init", "left")])

    def test_missing_gripper_evidence_never_authorizes_init(self):
        self.left.state = self.right.state = (1, 1)
        self.right.verified = False
        self.right.cache.update(init_state=1, grip_state=1)
        with self.assertRaisesRegex(RuntimeError, "未确认"):
            self.manage("init-grippers", "arms")
        self.confirm.assert_not_called()
        self.assertFalse(self.writes())

    def test_unknown_or_stale_gripper_blocks_down_and_init_skip(self):
        self.left.state = self.right.state = (1, 1)
        self.right.verified = False
        self.right.cache.update(init_state=1, grip_state=1)
        with self.assertRaisesRegex(RuntimeError, "初始化未知"):
            self.manage("down")
        self.left.state = self.right.state = (1, 0)
        with self.assertRaisesRegex(RuntimeError, "初始化未知"):
            self.manage("down")
        self.left.state = self.right.state = (1, 1)
        self.right.verified = True
        stale = dict(Grip(self.right).read_feedback(), fresh=False)
        with patch.object(Grip, "read_feedback", return_value=stale), self.assertRaisesRegex(RuntimeError, "未确认"):
            self.manage("init-grippers", "right")
        self.assertFalse(self.writes())

    def test_single_side_management_and_mode_gate(self):
        self.manage("up", "left")
        self.assertEqual(self.writes(), [("power-on", "left"), ("enable", "left")])
        self.assertNotIn(("connect", "right"), self.events)
        self.manage("down", "left")
        self.assertEqual(self.writes()[-2:], [("disable", "left"), ("power-off", "left")])
        self.right.mode = lambda: 2
        with self.assertRaisesRegex(RuntimeError, "REAL"):
            self.manage("up", "arms")
        self.assertEqual(len(self.writes()), 4)

    def test_offline_inpos_exception_does_not_clear_other_faults(self):
        a = arm.Arm("left")
        def report(name, output):
            output._obj.value = self.bits
        a._call = report
        a._healthy = lambda: self.left.status()
        self.bits = 16
        self.assertTrue(a.idle(powered_off=True))
        with self.assertRaises(RuntimeError):
            a.idle()
        self.bits = 16 | 64
        with self.assertRaisesRegex(RuntimeError, "暂停"):
            a.idle(powered_off=True)
        self.left.state = (1, 0)
        self.bits = 16
        with self.assertRaisesRegex(RuntimeError, "状态改变"):
            a.idle(powered_off=True)


if __name__ == "__main__":
    run_tests()
