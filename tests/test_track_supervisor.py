"""A fake worker and local socket pairs exercise the supervisor without an SDK."""
from contextlib import ExitStack, nullcontext, redirect_stdout
import fcntl
import io
import json
import math
import os
from pathlib import Path
import socket
import struct
import sys
import tempfile
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from python import track_supervisor as sup
from keyboard_fixture import KeyboardFixture


def _read_all(sock):
    records = []
    while True:
        try:
            packet = sock.recv(512)
        except (BlockingIOError, ConnectionResetError):
            break
        if not packet:
            break
        records.append(packet)
    return records


class SupervisorTest(unittest.TestCase):
    def setUp(self):
        stack = ExitStack()
        self.addCleanup(stack.close)
        self.stack = stack
        self.now = 1000
        root = Path(stack.enter_context(tempfile.TemporaryDirectory()))
        stack.enter_context(patch.object(sup, "ROOT", root))
        # This fixture only exercises the event loop. Real release packets,
        # stale claims and missing receipts use independent socket tests.
        stack.enter_context(patch.object(sup, "_confirm_release", return_value="released"))
        self.directory = root / "data" / "123456"
        self.binary = Path("/fixture/track_shadow")
        self.review = b"review bytes\nsecond line\n"
        self.source = stack.enter_context(KeyboardFixture([0, 0, 1], 6, 8000))
        self.check = Mock()
        self.keys = Mock(return_value=".")
        self.child = Mock(returncode=None)
        self.child.poll.return_value = None
        self.child.wait.return_value = 0
        self.script = {}
        self.fifo_script = {}
        self.ready = True
        self.tty = stack.enter_context(patch.object(sup, "_keys", return_value=nullcontext()))
        self.write = Mock(return_value=True)
        stack.enter_context(patch.object(sup, "_status_writer", return_value=self.write))
        stack.enter_context(patch.object(sup, "_watch_terminal", return_value=(0, self.check)))
        stack.enter_context(patch.object(sup, "_key", self.keys))
        stack.enter_context(patch.object(sup, "_ms", lambda: self.now))
        stack.enter_context(patch.object(sup, "time", Mock(sleep=self.sleep)))
        stack.enter_context(patch.object(sup.subprocess, "Popen", self.spawn))
        stack.enter_context(redirect_stdout(io.StringIO()))
        if not sys.platform.startswith("linux"):
            # Darwin lacks AF_UNIX SOCK_SEQPACKET and /proc/self/fd.
            pair = socket.socketpair
            stack.enter_context(patch.object(sup.socket, "socketpair",
                                             lambda *_: pair(socket.AF_UNIX, socket.SOCK_DGRAM)))
            stack.enter_context(patch.object(sup, "_review_fd", self.temporary_review))

    @staticmethod
    def temporary_review(review):
        with tempfile.NamedTemporaryFile() as tmp:
            tmp.write(review)
            tmp.flush()
            return os.open(tmp.name, os.O_RDONLY)

    def display(self, age=0, state=b"IDLE", scale=1., consumed=0, direction=0, reason=b"", armed=0):
        stamp = self.now-age
        header = sup._DISPLAY.pack(stamp, 10., 20., 30., 40., 50., 60.,
                                   scale, state, reason, consumed, direction)
        arm = sup._ARM.pack(stamp*1000000, 1, 0, 1, *([0.]*21), 1, stamp*1000000, 0, 0)
        return header + arm + arm + sup._GOAL.pack(*([0.]*7), *([0]*4), armed, *([0]*4), 0x403)

    def spawn(self, args, *, cwd, env, pass_fds):
        left, right, events, review = pass_fds
        self.assertEqual(args, [str(self.binary), "both", "xyz", "123456", str(left), str(right),
                                "track4", sup.cfg.digest, str(events), str(review)])
        self.assertEqual(cwd, sup.ROOT)
        self.assertEqual(env, sup._ENV)
        self.assertEqual(os.fstat(review).st_nlink, 0)
        self.assertEqual(fcntl.fcntl(review, fcntl.F_GETFL) & os.O_ACCMODE, os.O_RDONLY)
        self.assertEqual(os.read(review, 1024), self.review)
        def peer(fd):
            sock = self.stack.enter_context(socket.socket(fileno=os.dup(fd)))
            sock.setblocking(False)
            return sock
        self.controls = [peer(left), peer(right)]
        self.events = peer(events)
        for control in self.controls:
            stop, stamp = struct.unpack("=qq", control.recv(16))
            self.assertEqual(stop, 0)
            self.assertGreater(stamp, 0)
        if self.ready:
            self.events.send(b"READY")
        self.send_script()
        return self.child

    def send_script(self):
        for item in self.script.get(self.now, ()):
            self.events.send(item() if callable(item) else item)

    def sleep(self, seconds):
        self.now += round(1000 * seconds)
        self.assertLess(self.now, 3100, "fixture stalled")
        if self.now in self.fifo_script:
            from zone_fixture import verified
            frame = self.fifo_script[self.now]
            os.write(self.writer, (json.dumps(verified(frame) if "state" in frame else frame) + "\n").encode())
        if hasattr(self, "events"):
            self.send_script()

    def supervise(self):
        sup.run(self.binary, self.review, "123456", self.source, True)

    def check_stop(self):
        for control in self.controls:
            last = _read_all(control)[-1]
            self.assertEqual(struct.unpack("=qq", last)[0], 1)
        self.child.wait.assert_called_once_with(timeout=10)
        self.child.kill.assert_not_called()
        self.child.terminate.assert_not_called()

    def runtime_task(self):
        from python.dual_arm import DualArm
        task = DualArm(speed_mm_s=4).carry(dict(case="CARRY", frame="base_link", units="mm",
                                              knots=[[0, [0,0,0]], [8000, [0,0,6]]]))
        task._runtime = Mock()
        task._runtime.command.return_value = "."
        task._review_until_ns = 5000_000_000
        self.stack.enter_context(patch("time.monotonic_ns", side_effect=lambda: self.now*1_000_000))
        return task

    def run_loop(self, task):
        events, self.events = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
        for sock in events,self.events:
            self.stack.enter_context(sock)
            sock.setblocking(False)
        self.events.send(b"READY")
        self.send_script()
        sup._loop(self.child, [], events, self.source, False, None, task._runtime.check,
                  self.now-8 if self.source.zone else None, False, self.write, task)
        self.tty.assert_not_called()
        self.keys.assert_not_called()
        return [chr(sup._EVENT.unpack(w[:160])[1]) for w in _read_all(self.events)]

    def test_service_single_start_then_owner_loss_cancels_without_tty(self):
        task = self.runtime_task()
        self.script = {1000:[lambda:self.display(state=b"READY")],
                       1008:[lambda:self.display(state=b"READY")],
                       1016:[lambda:self.display(state=b"RUNNING")],
                       1024:[lambda:self.display(state=b"BRAKING")],
                       1048:[b"END"]}
        def owner():
            if self.now >= 1016:
                raise RuntimeError("失去作业所有者")
        task._runtime.check.side_effect = owner
        keys = self.run_loop(task)
        self.assertEqual([k for k in keys if k != "."], ["S", "Q"])
        self.assertTrue(task._cancelled)
        self.assertIn("所有者", task._cancel_reason)
        self.assertEqual(task._runtime.publish.call_args.args[0].state, "BRAKING")

    def test_service_owner_loss_on_last_check_consumes_start(self):
        task = self.runtime_task()
        self.script = {1000:[lambda:self.display(state=b"READY")], 1024:[b"END"]}
        task._runtime.check.side_effect = [None,RuntimeError("失联")]
        keys = self.run_loop(task)
        self.assertIn("Q", keys)
        self.assertNotIn("S", keys)

    def test_service_first_zone_sample_cannot_start_motion(self):
        task = self.runtime_task()
        self.fifo("zone")
        self.source.reset(self.now-8)
        self.fifo_script = {1008: dict(seq=1, sample_ms=1006, state=0, near=False)}
        self.script = {1000:[lambda:self.display(state=b"READY")],
                       1008:[lambda:self.display(state=b"READY")],
                       1016:[lambda:self.display(state=b"READY")],
                       1024:[b"END"]}
        self.assertEqual(self.run_loop(task), [".",".","S"])

    def test_service_pause_supersedes_start(self):
        task = self.runtime_task()
        self.script = {1000:[lambda:self.display(state=b"READY")], 1024:[b"END"]}
        task._runtime.command.return_value="SPACE"
        self.assertNotIn("S", self.run_loop(task))

    def test_service_stale_consent_does_not_start(self):
        task = self.runtime_task()
        task._review_until_ns = self.now*1_000_000
        self.script = {1000:[lambda:self.display(state=b"READY")], 1024:[b"END"]}
        keys = self.run_loop(task)
        self.assertIn("Q", keys)
        self.assertNotIn("S", keys)

    def test_service_resume_requires_current_eligibility(self):
        task = self.runtime_task()
        task._runtime.command.return_value = "R"
        def paused(can):
            packet = self.display(state=b"PAUSED")
            return packet[:-sup._GOAL.size]+sup._GOAL.pack(*([0.]*7),2,3,0,0,0,0,can,1,0,0x403)
        self.script = {1000:[lambda:paused(0)], 1008:[lambda:paused(1)], 1016:[b"END"]}
        self.assertEqual(self.run_loop(task), [".","R"])

    def fifo(self, name):
        path = Path(self.stack.enter_context(tempfile.TemporaryDirectory()))/name
        os.mkfifo(path, 0o600)
        self.source = self.stack.enter_context(KeyboardFixture([0, 0, 1], 6, 8000,
                                                          **{name+"_path": path}))
        self.writer = os.open(path, os.O_WRONLY | os.O_NONBLOCK)
        self.stack.callback(os.close, self.writer)

    def test_native_fault_is_not_an_end_or_telemetry_timeout(self):
        self.script = {1000: [self.display], 1008: [b"FAULT"]}
        self.child.wait.return_value = 2
        with self.assertRaisesRegex(sup.ProtocolError, "C[+][+] 已报告会话中止") as result:
            self.supervise()
        self.assertNotIn("遥测超时", str(result.exception))
        self.assertEqual(self.now, 1008)
        self.check_stop()

    def test_zone_gate_before_launch(self):
        self.fifo("zone")
        self.fifo_script = {1008: dict(seq=1, sample_ms=1006, state=1, near=False)}
        with self.assertRaisesRegex(sup.ProtocolError, "禁止启动"):
            self.supervise()
        self.assertFalse(hasattr(self, "events"))

    def test_missing_zone_before_launch(self):
        self.fifo("zone")
        with self.assertRaisesRegex(sup.ProtocolError, "未收到有效区域判定"):
            self.supervise()
        self.assertFalse(hasattr(self, "events"))

    def test_zone_loss_before_ready(self):
        self.ready = False
        self.fifo("zone")
        self.fifo_script = {1008: dict(seq=1, sample_ms=1006, state=0, near=False)}
        with self.assertRaisesRegex(sup.ProtocolError, "断流"):
            self.supervise()
        self.check_stop()
        self.assertFalse(_read_all(self.events))

    def test_no_stale_zone_crosses_handover(self):
        self.ready = False
        self.fifo("zone")
        self.fifo_script = {1008: dict(seq=1, sample_ms=1006, state=0, near=False),
                            1024: dict(seq=2, sample_ms=1021, state=0, near=False),
                            1032: dict(seq=3, sample_ms=1030, state=0, near=True)}
        self.script = {1024: [b"READY", self.display], 1040: [b"END"]}
        sup.run(self.binary, self.review, "123456", self.source, False)
        packets = [sup._EVENT.unpack(b) for b in _read_all(self.events)]
        self.assertEqual(len(packets), 2)
        self.assertEqual(packets[0][2], 0)
        self.assertEqual(packets[1][:6], (1032, ord("."), 3, 1030, 1, .3))

    def test_guarded_session_forwards_original_base_stamp_and_loss(self):
        from chassis import BaseUnavailable
        self.ready = False
        self.fifo("zone")
        self.source.base = Mock()
        def sample():
            if self.now >= 1032:
                raise BaseUnavailable("base_moving","vx=1")
            return 990
        self.source.base.sample_ms.side_effect = sample
        self.fifo_script = {1008: dict(seq=1, sample_ms=1006, state=0, near=False),
                            1024: dict(seq=2, sample_ms=1021, state=0, near=False)}
        self.script = {1024: [b"READY", self.display], 1040: [b"END"]}
        sup.run(self.binary,self.review,"123456",self.source,False)
        packets = _read_all(self.events)
        self.assertEqual([len(p) for p in packets],[168,168])
        self.assertEqual([struct.unpack("=q",p[160:])[0] for p in packets],[990,-1])

    def test_hand_arming_discards_held_press(self):
        self.fifo("hand")
        states = (False, True, True, True, False, True)
        self.fifo_script = {1000+i*8: dict(seq=i, sample_ms=1000+i*8, active=state,
                                           left_mm=[0]*3, right_mm=[1]*3)
                            for i, state in enumerate(states, 1)}
        self.keys.side_effect = [".", ".", ".", "S", ".", ".", "."]
        self.script = {1000: [self.display], 1032: [lambda: self.display(armed=1)], 1056: [b"END"]}
        self.supervise()
        packets = [sup._EVENT.unpack(b) for b in _read_all(self.events)]
        self.assertEqual([p[6] for p in packets if p[8]], [6])
        self.assertEqual([p[6] for p in packets if p[1] == ord("S")], [0])

    def test_ready_latest_snapshot_heartbeat_and_end(self):
        self.ready = False
        self.script = {1008: [b"READY", lambda: self.display(age=1, state=b"READY"), self.display],
                       1016: [lambda: self.display(state=b"RUNNING", scale=.3, consumed=1008, direction=1)],
                       1056: [b"END"]}
        self.keys.side_effect = ["F"] + ["."] * 10
        self.supervise()
        self.tty.assert_called_once_with(0)
        packets = [sup._EVENT.unpack(b) for b in _read_all(self.events)]
        self.assertEqual([p[0] for p in packets], [1008, 1032, 1048])
        self.assertEqual(packets[0], (1008, ord("F"), 0, 0, 0, 0., 1, 1008, 1,
                                      10., 20., 30., 40., 50., 60., 0, 0, 0, 1008, 0x403))
        self.assertEqual([p[-2] for p in packets], [1008, 1016, 1016])
        self.assertEqual(packets[1][1], ord("."))
        for control in self.controls:
            beats = [struct.unpack("=qq", b) for b in _read_all(control)]
            self.assertGreaterEqual(len(beats), 2)
            self.assertTrue(all(stop == 0 for stop, _ in beats))
        self.child.wait.assert_called_once_with(timeout=10)

    def test_resume_needs_fresh_submitted_line(self):
        from types import SimpleNamespace
        line = sup._ResumeLine()
        p = SimpleNamespace(can_resume=False, pause_id=1, segment_id=3, stamp_ms=100, state="PAUSED")
        self.assertEqual(line.read("R", p, 100), ".")
        p.can_resume = True
        self.assertEqual(line.read("ENTER", p, 101), ".")
        for i in range(2,40):
            self.assertEqual(line.read("R", p, 100+i), ".")
        p.can_resume = False
        self.assertEqual(line.read(".", p, 140), ".")
        p.can_resume = True
        self.assertEqual(line.read("ENTER", p, 141), ".")
        self.assertEqual(line.read("R", p, 142), ".")
        self.assertEqual(line.read("ENTER", p, 143), "R")
        self.assertEqual(line.read("ENTER", p, 144), ".")
        self.assertEqual(line.read("R_ENTER", p, 181), ".")
        self.assertEqual(line.read("SPACE", p, 181), "SPACE")

    def test_selected_handshake_rejects_swapped_version_and_reserved_data(self):
        full = self.display()
        with self.assertRaisesRegex(sup.ProtocolError,"长度"):
            sup._display(full[:-8])
        for selected, other in (("left", "right"), ("right", "left")):
            with self.assertRaisesRegex(sup.ProtocolError,"活动侧"):
                sup._display(full, selected)
            tag = struct.pack("=q", sup._tag(selected))
            changed = full[:-8]+tag
            with self.assertRaisesRegex(sup.ProtocolError, "未选侧"):
                sup._display(changed, selected)
            with self.assertRaisesRegex(sup.ProtocolError, "活动侧"):
                sup._display(changed, other)
            with self.assertRaisesRegex(sup.ProtocolError, "未选侧"):
                sup._snapshot(changed, sup._display(full), selected)
            with self.assertRaisesRegex(sup.ProtocolError,"活动侧"):
                sup.run(self.binary, self.review, "123456", self.source, False, side=selected)
        self.assertFalse(hasattr(self,"events"))

    def test_event_layout(self):
        empty = dict(key=".", monitor=None, target=None)
        self.assertEqual(sup._EVENT.unpack(sup._event(100, empty, 93)),
                         (100, ord("."), 0, 0, 0, 0., 0, 0, 0, *(6*[0.]), 0, 0, 0, 93, 0x403))
        for reason, action in (("zone_intrusion", -1), ("zone_unknown", -2), ("zone_invalid", 0)):
            m = dict(seq=7, sample_ms=96, action="PAUSE", scale=0., reason=reason)
            packet = sup._event(100, dict(empty, key="SPACE", monitor=m), 93)
            self.assertEqual(struct.unpack("=qqqqqdqqq6d5q", packet),
                             (100, 32, 7, 96, action, 0., 0, 0, 0, *(6*[0.]), 0, 0, 0, 93, 0x403))
        expired = dict(key=".", monitor=dict(seq=9, sample_ms=10, action="PAUSE",
                                              reason="monitor_loss", scale=0.),
                       target=dict(seq=15, sample_ms=14, expired=True))
        self.assertEqual(sup._EVENT.unpack(sup._event(100, expired, 93)),
                         (100, ord("."), 9, 10, -3, 0., 15, 14, -1, *(6*[0.]), 0, 0, 0, 93, 0x403))

    def test_late_hand_reports_loss_despite_held_press(self):
        self.fifo("hand")
        self.fifo_script = {1008: dict(seq=1, sample_ms=1007, active=True,
                                       left_mm=[0]*3, right_mm=[1]*3),
                            1096: dict(seq=2, sample_ms=1010, active=True,
                                       left_mm=[0]*3, right_mm=[1]*3)}
        self.script = {1000: [self.display], 1064: [self.display], 1104: [b"END"]}
        self.supervise()
        packets = [sup._EVENT.unpack(b) for b in _read_all(self.events)]
        self.assertEqual([p[6:9] for p in packets if p[6]], [(2, 1010, -1)])

    def test_paused_keyboard_feedback_and_quit(self):
        self.keys.side_effect = ["F", "R", "Q"]
        self.script = {1000: [self.display(state=b"PAUSED", reason=b"release_first")],
                       1024: [b"END"]}
        self.supervise()
        lines = "\n".join(c.args[0] for c in self.write.call_args_list)
        for word in ("PAUSED release_first", "按 1", "终端收到 F", "终端收到 R", "终端收到 Q"):
            self.assertIn(word, lines)
        sent = [chr(sup._EVENT.unpack(packet)[1]) for packet in _read_all(self.events)]
        self.assertNotIn("F", sent)
        self.assertEqual(sent[-1], "Q")

    def test_display_backpressure_preserves_control_and_stop(self):
        self.write.return_value = False
        self.script = {1000: [self.display(age=81)], 1024: [self.display],
                       1056: [self.display], 1072: [b"END"]}
        self.keys.side_effect = ["."] * 8 + ["Q"]
        self.supervise()
        self.assertTrue(self.write.called)
        self.assertEqual(sup._EVENT.unpack(_read_all(self.events)[-1])[1], ord("Q"))
        for control in self.controls:
            self.assertGreaterEqual(len(_read_all(control)), 2)

    def test_status_retry_does_not_duplicate_file_event(self):
        attempts = []
        def write(message):
            if "PAUSED press_R" in message:
                attempts.append(message)
                if len(attempts) == 1:
                    return False
            return True
        self.write.side_effect = write
        self.script = {1000: [self.display(state=b"PAUSED", reason=b"press_R")], 1024: [b"END"]}
        with patch("python.runlog._file") as sink:
            self.supervise()
        self.assertEqual(len(attempts), 2)
        self.assertEqual(sum("PAUSED" in c.args[0] for c in sink.put.call_args_list), 1)

    def test_failed_output_still_acks_then_stops_both_on_stale_feedback(self):
        self.write.return_value = False
        self.script = {1000: [self.display]}
        with patch("python.runlog._file.put", side_effect=OSError("disk full")):
            with self.assertRaisesRegex(sup.SafetyStop, "遥测超时") as result:
                self.supervise()
        self.assertIn("帧龄", result.exception.summary)
        self.assertTrue(_read_all(self.events))
        self.check_stop()

    def test_end_batch_keeps_last_warning(self):
        header = self.display(state=b"DONE")[:sup._DISPLAY.size]
        arm = sup._ARM.pack(1000000000, 1, 0, 1, *([0.]*21), 1, 999999999, 1, 0)
        goal = sup._GOAL.pack(*([0.]*7), *([0]*9), 0x403)
        self.script = {1000: [header + arm + arm + goal, b"END"]}
        with patch("python.runlog._console") as terminal:
            self.supervise()
        lines = [c.args[0] for c in terminal.put.call_args_list]
        self.assertEqual(sum("jointVel" in line for line in lines), 2)

    def test_backlog_is_drained_before_newest_snapshot_is_used(self):
        events = Mock()
        events.recv.side_effect = [b"READY", *(self.display(age=k) for k in range(65, -1, -1)),
                                   BlockingIOError(), b"END"]
        events.send.side_effect = len
        sup._loop(self.child, [], events, self.source, True, 0, self.check, None, False, self.write)
        self.keys.assert_called_once()

    def test_display_grace_does_not_extend_motion_lease(self):
        self.script = {1000: [self.display(age=sup.cfg.control_age_ms+1)], 1008: [b"END"]}
        self.keys.return_value="F"
        self.supervise()
        event = sup._EVENT.unpack(_read_all(self.events)[0])
        self.assertEqual(event[1],ord("."))
        self.assertEqual(event[-2],1000-sup.cfg.control_age_ms-1)
        self.assertEqual((event[2],event[6]),(0,0))

    def test_fixed_path_echoes_status_only_after_processing_no_fake_zone(self):
        self.script = {1000: [self.display], 1024: [self.display], 1080: [b"END"]}
        sup.run(self.binary, self.review, "123456", self.source, False)
        packets = [sup._EVENT.unpack(b) for b in _read_all(self.events)]
        self.assertEqual([p[-2] for p in packets], [1000, 1024])
        self.assertTrue(all(p[1] == ord(".") and not p[2] and not p[6] for p in packets))

    def test_stale_snapshot_passes_operator_stop_without_restamping(self):
        self.script = {1000: [self.display(age=sup.cfg.control_age_ms+1)], 1016: [b"END"]}
        self.keys.side_effect = ["SPACE", "Q"]
        self.supervise()
        packets = [sup._EVENT.unpack(b) for b in _read_all(self.events)]
        self.assertEqual([p[1] for p in packets], [32,ord("Q")])
        self.assertEqual([p[-2] for p in packets], [1000-sup.cfg.control_age_ms-1] * 2)

    def test_equal_status_timestamps_stop_both(self):
        self.script = {1000: [self.display, self.display]}
        with self.assertRaisesRegex(sup.ProtocolError, "遥测时间"):
            self.supervise()
        self.keys.assert_not_called()
        self.check_stop()

    def test_stale_snapshot_stops_both(self):
        self.script = {1000: [self.display(age=sup.cfg.telemetry_age_ms + 1)]}
        with self.assertRaisesRegex(sup.ProtocolError, "遥测超时"):
            self.supervise()
        self.check_stop()

    def test_disconnect_before_ready(self):
        self.ready = False
        self.check.side_effect = [None, None, sup.ProtocolError("终端断开")]
        with self.assertRaisesRegex(sup.ProtocolError, "终端断开"):
            self.supervise()
        self.tty.assert_not_called()
        self.keys.assert_not_called()
        self.check_stop()

    def test_interrupt_during_sample(self):
        self.script = {1000: [self.display]}
        self.keys.side_effect = KeyboardInterrupt
        with self.assertRaises(KeyboardInterrupt):
            self.supervise()
        self.check_stop()

    def test_missing_end(self):
        self.script = {1000: [b""]}
        with self.assertRaisesRegex(sup.ProtocolError, "END"):
            self.supervise()
        self.check_stop()

    def test_bad_exit_after_end(self):
        self.script = {1000: [self.display, b"END"]}
        self.child.wait.return_value = 2
        with self.assertRaisesRegex(sup.ProtocolError, "返回码 2"):
            self.supervise()
        self.assertFalse(_read_all(self.events))
        self.assertTrue(all(not _read_all(c) for c in self.controls))

    def records(self, left="peer_lost", right="late_read", **changes):
        self.directory.mkdir(parents=True)
        (self.directory / "track.txt").write_bytes(self.review)
        for side, reason in (("left", left), ("right", right)):
            if reason is None:
                continue
            folder = self.directory / side
            folder.mkdir()
            data = dict(program=self.binary.name, side=side, reason=reason, selection="both",
                        axes="xyz", committed=127, servo_off_rc=-99999, edg_off_rc=0,
                        logout_rc=0, postcheck=0, uncertain=0)
            if side == "right":
                data.update(changes)
            (folder / "summary.txt").write_text("".join(f"{k}={v}\n" for k, v in data.items()))
        return 2

    def test_feedback_timeout_uses_first_seen_and_separates_metrics(self):
        self.script = {1000: [self.display(age=sup.cfg.telemetry_age_ms + 1)]}
        self.child.wait.side_effect = lambda timeout: self.records(
            right="feedback_timeout", feedback_timeout_ms=32, missing_frames=2, reused_slots=3,
            quality="pair_path", quality_state="within", feedback_limit_mm_s=10)
        with self.assertRaises(sup.ProtocolError) as caught:
            self.supervise()
        text = str(caught.exception)
        for field in ("首见时间", "feedback_timeout_ms=32", "missing_frames=2", "reused_slots=3",
                      "quality=pair_path", "quality_state=within", "feedback_limit_mm_s=10"):
            self.assertIn(field, text)
        self.check_stop()

    def test_native_fault_written_during_wait_precedes_peer_and_timeout(self):
        self.script = {1000: [self.display(age=sup.cfg.telemetry_age_ms + 1)]}
        self.child.wait.side_effect = lambda timeout: self.records()
        with self.assertRaises(sup.ProtocolError) as caught:
            self.supervise()
        message = str(caught.exception)
        self.assertLess(message.index("right reason=late_read"), message.index("left reason=peer_lost"))
        self.assertLess(message.index("late_read"), message.index("遥测超时"))
        self.assertIn("committed=127 edg_off_rc=0 servo_off_rc=-99999 logout_rc=0 postcheck=0 uncertain=0",
                      message)
        self.assertIn("停后复核未通过或未执行（旧摘要未区分）", message)
        self.assertIn("send_attempts=未记录 send_rc_zero=未记录", message)
        self.assertIn("failed_read_stage=未记录 failed_polls=未记录 failed_repeats=未记录", message)
        self.assertNotIn("清理未确认", message)
        self.check_stop()

    def test_native_read_failure_and_passed_postcheck_do_not_mask_each_other(self):
        self.script = {1000: [self.display(age=sup.cfg.telemetry_age_ms + 1)]}
        self.child.wait.side_effect = lambda timeout: self.records(
            right="no_fresh_feedback", failed_read_stage="retry_expired",
            failed_polls=9, failed_repeats=7, send_attempts=0, send_rc_zero=0,
            postcheck=1, postcheck_state="passed", postcheck_detail="none")
        with self.assertRaises(sup.ProtocolError) as caught:
            self.supervise()
        message = str(caught.exception)
        self.assertIn("本轮运行失败", message)
        self.assertIn("right reason=no_fresh_feedback", message)
        self.assertIn("send_attempts=0 send_rc_zero=0", message)
        self.assertIn("failed_read_stage=retry_expired failed_polls=9 failed_repeats=7", message)
        self.assertIn("停后复核通过 postcheck_state=passed", message)
        self.assertNotIn("postcheck_detail=none", message)
        self.assertLess(message.index("C++ 读帧故障"), message.index("peer_lost"))
        self.assertLess(message.index("no_fresh_feedback"), message.index("Python 监督端 遥测超时"))
        self.assertIn("本地状态通道", message)
        self.check_stop()

    def test_verified_both_prelogin_failures_report_no_session(self):
        self.ready = False
        self.script = {1000: [b""]}
        def prelogin(timeout):
            self.records(left=None, right=None)
            for side in ("left", "right"):
                p = self.directory / side
                p.mkdir()
                (p / "prelogin.txt").write_text(f"track_shadow {side} python_heartbeat_timeout\n")
            self.child.returncode = 2
            return 2
        self.child.wait.side_effect = prelogin
        with self.assertRaises(sup.PreloginError) as caught:
            self.supervise()
        text = str(caught.exception)
        self.assertIn("未启 EDG", text)
        self.assertIn("left python_heartbeat_timeout", text)
        self.assertNotIn("摘要缺失", text)
        self.check_stop()
        self.assertIsNone(sup._prelogin_failure(self.directory, self.binary, b"wrong review"))
        right = self.directory / "right"
        (right / "summary.txt").write_text("committed=1\n")
        self.assertIsNone(sup._prelogin_failure(self.directory, self.binary, self.review))
        (right / "summary.txt").unlink()
        (right / "prelogin.txt").unlink()
        self.assertIsNone(sup._prelogin_failure(self.directory, self.binary, self.review))

    def test_late_before_read_and_skipped_postcheck(self):
        self.binary = Path("/fixture/track_live")
        self.script = {1000: [b""]}
        self.child.wait.side_effect = lambda timeout: self.records(
            left=None, right="late_read", failed_read_stage="late_before_read",
            failed_polls=0, failed_repeats=0, send_attempts=127, send_rc_zero=127,
            servo_off_rc=0, postcheck_state="skipped", postcheck_detail="interrupted")
        with self.assertRaises(sup.ProtocolError) as caught:
            self.supervise()
        message = str(caught.exception)
        self.assertIn("right reason=late_read", message)
        self.assertIn("failed_read_stage=late_before_read failed_polls=0 failed_repeats=0", message)
        self.assertIn("send_attempts=127 send_rc_zero=127", message)
        self.assertIn("停后复核未执行 postcheck_state=skipped postcheck_detail=interrupted", message)
        self.assertNotIn("遥测超时", message)
        self.check_stop()

    def test_failed_postcheck_preserves_read_reason(self):
        self.records(right="late_read", failed_read_stage="late_stat", failed_polls=4,
                     failed_repeats=3, postcheck_state="failed", postcheck_detail="post_position")
        _, text = sup._arm_detail(self.directory, self.binary.name, "right")
        self.assertIn("right reason=late_read", text)
        self.assertIn("停后复核失败 postcheck_state=failed postcheck_detail=post_position", text)

    @staticmethod
    def reference_sample(number, deltas, mask):
        joint = [math.radians(x) for x in (-75, 121, 105, 30, -47, 65.123456)]
        actual = [q + math.radians(d) for q, d in zip(joint, deltas)]
        return {
            f"ref{number}_actual_rad": " ".join(map(str, actual)),
            f"ref{number}_joint_rad": " ".join(map(str, joint)),
            f"ref{number}_delta_deg": " ".join(str(math.degrees(a-b)) for a, b in zip(actual, joint)),
            f"ref{number}_over_mask": mask,
        }

    def reference_fault(self, **fields):
        self.binary = Path("/fixture/track_live")
        self.records(left=None, right="reference_actual_mismatch", fault_stage="enrollment",
                     committed=0, send_attempts=0, send_rc_zero=0, edg_off_rc=-99999,
                     postcheck_state="skipped", postcheck_detail="no_edg_release",
                     reference_valid=0, **fields)
        _, text = sup._arm_detail(self.directory, self.binary.name, "right")
        self.assertIn("right reason=reference_actual_mismatch", text)
        self.assertIn("send_attempts=0 send_rc_zero=0", text)
        return text

    def test_reference_first_sample_reports_signed_difference_in_degrees(self):
        first = self.reference_sample(1, [0, .001, 0, 0, 0, .512324], 32)
        text = self.reference_fault(ref_limit_deg=.5, **first)
        for value in ("第1次", "J6", "差=+0.512324°", "限值=0.5°"):
            self.assertIn(value, text)
        self.assertRegex(text, r"actual=\+?65\.635780°")
        self.assertRegex(text, r"joint=\+?65\.123456°")
        self.assertNotRegex(text, r"J[1-5]")

    def test_reference_peer_exit_and_tcp_detail(self):
        self.records(left="reference_tcp_mismatch", right="peer_lost", fault_stage="enrollment",
                     committed=0, send_attempts=0, send_rc_zero=0)
        with (self.directory / "left" / "summary.txt").open("a") as f:
            f.write("ref1_tcp_mm=1.12\nref_limit_mm=1\n")
        _, left = sup._arm_detail(self.directory, self.binary.name, "left")
        _, right = sup._arm_detail(self.directory, self.binary.name, "right")
        self.assertIn("1.12 mm", left)
        self.assertIn("对侧进程已断开", right)

    def test_reference_second_sample_identifies_each_exceeded_axis(self):
        first = self.reference_sample(1, [0, .001, 0, 0, 0, 0], 0)
        second = self.reference_sample(2, [-.006789, .001, 0, 0, .011234, 0], 17)
        text = self.reference_fault(ref_limit_deg=.005, **first, **second)
        self.assertIn("第2次", text)
        self.assertRegex(text, r"J1[^\n]*差=-0\.006789°")
        self.assertRegex(text, r"J5[^\n]*差=\+0\.011234°")
        self.assertNotRegex(text, r"J[2346]")

    def test_unknown_reference_samples_never_infer_an_axis(self):
        first = self.reference_sample(1, [0, 0, 0, 0, 0, .012324], 32)
        legacy = dict(reference_rad="0 0 0 0 0 0", actual_rad="0 0 0 0 0 0")
        missing = dict(first, ref_limit_deg=.005)
        del missing["ref1_actual_rad"]
        for label, fields in (
                ("legacy", legacy), ("missing", missing),
                ("short", dict(first, ref_limit_deg=.005, ref1_joint_rad="0 0 0 0 0")),
                ("bad_axis", dict(first, ref_limit_deg=.005, ref1_over_mask=1)),
                ("bad_delta", dict(first, ref_limit_deg=.005, ref1_delta_deg="0 0 0 0 0 .05")),
                ("nonfinite", dict(first, ref_limit_deg=.005, ref1_actual_rad="0 0 0 0 0 nan"))):
            with self.subTest(label=label):
                self.directory = self.directory.with_name(label)
                text = self.reference_fault(**fields)
                self.assertRegex(text, "未记录|无效")
                self.assertNotRegex(text, r"J[1-6]|actual=|joint=|差=[+-]")

    def test_inconsistent_counts_or_postcheck_do_not_imply_success(self):
        self.records(postcheck=0, postcheck_state="passed", send_attempts=2, send_rc_zero=3)
        _, text = sup._arm_detail(self.directory, self.binary.name, "right")
        self.assertIn("计数不一致", text)
        self.assertIn("结果未确认", text)

    def test_diagnostics_show_actual_limits_and_reject_terminal_escapes(self):
        self.records(right="following_error", fault_stage="feedback", match_slot=88,
                     follow_mm=.273, follow_limit_mm=.25, peak_skew_ms=.031, slow_slots=9,
                     settle_mask="\033[31m", disagree_deg="nan")
        _, text = sup._arm_detail(self.directory, self.binary.name, "right")
        for value in ("fault_stage=feedback", "follow_mm=0.273", "follow_limit_mm=0.25",
                      "match_slot=88", "peak_skew_ms=0.031", "slow_slots=9",
                      "settle_mask=无效", "disagree_deg=无效"):
            self.assertIn(value, text)
        self.assertNotIn("\033", text)
        self.assertIn("TCP 位置偏差、连续静止拍数不足", sup._fault_metrics({"settle_mask": "36"}))
        self.assertNotIn("停后复核通过", text)

    def test_first_cause_and_speed_evidence(self):
        for cause, label in (("observed_between_slots", "中间帧在预采出现"),
                             ("source_gap", "均未看到中间帧")):
            self.directory=self.directory.with_name(cause)
            self.records(right="motion_frame_gap", failed_feedback_gap_kind=cause)
            _, text = sup._arm_detail(self.directory, self.binary.name, "right")
            self.assertIn(label, text)
        self.directory=self.directory.with_name("speed")
        self.records(right="tcp_feedback_speed_mm_s", rejected_two_step=1,
                     first_two_step_slot=2528, two_step_count=4)
        _, text = sup._arm_detail(self.directory, self.binary.name, "right")
        for note in ("原始关节速度", "两个相邻目标增量", "first_two_step_slot=2528", "two_step_count=4"):
            self.assertIn(note, text)

    def test_feedback_channels_and_postcheck_are_separate(self):
        text = sup._fault_metrics(dict(ctrl_prev_seq="99", ctrl_seq="101", ctrl_advance="2",
             ctrl_dt_ms="16.038", host_dt_ms="8.007", rejected_speed_mm_s="50.453",
             rejected_position_rate_mm_s="26.006", cross_mm="0.249", post_error_mm="0.396",
             post_nearest_back="2", post_nearest_mm="0.009"))
        for field in ("ctrl_advance=2", "ctrl_dt_ms=16.038", "host_dt_ms=8.007",
                      "rejected_speed_mm_s=50.453", "rejected_position_rate_mm_s=26.006",
                      "cross_mm=0.249", "post_error_mm=0.396", "post_nearest_back=2", "post_nearest_mm=0.009"):
            self.assertIn(field, text)

    def test_failed_teardown_after_end_is_distinct(self):
        self.binary = Path("/fixture/track_live")
        self.script = {1000: [self.display, b"END"]}
        self.child.wait.side_effect = lambda timeout: self.records(
            left=None, right="release_uncertain", uncertain=1, servo_off_rc=0, edg_off_rc=-7)
        with self.assertRaises(sup.ProtocolError) as caught:
            self.supervise()
        message = str(caught.exception)
        self.assertIn("right reason=release_uncertain", message)
        self.assertIn("edg_off_rc=-7", message)
        self.assertIn("清理未确认", message)
        self.assertIn("left 本轮摘要缺失", message)
        self.assertIn("返回码 2", message)
        self.assertTrue(all(not _read_all(c) for c in self.controls))

    def test_user_interrupt_and_teardown_timeout_both_survive(self):
        self.script = {1000: [self.display]}
        self.keys.side_effect = KeyboardInterrupt
        def timeout_after_record(timeout):
            self.records(left="interrupted_stop", right=None)
            raise sup.subprocess.TimeoutExpired("fixture", timeout)
        self.child.wait.side_effect = timeout_after_record
        with self.assertRaises(KeyboardInterrupt) as caught:
            self.supervise()
        message = str(caught.exception)
        for detail in ("主动中断", "清理超时", "left reason=interrupted_stop"):
            self.assertIn(detail, message)
        self.check_stop()

    def test_existing_session_is_never_reused(self):
        self.records(right="old_fault")
        self.script = {1000: [b""]}
        with self.assertRaises(sup.ProtocolError) as caught:
            self.supervise()
        self.assertNotIn("old_fault", str(caught.exception))
        self.assertIn("未引用旧记录", str(caught.exception))
        self.check_stop()

    def test_wrong_review_excludes_both_arms(self):
        self.script = {1000: [b""]}
        def unrelated(timeout):
            self.records(right="unrelated_error")
            (self.directory / "track.txt").write_bytes(b"another run")
            return 2
        self.child.wait.side_effect = unrelated
        with self.assertRaises(sup.ProtocolError) as caught:
            self.supervise()
        self.assertNotIn("unrelated_error", str(caught.exception))
        self.assertIn("无可核验", str(caught.exception))
        self.check_stop()


class KeyTest(unittest.TestCase):
    def test_status_writer_backpressure_does_not_change_stdout_flags(self):
        with ExitStack() as stack:
            stack.enter_context(patch.object(sup.sys, "stdout", Mock(fileno=lambda: 17)))
            opened = stack.enter_context(patch.object(sup.os, "open", return_value=18))
            stack.enter_context(patch.object(sup.os, "isatty", return_value=True))
            stack.enter_context(patch.object(sup.os, "fstat", return_value=os.stat(__file__)))
            closed = stack.enter_context(patch.object(sup.os, "close"))
            emit = stack.enter_context(patch.object(sup.os, "write", side_effect=[BlockingIOError(), 5]))
            with ExitStack() as lease:
                write = sup._status_writer(lease)
                self.assertFalse(write("READY"))
                self.assertTrue(write("IDLE"))
                self.assertTrue(opened.call_args.args[1] & os.O_NONBLOCK)
                emit.assert_called_with(18, b"IDLE\n")
            closed.assert_called_once_with(18)

    def test_discard_pasted_or_unknown_keys_prioritize_pause_and_quit(self):
        with patch.object(sup.os, "read") as read, patch.object(sup.termios, "tcflush"):
            for raw, expected in [(b"FF", "."), (b"x", "."), (b"G", "."), (b"r", "R"),
                                  (b"F B", "SPACE"), (b"3 ", "SLOW_SPACE"), (b"R\n", "R_ENTER"), (b"Q R", "Q"), (b"\x1b[B", ".")]:
                read.return_value = raw
                notify = Mock()
                self.assertEqual(sup._key(0, notify), expected)
                self.assertEqual(notify.called, expected == ".")


if __name__ == "__main__":
    unittest.main()
