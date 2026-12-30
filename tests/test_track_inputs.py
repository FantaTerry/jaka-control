"""Only temporary local FIFOs and synthetic timestamps. No workers or SDK."""
import json
import os
from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from keyboard_fixture import KeyboardFixture
from zone_fixture import verified
from python.track_config import cfg


TCP = [[10., 20., 30.], [40., 50., 60.]]


def hand(n, stamp, active=False, offset=0):
    return dict(seq=n, sample_ms=stamp, active=active,
                left_mm=[1, 2+offset, 3], right_mm=[5+offset, 6, 7])


def line(frame):
    if "state" in frame:
        frame = verified(frame)
    return json.dumps(frame).encode() + b"\n"


class InputsTest(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.root = Path(folder.name)

    def source(self, *, hand=False, zone=False, **options):
        paths = {name: self.root/name for name, enabled in (("hand", hand), ("zone", zone))
                 if enabled}
        for path in paths.values():
            os.mkfifo(path, 0o600)
        self.inputs = KeyboardFixture([0, 0, 1], 6, 8000, hand_path=paths.get("hand"),
                                  zone_path=paths.get("zone"), **options)
        self.inputs.__enter__()
        self.addCleanup(self.inputs.__exit__, None, None, None)
        self.writers = {}
        for name, path in paths.items():
            fd = os.open(path, os.O_WRONLY | os.O_NONBLOCK)
            self.writers[name] = fd
            self.addCleanup(os.close, fd)

    def poll(self, now, key=".", state="IDLE", *, stream=True):
        return self.inputs.sample(now, key, TCP, state, stream=stream)

    def test_selected_fifo_rejects_peer_coordinates(self):
        from python.track_inputs import TrackInputs
        for i, side in enumerate(("left","right")):
            path = self.root/side
            os.mkfifo(path, 0o600)
            pos = [None, None]
            pos[i] = TCP[i]
            with TrackInputs(hand_path=path, side=side) as reader, path.open("wb", buffering=0) as pipe:
                reader.reset(100)
                sample = dict(seq=1, sample_ms=101, active=False)
                sample[side+"_mm"] = [0,0,0]
                pipe.write(line(sample))
                target = reader.sample(101,".", pos,"IDLE",stream=True)["target"]
                self.assertEqual(target["xyz"],pos)
                pipe.write(line(hand(2,102)))
                with self.assertRaisesRegex(ValueError, "未选侧"):
                    reader.sample(102,".",pos,"IDLE",stream=True)

    def test_keyboard_without_virtual_monitor_start_stop_and_realign(self):
        self.source()
        first = self.poll(0)
        self.assertIsNone(first["monitor"])
        self.assertEqual(first["target"], dict(seq=1, sample_ms=0, active=False, xyz=TCP))
        self.assertEqual(self.poll(8), dict(key=".", monitor=None, target=None))
        start = self.poll(16, "F")["target"]
        self.assertTrue(start["active"])
        self.assertEqual(start["xyz"], TCP)
        self.assertIsNone(self.poll(24, state="RUNNING")["monitor"])
        mid = self.poll(2016, state="RUNNING")["target"]
        self.assertEqual(mid["xyz"], [[10., 20., 31.5], [40., 50., 61.5]])
        end = self.poll(4016, state="RUNNING")["target"]
        self.assertFalse(end["active"])
        self.assertEqual(end["xyz"][1][2], 63.)
        self.assertTrue(self.poll(4024, "B")["target"]["active"])
        self.poll(4032, state="BRAKING")
        align = self.poll(4040, "T", "PAUSED")["target"]
        self.assertFalse(align["active"])
        self.assertEqual(align["xyz"], TCP)
        self.assertIsNone(self.poll(4048, "R", "PAUSED")["target"])
        self.assertFalse(self.poll(4064)["target"]["active"])

    def test_zone_source_age_and_batched_intrusion(self):
        self.source(zone=True)
        fd = self.writers["zone"]
        self.assertEqual(self.poll(100, "S", stream=False), dict(key=".", monitor=None, target=None))
        clear = dict(sample_ms=101, seq=1, state=0, near=False, edge_m=None, label="空闲", reason="ok")
        os.write(fd, line(clear)[:9])
        self.assertEqual(self.poll(108, "F")["key"], ".")
        os.write(fd, line(clear)[9:])
        result = self.poll(116, "S", stream=False)
        self.assertEqual(result["key"], "S")
        self.assertEqual(result["monitor"], dict(seq=1, sample_ms=101, scale=1.,
                                                 action="ALLOW", reason="zone_clear"))
        self.assertIsNone(self.poll(124, "1")["monitor"])
        self.assertEqual(self.poll(182, "F")["key"], ".")
        os.write(fd, line(dict(clear, seq=2, sample_ms=184, state=1)) +
                 line(dict(clear, seq=3, sample_ms=204)))
        blocked = self.poll(208, "R", "PAUSED")
        self.assertEqual(blocked["key"], ".")
        self.assertEqual(blocked["monitor"]["reason"], "zone_intrusion")
        os.write(fd, line(dict(clear, seq=4, sample_ms=224, state=2)))
        self.assertEqual(self.poll(226, "F")["monitor"]["action"], "PAUSE")
        os.write(fd, line(dict(clear, seq=5, sample_ms=244, near=True)))
        self.assertEqual(self.poll(248)["monitor"]["scale"], .3)

    def test_zone_rejects_restarts_unverified_or_mismatched_frames(self):
        self.source(zone=True)
        fd = self.writers["zone"]
        def offer(n, raw=False, **overrides):
            frame = dict(seq=n, sample_ms=n*10, state=0, near=False)
            if not raw:
                frame = verified(frame)
            frame.update(overrides)
            os.write(fd, json.dumps(frame).encode() + b"\n")
            return self.poll(n*10, "R", "PAUSED", stream=False)

        self.assertEqual(offer(1, raw=True)["monitor"]["action"], "PAUSE")
        self.assertEqual(offer(2)["key"], ".")
        self.assertEqual(offer(3)["monitor"]["action"], "ALLOW")
        bad = [dict(source_id="d"*64), dict(serial="replacement"), dict(height_m=3),
               dict(calibration_sha256="c"*64), dict(quality_ok=False), dict(aligned=False),
               dict(frame_no=[1, 10]), dict(device_us=[99_000, 99_001]),
               dict(received_ms=0), dict(valid_fraction=float("nan")), dict(near_m=.7)]
        for i, changes in enumerate(bad, 4):
            with self.subTest(fields=changes):
                reply = offer(i, **changes)
                self.assertEqual(reply["key"], ".")
                self.assertEqual(reply["monitor"]["reason"], "zone_unknown")
        self.assertEqual(offer(16)["key"], ".")
        self.assertEqual(offer(17, near=True)["key"], ".")

    def test_intrusion_survives_batch_unknown_and_original_age(self):
        self.source(zone=True)
        fd = self.writers["zone"]
        os.write(fd, b"".join(line(dict(seq=i, sample_ms=i*10, state=s, near=False))
                               for i, s in enumerate([1, 2, 0], 1)))
        event = self.poll(90, "R", "PAUSED", stream=False)
        self.assertEqual(event["monitor"]["reason"], "zone_intrusion")
        self.assertEqual(event["monitor"]["sample_ms"], 10)
        os.write(fd, line(dict(seq=4, sample_ms=40, state=0, near=False)))
        self.assertEqual(self.poll(121, stream=False)["monitor"]["reason"], "monitor_loss")

    def test_reconnect_batch_cannot_resume_or_activate(self):
        self.source(hand=True, zone=True)
        h, z = self.writers["hand"], self.writers["zone"]
        os.write(h, line(hand(1, 10)))
        os.write(z, line(dict(seq=1, sample_ms=10, state=0, near=False)))
        self.poll(10)
        # Simulate writer EOF without replacing the actual test descriptors.
        from unittest.mock import patch
        with patch("python.track_inputs.os.read", return_value=b""):
            self.assertEqual(self.poll(12, "R", "PAUSED")["key"], ".")
        os.write(h, line(hand(2, 14, True)) + line(hand(3, 16)))
        os.write(z, line(dict(seq=2, sample_ms=14, state=0, near=False)) +
                 line(dict(seq=3, sample_ms=16, state=0, near=False)))
        result = self.poll(18, "R", "PAUSED")
        self.assertEqual(result["monitor"]["reason"], "monitor_loss")
        self.assertTrue(result["target"]["expired"])
        self.assertEqual(result["key"], ".")

    def test_keyboard_slow_preserves_end_position(self):
        self.source()
        self.poll(0, "F")
        def tick(ms, scale):
            return self.inputs.sample(ms, ".", TCP, "RUNNING", stream=True, scale=scale)["target"]
        self.assertIsNone(tick(8, .5))
        self.assertEqual(tick(24, .5)["sample_ms"], 20)
        half = tick(4000, .5)
        self.assertTrue(half["active"])
        self.assertAlmostEqual(half["xyz"][0][2], 31.5)
        self.assertEqual(tick(4020, 0.)["xyz"], half["xyz"])
        self.assertTrue(tick(6000, 1.)["active"])
        end = tick(6020, 1.)
        self.assertFalse(end["active"])
        self.assertEqual(end["xyz"], [[10., 20., 33.], [40., 50., 63.]])
        with self.assertRaises(ValueError):
            tick(6030, float("nan"))

    def test_keyboard_segment_on_producer_grid(self):
        for distance, leg in ((200, 8800), (200, 10000), (6, 8000)):
            with self.subTest(leg=leg), KeyboardFixture([0, 0, 2], distance, leg) as source:
                pos = TCP
                now = 0
                for key, sign in (("F", 1), ("B", -1)):
                    start = now
                    prev = source.sample(now, key, pos, "IDLE", stream=True,
                                         consumed=now, direction=0)["target"]
                    self.assertTrue(prev["active"])
                    self.assertEqual(prev["xyz"], pos)
                    deliveries = set()
                    received = now
                    while prev["active"]:
                        now += cfg.period_ms
                        self.assertLessEqual(now - start, source.duration + cfg.sample_ms)
                        frame = source.sample(now, ".", pos, "RUNNING", stream=True,
                                              consumed=now-cfg.period_ms, direction=sign)["target"]
                        if frame is None:
                            continue
                        deliveries.add(now - received)
                        received = now
                        self.assertEqual(frame["sample_ms"]-prev["sample_ms"], cfg.sample_ms)
                        for cur, old in zip(frame["xyz"], prev["xyz"]):
                            speed = sign * (cur[2]-old[2]) * 1000 / cfg.sample_ms
                            self.assertGreaterEqual(speed, 0)
                            self.assertLessEqual(speed, 26.0 + 1e-8)
                        prev = frame
                    self.assertEqual(deliveries, {16, 24})
                    self.assertEqual(prev["sample_ms"] - start, source.duration)
                    pos = prev["xyz"]
                    for cur, home in zip(pos, TCP):
                        self.assertAlmostEqual(cur[2]-home[2], distance/2 if sign > 0 else 0.)
                    now += cfg.period_ms

    def test_keyboard_stalled_supervisor_does_not_bank_motion(self):
        with KeyboardFixture([0, 0, 1], 200, 8800) as source:
            source.sample(0, "F", TCP, "IDLE", stream=True, consumed=0, direction=0)

            def tick(now, key="."):
                return source.sample(now, key, TCP, "RUNNING", stream=True,
                                     consumed=now-cfg.period_ms, direction=1)["target"]
            for now in range(8, 1001, 8):
                before = tick(now)
            after = tick(1060)
            self.assertLessEqual(after["xyz"][0][2]-before["xyz"][0][2],
                                 cfg.sample_ms * 26.0 / 1000.)
            self.assertFalse(tick(1080, "SPACE")["active"])
            self.assertEqual(tick(1100)["xyz"], after["xyz"])

    def test_idle_rejection_drops_old_direction_without_queuing(self):
        self.source()
        def sample(now, key, state, consumed, direction=0):
            return self.inputs.sample(now, key, TCP, state, stream=True,
                                      consumed=consumed, direction=direction)
        self.assertTrue(sample(100, "F", "IDLE", 0)["target"]["active"])
        # A second key before the worker reads F must not queue or replace it.
        self.assertEqual(sample(108, "B", "IDLE", 0)["key"], ".")
        self.assertEqual(sample(120, ".", "IDLE", 0)["target"]["xyz"], TCP)
        self.assertEqual(self.inputs.phase_ms, 0)
        self.assertEqual(self.inputs.sign, 1)
        # F was rejected. Its direction can be replaced immediately.
        reverse = sample(128, "B", "IDLE", 100)
        self.assertEqual(reverse["key"], "B")
        self.assertEqual(reverse["target"]["xyz"], TCP)
        self.assertEqual(self.inputs.sign, -1)
        self.assertLess(sample(2128, ".", "RUNNING", 128, -1)["target"]["xyz"][0][2], 30.)
        self.assertEqual(sample(2136, "F", "RUNNING", 128, -1)["key"], ".")
        self.assertFalse(sample(2148, ".", "IDLE", 2128)["target"]["active"])

    def test_expired_sources_do_not_renew_or_clear_in_same_batch(self):
        self.source(hand=True, zone=True)
        h, z = self.writers["hand"], self.writers["zone"]
        clear = dict(state=0, near=False)
        os.write(z, line(dict(clear, seq=1, sample_ms=100)) + line(dict(clear, seq=2, sample_ms=199)))
        os.write(h, line(hand(1, 102, True)) + line(hand(2, 199)))
        expired = self.poll(200, "S")
        self.assertEqual(expired["key"], ".")
        self.assertEqual(expired["monitor"], dict(seq=1, sample_ms=100, action="PAUSE",
                                                  scale=0., reason="monitor_loss"))
        self.assertEqual(expired["target"], dict(seq=1, sample_ms=102, expired=True))
        self.assertEqual(self.poll(208, "R")["key"], ".")
        # The fresh release in the expired batch must not arm a press.
        os.write(z, line(dict(clear, seq=3, sample_ms=210)))
        os.write(h, line(hand(3, 211, True)))
        self.assertIsNone(self.poll(216)["target"])
        os.write(h, line(hand(3, 212)))
        with self.assertRaises(ValueError):
            self.poll(224)

    def test_expired_hand_cancels_anchor_until_new_release(self):
        self.source(hand=True)
        h = self.writers["hand"]
        os.write(h, line(hand(1, 10)))
        self.poll(10)
        os.write(h, line(hand(2, 20, True)))
        self.assertTrue(self.poll(20)["target"]["active"])
        os.write(h, line(hand(3, 30, True, 1)))
        self.assertTrue(self.poll(120, state="RUNNING")["target"]["expired"])
        os.write(h, line(hand(4, 128, True, 10)))
        new = self.poll(128, state="RUNNING")["target"]
        self.assertEqual(new, dict(seq=4, sample_ms=128, expired=True))

    def test_only_physical_edges_and_mapped_deltas(self):
        self.source(hand=True, gain=.5, left_axes=(-2, 1, 3))
        fd = self.writers["hand"]
        self.assertEqual(self.poll(0, "F")["key"], ".")
        self.assertIsNone(self.poll(8, "T", "PAUSED")["target"])
        os.write(fd, line(hand(1, 20, True)))
        self.assertIsNone(self.poll(24)["target"])
        os.write(fd, line(hand(2, 40)))
        self.assertFalse(self.poll(40)["target"]["active"])
        os.write(fd, line(hand(3, 60, True)))
        self.assertEqual(self.poll(61)["target"], dict(seq=3, sample_ms=60, active=True, xyz=TCP))
        os.write(fd, line(hand(4, 80, True, .1)))
        target = self.poll(81, state="RUNNING")["target"]
        self.assertEqual(target["xyz"], [[9.95, 20., 30.], [40.05, 50., 60.]])
        os.write(fd, line(hand(5, 100)) + line(hand(6, 120, True, 20)))
        release = self.poll(121, state="RUNNING")["target"]
        self.assertEqual(release, dict(seq=6, sample_ms=120, expired=True))
        self.assertIsNone(self.poll(210, state="PAUSED")["target"])

    def test_reset_discards_buffer_and_old_activation(self):
        self.source(hand=True, zone=True)
        h, z = self.writers["hand"], self.writers["zone"]
        os.write(h, line(hand(1, 10)))
        os.write(z, line(dict(seq=1, sample_ms=10, state=0, near=False)))
        self.poll(12)
        os.write(h, line(hand(2, 30, True)))
        os.write(z, line(dict(seq=2, sample_ms=30, state=0, near=False)))
        self.inputs.clear(32)
        self.assertEqual(self.poll(33, "S"), dict(key=".", target=None, monitor=None))
        os.write(h, line(hand(3, 31, True)))
        self.assertIsNone(self.poll(36)["target"])
        os.write(h, line(hand(4, 50)))
        os.write(z, line(dict(seq=3, sample_ms=50, state=0, near=False)))
        self.assertFalse(self.poll(51, "T", "PAUSED")["target"]["active"])
        self.poll(70, "R", "PAUSED")
        os.write(h, line(hand(5, 68, True)))
        self.assertIsNone(self.poll(72)["target"])
        os.write(h, line(hand(6, 88, True)))
        self.assertIsNone(self.poll(89)["target"])

    def test_reject_bad_data(self):
        self.source(hand=True)
        fd = self.writers["hand"]
        os.write(fd, line(hand(1, 110)))
        self.poll(111)
        for now, data in enumerate([line(hand(1, 120)), line(hand(2, 110)),
                                    line(hand(2, 220)), line(hand(2, 111, active=1)),
                                    line(hand(2, 180, active=1)),
                                    b'{"seq":2,"seq":3}\n', b"x"*2050], start=200):
            os.write(fd, data)
            with self.assertRaises(ValueError):
                self.poll(now)

    def test_authorization_drops_incomplete_record_and_preserves_sequence(self):
        self.source(zone=True)
        fd = self.writers["zone"]
        sample = dict(seq=4, sample_ms=100, state=0, near=False)
        os.write(fd, line(sample))
        self.poll(101)
        old = line(dict(sample, seq=5, sample_ms=110))
        os.write(fd, old[:12])
        self.poll(115)
        self.inputs.reset(120)
        os.write(fd, old[12:] + line(dict(sample, seq=6, sample_ms=130, near=0)))
        result = self.poll(132, "S", stream=False)
        self.assertEqual(result["monitor"]["reason"], "zone_invalid")
        self.assertEqual(result["key"], ".")
        self.inputs.reset(140)
        os.write(fd, line(dict(sample, seq=6, sample_ms=145)))
        with self.assertRaises(ValueError):
            self.poll(150)

    def test_only_distinct_fifos(self):
        normal = self.root/"normal"
        normal.write_text("{}", encoding="utf-8")
        pipe = self.root/"pipe"
        os.mkfifo(pipe, 0o600)
        link = self.root/"link"
        link.symlink_to(pipe)
        for paths in (dict(hand_path=normal), dict(zone_path=link),
                      dict(hand_path=pipe, zone_path=pipe)):
            with self.assertRaises(ValueError), KeyboardFixture([0, 0, 1], 6, 8000, **paths):
                self.fail("accepted invalid input path")


if __name__ == "__main__":
    unittest.main()
