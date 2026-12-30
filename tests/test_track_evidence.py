"""Offline-only fabricated EDG and cabinet rows. No JAKA library."""
from contextlib import redirect_stdout
import csv
import io
import math
from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from python import track_evidence as ev


def write(path, records):
    with path.open("w", newline="") as f:
        out = csv.DictWriter(f, fieldnames=records[0])
        out.writeheader()
        out.writerows(records)


def sample(i):
    # Wrap 255 -> 0 and skip 4 on the final rejected sample.
    final = i == 7
    t, c = (i+final)*8000000, (254+i+final) % 256
    r = dict(slot=i, committed=int(not final), rc_pre=0, rc_stat=0, rc_post=0,
             send_ns=0 if final else i*8000000+7000, rc_send=-99999 if final else 0,
             frame_ns=i*8000000+2000, s=1712345678, s0=1712345678, ns=t, ns0=t, c=c, c0=c,
             follow_valid=int(final), follow_slot=3 if final else "", follow_hard=int(final),
             soft_mm=".102" if final else "", actual_speed_mm_s=0)
    for j in range(1, 7):
        r["q_cmd_rad"+str(j)] = "" if final else math.radians(max(i-1, 0)*.008004*(j==2))
        r["q_rad"+str(j)] = math.radians(.016008*(j == 2) + .02*(j == 2 and final))
        r["dq_rad_s"+str(j)] = math.radians(2.001*(j == 2 and final))
    return r


class TestEvidence(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.run = self.root/"session"
        self.left = self.run/"left"
        self.frames = [sample(i) for i in range(8)]
        self.cab = self.root/"left.csv"
        self.records = [dict(side="left", s=1712345678, ns=i*8000000, c=(254+i) % 256,
                             j2_target_rad=.01, j2_actual_rad=.0101, j2_actual_rad_s=.031)
                        for i in (6, 7, 8)]
        for side in ev.SIDES:
            p = self.run/side
            p.mkdir(parents=True)
            with (p/"summary.txt").open("w") as f:
                f.write(f"side={side}\nprogram=track_live\nreason=motion_frame_gap\nreference_valid=1\n"
                        "reference_rad=0 0 0 0 0 0\nfirst_saved_slot=0\n")
            write(p/"frames.csv", self.frames)

    def test_single_export_requires_original_selection(self):
        (self.run/"right").rename(self.root/"removed")
        with self.assertRaisesRegex(ValueError, "缺失活动侧"):
            ev.recorded_sides(self.run)
        ticket = self.run/"track.txt"
        ticket.write_text("TRACK-4 boot track_live 123456 1 2 left digest Y\n0 0 0 0 0 0\n"
                          "V2 left 4 HOLD 0\n0 0 0 0 0 0\n")
        with (self.left/"summary.txt").open("a") as f:
            f.write("selection=left\nconfig_sha256=digest\nactive_committed=7\n")
        out = self.root/"export"
        with redirect_stdout(io.StringIO()) as text:
            ev.main([str(self.run), "--out", str(out)])
        self.assertNotIn("双臂同拍", text.getvalue())
        self.assertEqual([p.name for p in (out/"session").iterdir()], ["left.csv"])
        ticket.write_text(ticket.read_text().replace("digest","other"))
        with self.assertRaisesRegex(ValueError, "活动侧摘要"):
            ev.recorded_sides(self.run)

    def test_live_capture_clock(self):
        due = ev.PERIOD
        for i, frame in enumerate(self.frames):
            delta = (i % 3-1)*2000
            frame.update(due_ns=due, capture_follow=1, capture_trim_ns=delta)
            due += ev.PERIOD+delta
        write(self.left/"frames.csv", self.frames)
        _, rows, _ = ev.analyze(self.left)
        self.assertEqual(rows[1]["due_ns"], 2*ev.PERIOD-2000)
        self.frames[1]["due_ns"] += 1
        write(self.left/"frames.csv", self.frames)
        with self.assertRaisesRegex(ValueError, "调时量"):
            ev.analyze(self.left)

    def test_double_step_and_gap(self):
        _, data, first = ev.analyze(self.left)
        self.assertEqual(first, 2)
        self.assertEqual(data[2]["seq_step"], 1)
        self.assertIsNone(data[1]["fit_lag3_step1"])
        end = data[-1]
        self.assertNotIn("j2_sent_rad", end)
        self.assertEqual((end["seq_step"], end["ctrl_dt_ms"], end["host_dt_ms"]), (2, 16, 8))
        self.assertAlmostEqual(end["j2_position_rad_s"], math.radians(.02)/.016)
        self.assertEqual((end["fit_lag3_step1"], end["fit_lag3_step2"]), (0, 1))
        self.assertGreater(end["sdk_tcp_mm_s"], 0)
        self.assertAlmostEqual(end["j2_match_error_deg"], .02)
        self.assertAlmostEqual(end["tcp_if_j2_matched_mm"], 0)
        self.assertEqual(end["nearest_saved_slot"], 5)
        self.assertGreater(end["nearest_saved_mm"], 0)
        self.assertEqual((end["follow_hard"], end["soft_mm"]), (1, .102))

    def test_cached_feedback_keeps_real_send_and_prior_measurement(self):
        (self.run/"tracking.ini").write_text("[following]\nfollow_window=2\n")
        for i, r in enumerate(self.frames):
            step = i-int(i >= 2)+int(i >= 5)+int(i == 7)
            r.update(ns=step*ev.PERIOD, ns0=step*ev.PERIOD, c=(254+step)%256, c0=(254+step)%256,
                     feedback_reused=int(i == 2), checked_frames=0 if i == 2 else 2 if i == 5 else 1,
                     feedback_gap_kind={5:"observed_between_slots", 7:"source_gap"}.get(i, "none"),
                     first_seen_ns=self.frames[1]["frame_ns"] if i == 2 else r["frame_ns"],
                     read_last_result="repeat" if i == 2 else "new")
        write(self.left/"frames.csv", self.frames)
        meta, rows, start = ev.analyze(self.left)
        self.assertEqual(start, 2)
        self.assertEqual(rows[2]["valid_sample"], 0)
        self.assertIn("j2_sent_rad", rows[2])
        self.assertNotIn("sdk_tcp_mm_s", rows[2])
        self.assertNotIn("position_rate_mm_s", rows[2])
        self.assertEqual((rows[3]["window_start"], rows[3]["host_dt_ms"], rows[3]["ctrl_dt_ms"]), (0, 16, 8))
        self.assertAlmostEqual(rows[3]["j2_prior_cmd_error_deg"],
                               math.degrees(self.frames[3]["q_rad2"]-self.frames[2]["q_cmd_rad2"]))
        self.assertEqual(rows[5]["feedback_gap_kind"], "observed_between_slots")
        self.assertEqual(rows[7]["feedback_gap_kind"], "source_gap")
        with redirect_stdout(io.StringIO()) as report:
            ev.describe(meta, rows, start)
        self.assertIn("独立快照 7 拍，复用 1 拍，源缺号 1 拍，已观测中间帧 1 拍", report.getvalue())
        self.frames[2]["first_seen_ns"] += 1
        write(self.left/"frames.csv", self.frames)
        with self.assertRaisesRegex(ValueError, "复用快照"):
            ev.analyze(self.left)

    def test_snapshot_jitter_preserves_adjacency(self):
        self.frames[1].update(ns=10_036_211, ns0=10_036_211)
        write(self.left/"frames.csv", self.frames)
        self.assertEqual(ev.analyze(self.left)[1][1]["adjacent"], 0)  # 旧档仍按原规则
        with (self.left/"summary.txt").open("a") as f:
            f.write("feedback_timeout_ms=32\n")
        for r in self.frames:
            r.update(feedback_reused=0, checked_frames=1, feedback_gap_kind="none")
        self.frames[3].update(ns=48_000_001, ns0=48_000_001)
        write(self.left/"frames.csv", self.frames)
        _, rows, _ = ev.analyze(self.left)
        self.assertEqual([r["adjacent"] for r in rows[1:5]], [1, 1, 0, 0])

    def test_cabinet_exact_join_and_csv(self):
        write(self.cab, self.records)
        out = self.root/"result"
        message = io.StringIO()
        with redirect_stdout(message):
            ev.main([str(self.run), "--out", str(out), "--cabinet", str(self.root)])
        self.assertIn("柜端精确匹配 2/8", message.getvalue())
        self.assertIn("缺该侧柜端导出", message.getvalue())
        with (out/"session"/"left.csv").open(encoding="utf-8-sig") as f:
            records = list(csv.DictReader(f))
        self.assertEqual(records[-1]["middle_seq_in_export"], "1")
        self.assertAlmostEqual(float(records[-1]["edg_minus_cab_j2_rad_s"]), math.radians(2.001)-.031)
        self.assertEqual(records[0]["cab_j2_actual_rad"], "")

    def test_cabinet_all_axes(self):
        self.records.insert(0, {**self.records[0], "ns": 40000000, "c": 3})
        for r in self.records:
            for fields in ev.AXES:
                for field in fields:
                    r.setdefault(field, 0)
        self.records[1]["j1_target_rad"] = .008
        self.records[-1]["j5_actual_rad_s"] = -.4
        write(self.cab, self.records)
        _, data, _ = ev.analyze(self.left, ev.cabinet(self.cab, "left"))
        self.assertAlmostEqual(data[-1]["edg_vs_cab_dq_max_deg_s"], math.degrees(.4))
        self.assertGreater(data[-1]["cab_tcp_mm_s"], 0)
        self.assertAlmostEqual(data[-2]["edg_vs_cab_target_rate_max_deg_s"], math.degrees(1))
        self.assertNotIn("edg_vs_cab_target_rate_max_deg_s", data[-1])
        del self.records[0]["j3_actual_rad"]
        write(self.cab, self.records[:1])
        with self.assertRaisesRegex(ValueError, "全六轴"):
            ev.cabinet(self.cab, "left")

    def test_single_j1_and_any_axis(self):
        for j in (1, 5):
            records = [{k.replace("j2_", f"j{j}_"): v for k, v in r.items()} for r in self.records]
            write(self.cab, records)
            meta, data, start = ev.analyze(self.left, ev.cabinet(self.cab, "left"))
            self.assertNotIn("cab_j2_actual_rad", data[-1])
            self.assertNotIn(f"edg_minus_cab_j{j}_target_rate_deg_s", data[-1])
            self.assertAlmostEqual(data[-1][f"edg_minus_cab_j{j}_deg"], math.degrees(-.0101))
            self.assertAlmostEqual(data[-1][f"cab_j{j}_follow_deg"], math.degrees(.0001))
            with redirect_stdout(io.StringIO()) as report:
                ev.describe(meta, data, start)
            self.assertIn(f"J{j} 实际减柜端目标峰值", report.getvalue())
            write(self.cab, [{**records[0], **self.records[0]}])
            with self.assertRaisesRegex(ValueError, "全六轴"):
                ev.cabinet(self.cab, "left")

    def test_consumed_slot_requires_explicit_mapping_to_a_prior_send(self):
        r = self.records[0]  # Feedback at slot 6.
        write(self.cab, [{**r, "consumed_slot": 4}])
        _, rows, _ = ev.analyze(self.left, ev.cabinet(self.cab, "left"))
        self.assertEqual(rows[6]["cab_consumed_lag_slots"], 2)
        self.assertAlmostEqual(rows[6]["cab_j2_target_minus_sent_deg"],
                               math.degrees(.01-self.frames[4]["q_cmd_rad2"]))
        write(self.cab, [{**r, "consumed_slot": ""}])
        _, rows, _ = ev.analyze(self.left, ev.cabinet(self.cab, "left"))
        self.assertNotIn("cab_consumed_slot", rows[6])
        write(self.cab, [{**r, "consumed_slot": 6}])
        with self.assertRaisesRegex(ValueError, "无历史实发记录"):
            ev.analyze(self.left, ev.cabinet(self.cab, "left"))

    def test_window_uses_cabinet_deltas_and_prior_sends(self):
        (self.run/"tracking.ini").write_text("[following]\nfollow_window = 2  # 归档窗口\n")
        for i, r in enumerate(self.frames):
            r["q_rad1"] = math.radians(-.05*i)
            r["dq_rad_s1"] = math.radians(-i)
            if i != 7:
                r["q_cmd_rad1"] = math.radians(-.001*i*i)
            if i == 5:
                r["ns0"] = r["ns"] = 39_000_000
        write(self.left/"frames.csv", self.frames)
        meta, rows, start = ev.analyze(self.left)
        self.assertEqual(rows[2]["window_start"], 0)  # 255 -> 0
        self.assertNotIn("j1_cmd_delta_deg", rows[2])   # No prior send before slot 0.
        at = rows[6]
        self.assertEqual((at["window_start"], at["consistency_joint"]), (4, 1))
        self.assertAlmostEqual(at["j1_cmd_delta_deg"], -.001*(5*5-3*3))
        self.assertAlmostEqual(at["j1_prior_cmd_error_deg"], -.30+.025)
        self.assertAlmostEqual(at["j1_position_delta_deg"], -.1)
        self.assertAlmostEqual(at["j1_integrated_deg"], -4.5*.007-5.5*.009)
        self.assertAlmostEqual(at["j1_consistency_deg"], -.1+4.5*.007+5.5*.009)
        self.assertNotIn("window_start", rows[-1])  # skipped frame
        self.assertEqual(rows[-1]["match_joint"], 1)
        self.assertAlmostEqual(rows[-1]["j1_match_error_deg"], -.35+.009)
        self.assertLess(rows[-1]["tcp_if_j1_matched_mm"], rows[-1]["tcp_if_j2_matched_mm"])
        with redirect_stdout(io.StringIO()) as report:
            ev.describe(meta, rows, start)
        self.assertIn("位置与速度积分差最大在 J1", report.getvalue())
        self.assertIn("最大角差 J1", report.getvalue())

    def test_window_requires_contiguous_feedback_not_contiguous_commands(self):
        (self.run/"tracking.ini").write_text("[following]\nfollow_window=2\n")
        self.frames[2]["feedback_valid"] = 0
        for r in self.frames:
            r.setdefault("feedback_valid", 1)
        self.frames[4]["committed"] = 0
        write(self.left/"frames.csv", self.frames)
        _, rows, _ = ev.analyze(self.left)
        for i in (2, 3, 4):
            self.assertNotIn("window_start", rows[i])
        self.assertIn("window_start", rows[5])
        self.assertNotIn("j1_cmd_delta_deg", rows[5])
        self.frames[6]["ns"] = self.frames[6]["ns0"] = 56_000_000
        write(self.left/"frames.csv", self.frames)
        _, rows, _ = ev.analyze(self.left)
        self.assertNotIn("window_start", rows[6])  # Counter +1 but cabinet time +16 ms.

    def test_pair_requires_reciprocal_keys_and_confirmed_sends(self):
        for side in ev.SIDES:
            offset = 0 if side == "left" else 120
            for i, r in enumerate(self.frames):
                r.update(frame_ns=i*8000000+2000+offset, peer_frame_ns=i*8000000+2120-offset,
                         peer_ctrl_s=r["s"], peer_ctrl_ns=r["ns"], peer_ctrl_c=r["c"])
                if r["committed"]:
                    r["send_ns"] = i*8000000+7000+offset
            write(self.run/side/"frames.csv", self.frames)
        left, right = [ev.analyze(self.run/s)[1] for s in ev.SIDES]
        right[2]["peer_ctrl_c"] += 1
        del left[3]["peer_frame_ns"]
        with redirect_stdout(io.StringIO()) as report:
            ev.compare_pair(left, right)
        self.assertIn("双臂同拍互证 6 拍，互记键冲突 1 拍", report.getvalue())
        self.assertEqual(left[0]["pair_read_skew_ns"], 120)
        self.assertEqual(right[1]["pair_send_skew_ns"], 120)
        self.assertNotIn("pair_send_skew_ns", left[2])
        self.assertNotIn("peer_verified", right[3])
        self.assertNotIn("pair_send_skew_ns", left[-1])

    def test_no_guessing_clock_or_side(self):
        for changes in (dict(ns=48000001), dict(c=5)):
            write(self.cab, [{**self.records[0], **changes}])
            with self.assertRaisesRegex(ValueError, "完全匹配"):
                ev.analyze(self.left, ev.cabinet(self.cab, "left"))
        for rows in (self.records[:1]*2, [{**self.records[0], "side": "right"}],
                     [{**self.records[0], "j2_actual_rad_s": "nan"}]):
            write(self.cab, rows)
            with self.assertRaises(ValueError):
                ev.cabinet(self.cab, "left")

    def test_incomplete_read_and_unconfirmed_send(self):
        self.frames[-1]["rc_stat"] = -1
        write(self.left/"frames.csv", self.frames)
        _, data, _ = ev.analyze(self.left)
        self.assertNotIn("sdk_tcp_mm_s", data[-1])
        self.frames[-2]["rc_send"] = -1
        write(self.left/"frames.csv", self.frames)
        with self.assertRaisesRegex(ValueError, "发令成功"):
            ev.analyze(self.left)

    def test_new_phase_and_projection_fields(self):
        (self.left/"rx.txt").write_text("phase_used=1\nphase_nominal_margin_ns=2550000\n")
        with (self.left/"summary.txt").open("a") as f:
            f.write("discrete_warnings=3\nsoft_warnings=1\nprojected_slots=4\npeak_read_skew_ms=.001\n")
        for r in self.frames:
            r.update(peer_frame_ns=int(r["frame_ns"])+32, self_minus_peer_read_ns=-32,
                     projected_cross_mm=.101 if r["follow_valid"] else "")
        write(self.left/"frames.csv", self.frames)
        meta, data, start = ev.analyze(self.left)
        self.assertEqual(data[-1]["projected_cross_mm"], .101)
        self.assertEqual(data[0]["self_minus_peer_read_ns"], -32)
        with redirect_stdout(io.StringIO()) as report:
            ev.describe(meta, data, start)
        self.assertIn("2.550 ms", report.getvalue())
        self.assertIn("离散 3，实际采用 1", report.getvalue())

    def test_shadow_has_no_sent_commands(self):
        p = self.left/"summary.txt"
        p.write_text(p.read_text().replace("track_live", "track_shadow"))
        _, data, start = ev.analyze(self.left)
        self.assertIsNone(start)
        self.assertNotIn("fit_lag3_step2", data[-1])
        self.assertNotIn("j2_sent_rad", data[2])

    def test_shadow_phase_log(self):
        p = self.left/"summary.txt"
        p.write_text(p.read_text().replace("track_live", "track_shadow"))
        for i, r in enumerate(self.frames):
            r.update(shadow_clock=1, due_ns=10**9+i*7_999_000, wake_late_ns=45000,
                     edge_age_ns=5100000, peer_edge_age_ns=3100000, next_trim_ns=-1000)
        write(self.left/"frames.csv", self.frames)
        with redirect_stdout(io.StringIO()) as report:
            ev.describe(*ev.analyze(self.left))
        self.assertIn("双侧有效 7/7 拍，累计 -0.0070 ms", report.getvalue())
        self.frames[2]["due_ns"] += 1
        write(self.left/"frames.csv", self.frames)
        with self.assertRaisesRegex(ValueError, "调时量"):
            ev.analyze(self.left)


if __name__ == "__main__":
    unittest.main()
