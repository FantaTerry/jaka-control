"""All Linux files and all network observations are synthetic."""
from contextlib import redirect_stderr, redirect_stdout
import io
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from python import edg_counters as counters


SNMP = """Ip: Forwarding DefaultTTL
Ip: 2 64
Udp: NoPorts InErrors InDatagrams OutDatagrams RcvbufErrors SndbufErrors InCsumErrors IgnoredMulti MemErrors
Udp: 1 2 1000 1200 13 14 15 16 17
UdpLite: InDatagrams NoPorts
UdpLite: 0 0
"""
HEADER = "sl local_address rem_address st tx_queue rx_queue tr tm->when retrnsmt uid timeout inode ref pointer drops\n"
UDP = HEADER + """ 1: 00000000:271B 00000000:0000 07 00000010:000001FA 00:00000000 00000000 1000 0 30 2 0 11
 2: 00000000:271A 00000000:0000 07 00000000:00000000 00:00000000 00000000 1000 0 40 2 0 0
 3: 00000000:271B 00000000:0000 07 00000000:00000004 00:00000000 00000000 1000 0 42 2 0 3
 4: 00000000:1001 0100007F:271B 07 00000001:000000FF 00:00000000 00000000 1000 0 56 2 0 99
"""


class CounterTests(unittest.TestCase):
    def files(self, udp=UDP, snmp=SNMP):
        values = {"/sys/class/net/eno1/statistics/" + k: "7\n" for k in counters._NIC}
        values.update({"/proc/net/udp": udp, "/proc/net/snmp": snmp})
        return values

    def test_local_port_columns_queues_and_grouped_inodes(self):
        with patch.object(counters, "_read", side_effect=self.files().__getitem__):
            sample = counters.host_sample()
        self.assertEqual(sample["status"], "ok")
        self.assertLessEqual(sample["monotonic_ns"], sample["end_monotonic_ns"])
        self.assertEqual(sample["eno1_rx_dropped"], 7)
        self.assertEqual(sample["udp_InDatagrams"], 1000)
        self.assertEqual(sample["udp_RcvbufErrors"], 13)
        self.assertEqual(sample["left_port"], 10011)
        self.assertEqual(sample["left_socket_count"], 2)
        self.assertEqual(sample["left_inodes"], "30,42")
        self.assertEqual(sample["left_drops"], 14)
        self.assertEqual(sample["left_rx_queue"], 510)
        self.assertEqual(sample["left_tx_queue"], 16)
        self.assertEqual(sample["right_port"], 10010)
        self.assertEqual(sample["right_socket_count"], 1)
        self.assertEqual(sample["right_drops"], 0)
        self.assertFalse(any(isinstance(v, (dict, list, tuple)) for v in sample.values()))
        json.dumps(sample, allow_nan=False)

    def test_unbound_missing_and_malformed_are_not_zero_drops(self):
        values = self.files(udp=HEADER, snmp="Udp: InErrors\nUdp: 0\n")

        def read(path):
            if path.endswith("rx_errors"):
                raise FileNotFoundError(path)
            return values[path]

        with patch.object(counters, "_read", side_effect=read):
            sample = counters.host_sample()
            self.assertEqual(sample["left_socket_state"], "absent")
            self.assertEqual(sample["left_socket_count"], 0)
            self.assertIsNone(sample["left_drops"])
            self.assertIsNone(sample["eno1_rx_errors"])
            self.assertIsNone(sample["udp_RcvbufErrors"])
            self.assertEqual(sample["udp_InErrors"], 0)
            self.assertEqual(sample["status"], "partial")
            self.assertIn("RcvbufErrors", sample["error"])
            self.assertIn("rx_errors", sample["error"])
            values["/proc/net/udp"] = HEADER + "broken\n"
            values["/proc/net/snmp"] = "Udp: NoPorts InErrors\nUdp: x\n"
            bad = counters.host_sample()
            self.assertEqual(bad["left_socket_state"], "unavailable")
            self.assertIsNone(bad["left_socket_count"])
            self.assertIsNone(bad["udp_InErrors"])
            self.assertIn("/proc/net/udp", bad["error"])
            self.assertIn("/proc/net/snmp", bad["error"])

    def test_worker_keeps_sampling_after_failure(self):
        output, protocol = io.StringIO(), io.StringIO()
        sample = dict(status="ok", monotonic_ns=10)
        with patch.object(counters, "host_sample", side_effect=[sample, OSError("read error"), sample]), \
                patch.object(counters.select, "select", side_effect=[([], [], []), ([1], [], [])]), \
                redirect_stdout(output), redirect_stderr(protocol):
            counters._worker(100)
        rows = [json.loads(line) for line in output.getvalue().splitlines()]
        self.assertEqual([r["phase"] for r in rows], ["start", "sample", "end"])
        self.assertEqual(rows[1]["status"], "error")
        self.assertIn("read error", rows[1]["error"])
        self.assertEqual(json.loads(protocol.getvalue()[1:]), dict(samples=3, partial=1))

    def test_isolated_worker_flushes_only_on_exit_and_preserves_body_error(self):
        # Exercise the actual pipe and child lifetime, replacing host_sample
        # inside the isolated interpreter before the worker starts.
        launch = subprocess.Popen

        def fake_child(argv, **kwargs):
            self.assertEqual(argv[-2:], ["--worker", "100"])
            code = """import os, sys, time
sys.path.insert(0, sys.argv[1])
import edg_counters as c
c.host_sample = lambda: dict(monotonic_ns=time.monotonic_ns(), status="ok", pid=os.getpid())
c._worker(int(sys.argv[2]))
"""
            return launch([*argv[:4], "-c", code, str(Path(counters.__file__).parent), argv[-1]], **kwargs)

        with tempfile.TemporaryDirectory() as d, patch.object(counters.subprocess, "Popen", fake_child):
            dest = Path(d)/"counts.jsonl"
            with self.assertRaisesRegex(RuntimeError, "shadow exit"):
                with counters.capture_counters(dest) as watch:
                    self.assertIsNone(watch.error)
                    self.assertEqual(dest.read_bytes(), b"")
                    raise RuntimeError("shadow exit")
            self.assertIsNone(watch.error)
            rows = [json.loads(line) for line in dest.read_text().splitlines()]
            self.assertEqual(len(rows), watch.samples)
            self.assertEqual((rows[0]["phase"], rows[-1]["phase"]), ("start", "end"))
            self.assertTrue(all(row["pid"] != os.getpid() for row in rows))

    def test_existing_path_and_start_failure_do_not_replace_session_exit(self):
        with tempfile.TemporaryDirectory() as d, \
                patch.object(counters.subprocess, "Popen", side_effect=OSError("cannot launch")) as spawn:
            path = Path(d)/"old.jsonl"
            path.write_text("old data")
            with counters.capture_counters(path) as watch:
                self.assertIn("FileExistsError", watch.error)
            spawn.assert_not_called()
            self.assertEqual(path.read_text(), "old data")
            path = Path(d)/"failed.jsonl"
            with self.assertRaisesRegex(ValueError, "original"):
                with counters.capture_counters(path) as watch:
                    raise ValueError("original")
            self.assertIn("cannot launch", watch.error)
            self.assertEqual(json.loads(path.read_text())["status"], "error")


if __name__ == "__main__":
    unittest.main()
