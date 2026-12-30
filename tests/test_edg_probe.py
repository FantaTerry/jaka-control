"""Synthetic CSV and process doubles only. Never load a device SDK."""
import csv
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
from unittest import TestCase, main
from unittest.mock import patch
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from python import edg_probe as probe, jaka_edg as ipc

class Probe(TestCase):
    def setUp(self):
        tmp=TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root=Path(tmp.name)
        for s in probe.SIDES:
            d=self.root/s
            d.mkdir()
            info=dict(result="stopped",reason="capture_complete",side=s,program="edg_probe",
                      committed=3,send_attempts=0,send_rc_zero=0,servo_off_rc=-99999,
                      edg_off_rc=0,logout_rc=0,uncertain=0,postcheck=1,interrupted=0,first_saved_slot=0)
            (d/"summary.txt").write_text("".join(f"{k}={v}\n" for k,v in info.items()))
        (self.root/"network.jsonl").write_text('{"status":"ok","udp_RcvbufErrors":2}\n'*2)
        self.rows=[dict(slot=i,committed=1,due_ns=8000000*(i+1),frame_ns=8000000*(i+1)+50000,
           s0=1,ns0=i*8000000,c0=(255+i)%256,s=1,ns=i*8000000,c=(255+i)%256,
           rc_pre=0,rc_stat=0,rc_post=0,rc_send=-99999,send_ns=0,done_ns=0,
           measured_mm_x=0,measured_mm_y=0,measured_mm_z=.01,repeats=0,read_overrun_ns=0,
           read_last_result="new",read_stage="fresh") for i in range(3)]
        self.write("right")
    def write(self,side):
        with (self.root/side/"frames.csv").open("w") as f:
            out=csv.DictWriter(f,self.rows[0].keys());out.writeheader();out.writerows(self.rows)
    def report(self):
        self.write("left")
        with patch.object(probe,"COUNT",3),patch("builtins.print"):
            return probe.audit(self.root)
    def test_counter_wrap_and_global_history(self):
        r=self.report()
        self.assertTrue(r["pass"])
        self.assertEqual(r["network"]["udp_RcvbufErrors_delta"],0)
    def test_late_and_repeated(self):
        self.rows[-1].update(committed=0,frame_ns=0,read_stage="late_post",read_last_result="repeat")
        r=self.report()
        self.assertFalse(r["pass"])
        self.assertEqual(r["left"]["failure"]["read_last_result"],"repeat")
    def test_no_acceptance_past_2ms(self):
        self.rows[-1]["frame_ns"]=26000001
        self.assertFalse(self.report()["pass"])
    def test_false_zero_send(self):
        self.rows[-1]["send_ns"]=123
        self.assertFalse(self.report()["pass"])
    def test_explicit_and_fixed_command(self):
        with patch.object(probe, "verify_build") as verify, patch.object(ipc, "_capture") as capture:
            for old in (False, True):
                with self.assertRaisesRegex(RuntimeError, "未登记"):
                    probe.observe(authorized=old)
            verify.assert_not_called()
            capture.assert_not_called()

        with patch.object(ipc, "_ROOT", self.root.resolve()), patch("subprocess.Popen") as popen, \
                patch.object(ipc, "_pump"):
            for name in ("edg_probe", "feedback"):
                with self.subTest(name=name), self.assertRaises(ipc.ProtocolError):
                    popen.return_value.wait.return_value = 2
                    ipc._capture(name, "123456", 3)
                cmd = popen.call_args.args[0]
                self.assertEqual(cmd[:4], ["./build/" + name, "both", "hold", "123456"])
                self.assertEqual(cmd[6:], ["41,1640,2,3", "41,1640,2,3"])
                self.assertEqual(tuple(map(int, cmd[4:6])), popen.call_args.kwargs["pass_fds"])

    def test_removed_modes_rejected_before_spawn(self):
        for name in ("review", "run", "plan", "Tuning"):
            self.assertFalse(hasattr(ipc, name))
        with patch("subprocess.Popen") as popen:
            for mode in ("execute", "observe", "simulate", "track_live", "../feedback"):
                with self.subTest(mode=mode), self.assertRaises(ValueError):
                    ipc._capture(mode, "123456", 375)
            for key in ("123", "../123456", "123456/run"):
                with self.subTest(key=key), self.assertRaises(ValueError):
                    ipc._capture("feedback", key, 375)
            popen.assert_not_called()

    def test_capture_requires_two_complete_streams(self):
        def frames(child, channels, streams, *args):
            for side, count in {"left":3, "right":2}.items():
                for i in range(count):
                    packet = ipc._FEEDBACK.pack(i, i+1, *([0.0]*24), 1)
                    streams[side].accept(side, packet)
        with patch.object(ipc, "_ROOT", self.root.resolve()), patch("subprocess.Popen") as popen, \
                patch.object(ipc, "_pump", side_effect=frames):
            popen.return_value.wait.return_value = 0
            with self.assertRaisesRegex(ipc.ProtocolError, "right.*2/3"):
                ipc._capture("feedback", "123456", 3)


if __name__=="__main__":
    main()
