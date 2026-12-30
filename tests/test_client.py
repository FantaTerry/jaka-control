"""Optional historical simulator. The only executable here is build/simulate."""
from contextlib import ExitStack
from pathlib import Path
import socket
import sys
import subprocess
import threading
import signal
import os
import unittest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from python import jaka_edg as edg

ROOT = Path(__file__).resolve().parents[1]


def _command(side, fds, right_speed=3):
    params = ["41,1640,2,3", f"41,1640,2,{right_speed}"]
    return ["./build/simulate", side, "xyz", "123456",
            *(str(fds.get(s, -1)) for s in edg._SIDES),
            *(params[j] if s in fds else "-" for j, s in enumerate(edg._SIDES))]


def _simulate(side="both", *, right_speed=3, callback=None, done=None):
    if side not in (*edg._SIDES, "both"):
        raise ValueError("invalid selection")
    streams = {s: edg.Stream() for s in edg._SIDES if side in (s, "both")}
    with edg._manual_interrupt() as flag, ExitStack() as stack:
        channels, peers = {}, {}
        for s in streams:
            parent, endpoint = socket.socketpair(socket.AF_UNIX, edg._CHANNEL)
            channels[s] = stack.enter_context(parent)
            peers[s] = stack.enter_context(endpoint)
            edg._control(parent, False)
        fds = {s: sock.fileno() for s, sock in peers.items()}
        child = subprocess.Popen(_command(side, fds, right_speed), cwd=ROOT, env=edg._ENV,
                                 pass_fds=tuple(fds.values()))
        for sock in peers.values():
            sock.close()
        try:
            edg._pump(child, channels, streams, lambda: flag[0] or (done is not None and done.is_set()),
                      callback, edg.time.monotonic() + 15)
        finally:
            for sock in channels.values():
                sock.close()
            status = child.wait(timeout=5)
        if status:
            raise edg.ProtocolError(f"simulator exited with status {status}")
    return streams


class TestClient(unittest.TestCase):
    def test_rejections(self):
        with self.assertRaises(ValueError):
            _simulate('unknown')
        bad=edg._FEEDBACK.pack(0,1,*([0]*23+[float('nan')]),0)
        with self.assertRaises(edg.ProtocolError):
            edg.Stream().accept('right',bad)

        for tag in (-1,1,2):
            invalid=edg._FEEDBACK.pack(0,1,*([0]*23+[1.0]),tag)
            with self.assertRaises(edg.ProtocolError):
                edg.Stream().accept('left',invalid)

    def test_release_and_continue(self):
        done=threading.Event()
        by_side={"left": [], "right": []}
        def accept(f):
            by_side[f.side].append(f)
            if all(v and v[-1].slot>=650 for v in by_side.values()):
                done.set()
        _simulate(callback=accept,done=done)
        for trace in by_side.values():
            hold=[f for f in trace if 500<=f.slot<625]
            self.assertTrue(hold)
            self.assertGreater(abs(hold[0].offset_mm[0]),5)
            for f in hold:
                self.assertTrue(f.holding)
                self.assertEqual(f.speed_mm_s,(0.,0.,0.))
                self.assertEqual(f.offset_mm,hold[0].offset_mm)
            self.assertFalse(trace[-1].holding)
            self.assertLess(abs(trace[-1].offset_mm[0]),abs(hold[0].offset_mm[0]))

    def test_single_sides(self):
        for side in ('left','right'):
            done=threading.Event()
            def accept(f):
                if f.slot>=135:
                    done.set()
            result=_simulate(side,callback=accept,done=done)
            self.assertEqual(set(result),{side})
            last=result[side].last
            self.assertEqual(last.side,side)
            self.assertFalse(last.holding)
            self.assertTrue(last.force_N[0]>0 if side=='left' else last.force_N[0]<0)
            self.assertTrue(last.offset_mm[2]<0)

    def test_both_stop(self):
        done=threading.Event()
        def accept(f):
            if f.side=='right' and f.slot>=155:
                done.set()
        result=_simulate(right_speed=.5,callback=accept,done=done)
        l,r=(result[k].last for k in ('left','right'))
        self.assertEqual(l.slot,r.slot)
        self.assertTrue(l.offset_mm[0]>0>r.offset_mm[0])
        self.assertGreater(abs(l.offset_mm[0]),2*abs(r.offset_mm[0]))

    def test_callback_exception(self):
        def fail(f):
            raise ValueError('callback_failed')
        with self.assertRaisesRegex(ValueError,'callback_failed'):
            _simulate(callback=fail)

    def test_manual_interrupt(self):
        def interrupt():
            os.kill(os.getpid(),signal.SIGINT)
        control=threading.Timer(.25,interrupt)
        control.start()
        try:
            r=_simulate()
            self.assertTrue(all(stream.frames>0 for stream in r.values()))
        finally:
            control.cancel()
            control.join()

    def test_supervisor_and_peer(self):
        for fault in ('disconnect','timeout','bad_params'):
            a,b=socket.socketpair(socket.AF_UNIX,edg._CHANNEL)
            c,d=socket.socketpair(socket.AF_UNIX,edg._CHANNEL)
            with a,b,c,d:
                edg._control(a,False)
                edg._control(c,False)
                cmd=_command("both",dict(left=b.fileno(),right=d.fileno()))
                if fault=='bad_params':
                    cmd[-1]='41,1640,2,30'
                with subprocess.Popen(cmd,pass_fds=(b.fileno(),d.fileno()),cwd=ROOT,
                                      stderr=subprocess.PIPE) as child:
                    b.close();d.close()
                    if fault=='disconnect':
                        a.settimeout(1)
                        self.assertTrue(a.recv(edg._FEEDBACK.size))
                        a.close()
                    try:
                        _,err=child.communicate(timeout=3)
                    except subprocess.TimeoutExpired:
                        a.close();c.close()
                        child.kill()
                        child.wait(timeout=2)
                        raise
                    self.assertNotEqual(child.returncode,0)
                    if fault=='disconnect':
                        self.assertIn(b'peer_',err)
                    if fault=='timeout':
                        self.assertIn(b'heartbeat_timeout',err)
                    if fault=='bad_params':
                        self.assertIn(b'invalid_tuning',err)

if __name__=='__main__':
    unittest.main(verbosity=2)
