"""Exercise the actual ctypes ABI with the contract double only. No SDK or network."""
from contextlib import ExitStack
import ctypes as ct
import math
import os
from pathlib import Path
import subprocess
import sys
import tempfile
from threading import Thread, get_ident
import unittest
from unittest.mock import Mock, patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
import arm
from gripper import Gripper, GripperError


class RpcAdapter(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        tmp = tempfile.TemporaryDirectory()
        cls.addClassCleanup(tmp.cleanup)
        target = Path(tmp.name)/"stub.so"
        subprocess.run([os.environ.get("CXX", "c++"), "-std=c++17", "-O0", "-Wall", "-Wextra",
                        "-Werror", "-DCONTRACT_TEST", "-DARM_RPC_TEST", "-Itests/stub", "-Isrc",
                        "-shared", "-fPIC", "-x", "c++", "-", "-o", str(target)], cwd=ROOT,
                       check=True, text=True, input="""
#include "src/arm_api.cpp"
#include "devices/gripper/pgi.cpp"
extern "C" void fixture(JAKAZuRobot* a,int read,int move,int stop,int busy,int tio,int mode){
    a->status.joint_position[4]=1;
    a->read_rc=read;a->motion_rc=move;a->throw_motion=move==1;a->abort_rc=stop;
    a->enabled=busy;a->tio_rc=tio;a->sim_rc=mode;
}
extern "C" int count(JAKAZuRobot* a){return a->writes*100+a->aborts*10+a->tio_writes;}
""")
        cls.lib = arm._bind(ct.CDLL(str(target)))
        cls.lib.fixture.argtypes = [ct.c_void_p] + [ct.c_int]*6
        cls.lib.fixture.restype = None
        cls.lib.count.argtypes = [ct.c_void_p]
        cls.lib.count.restype = ct.c_int

    def setUp(self):
        self.a = a = arm.Arm("left")
        a.lib, a.connected, a._login_pid = self.lib, True, os.getpid()
        a.handle = ct.c_void_p(self.lib.s5_new())
        self.addCleanup(self.lib.s5_free, a.handle)
        stack = ExitStack()
        self.addCleanup(stack.close)
        stack.enter_context(patch("arm._owner", get_ident()))
        stack.enter_context(patch("arm._unconfirmed", False))
        stack.enter_context(patch("arm._station_fd", return_value=7))
        a._write_guard = Mock()
        self.start = [0, 0, 0, 0, 1, 0]
        self.setup_fixture()

    def setup_fixture(self, read=0, move=0, stop=0, busy=0, tio=0, mode=0):
        self.lib.fixture(self.a.handle, read, move, stop, busy, tio, mode)

    def step(self):
        return self.a.step(1, .1, reviewed=self.start)

    def test_read_failure_never_moves_or_aborts(self):
        self.setup_fixture(read=-71)
        with self.assertRaises(arm.ArmError) as error:
            self.step()
        self.assertEqual((error.exception.stage, error.exception.rc), ("actual", -71))
        self.assertFalse(error.exception.attempted)
        self.assertEqual(self.lib.count(self.a.handle), 0)
        self.setup_fixture(mode=2)
        with self.assertRaisesRegex(arm.ArmError, "mode rc=2"):
            self.step()
        self.assertEqual(self.lib.count(self.a.handle), 0)

    def test_same_error_after_dispatch_preserves_both_codes(self):
        self.setup_fixture(move=-71, stop=-72)
        with self.assertRaises(arm.ArmError) as error:
            self.step()
        e = error.exception
        self.assertEqual((e.stage, e.attempted, e.rc, e.abort_rc), ("joint_move", True, -71, -72))
        self.assertEqual(self.lib.count(self.a.handle), 110)

    def test_exception_during_send_is_uncertain_and_aborted_once(self):
        self.setup_fixture(move=1)
        with self.assertRaises(arm.ArmError) as error:
            self.step()
        self.assertEqual((error.exception.rc, error.exception.abort_rc), (-90001, 0))
        self.assertEqual(self.lib.count(self.a.handle), 110)

    def test_bad_readback_after_send(self):
        self.a.joints = Mock(side_effect=RuntimeError("feedback lost"))
        with self.assertRaisesRegex(arm.ArmError, "feedback lost") as error:
            self.step()
        self.assertEqual((error.exception.stage, error.exception.rc), ("readback", 0))
        self.assertEqual(self.lib.count(self.a.handle), 110)

    def test_only_login_thread_may_write(self):
        failures = []
        def run():
            try:
                self.step()
            except RuntimeError as error:
                failures.append(error)
        thread = Thread(target=run)
        thread.start()
        thread.join()
        self.assertEqual(len(failures), 1)
        self.assertEqual(self.lib.count(self.a.handle), 0)
        self.assertAlmostEqual(self.step()[0], math.radians(.1))
        self.assertEqual(self.lib.count(self.a.handle), 100)

    def test_gripper_no_commands_from_unverified_read(self):
        g = Gripper(self.a)
        self.assertFalse(g.read_feedback()["feedback_verified"])
        with self.assertRaises(RuntimeError):
            g.initialize(unloaded=True)
        self.assertEqual(self.lib.count(self.a.handle), 0)

    def test_gripper_idle_and_serial_failures_are_distinct(self):
        for busy, attempts in ((1, 0), (0, 1)):
            self.setup_fixture(busy=busy, tio=-71)
            g = Gripper(self.a)
            g.read_feedback = Mock(return_value=dict(tio_matches=True, feedback_verified=True,
                fresh=True, sample_age_ms=3, initialized=True, grip_state=1, fault=0))
            with self.assertRaises(GripperError) as error:
                g.set_position(400, unloaded=True, initialized=True)
            self.assertEqual(error.exception.attempted, not busy)
            self.assertEqual(error.exception.rc, -7012 if busy else -71)
            self.assertEqual(self.lib.count(self.a.handle), attempts)
            with self.assertRaises(RuntimeError):
                g.set_position(400, unloaded=True, initialized=True)
            g.close()
            self.assertEqual(self.lib.count(self.a.handle), attempts)


if __name__ == "__main__":
    unittest.main()
