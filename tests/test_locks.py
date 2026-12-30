"""Linux 本地目录的 flock 检查。只用临时目录，无需 SDK 或设备。"""
from contextlib import ExitStack
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
import os
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import arm


class Paths(unittest.TestCase):
    def test_edg_and_python_agree(self):
        root = Path(__file__).resolve().parents[1]
        self.assertEqual(arm.SITE.as_posix(), "/home/admin/jaka_demo_202701")
        self.assertIn('root[]="' + arm.SITE.as_posix() + '"', (root / "src/site.hpp").read_text(encoding="utf8"))
        source = (root / "src/field_host.inc").read_text(encoding="utf8")
        self.assertIn('lock_device("data",true)', source)
        for path in arm._LEGACY_LOCKS:
            self.assertIn(path.as_posix(), source)


class OrdinarySessions(unittest.TestCase):
    def setUp(self):
        stack = ExitStack()
        self.addCleanup(stack.close)
        root = Path(stack.enter_context(tempfile.TemporaryDirectory()))
        (root/"data").mkdir()
        self.marker = root/"data/.track-owner"
        self.sdk = Mock()
        self.sdk.s5_new.side_effect = [72, 73]
        self.sdk.s5_login.return_value = self.sdk.s5_logout.return_value = 0
        def version(handle, buf):
            buf.value = b"V2.3.2dev_linux"
            return 0
        self.sdk.s5_version.side_effect = version
        stack.enter_context(patch.multiple(arm, ROOT=root, SITE=root, _LEGACY_LOCKS=(),
                            _owner=None, _receipt=None, _unconfirmed=False, _sessions=set(),
                            _locks=stack.enter_context(ExitStack())))
        stack.enter_context(patch("arm.socket.gethostname", return_value="helios-desktop"))
        self.ownership = stack.enter_context(patch("arm._station_fd", return_value=7))
        stack.enter_context(patch("arm.load_library", return_value=self.sdk))
        stack.enter_context(patch("arm._identity"))

    def test_missing_reservation_never_loads_library_or_relogs(self):
        self.ownership.side_effect = RuntimeError("无预约")
        with self.assertRaisesRegex(RuntimeError, "无预约"):
            arm.Arm("left").connect()
        arm.load_library.assert_not_called()
        self.assertFalse(self.marker.exists())
        self.ownership.side_effect = None
        with arm.Arm("left") as left:
            left.mode = lambda: 0
            with self.assertRaisesRegex(RuntimeError, "工位授权"):
                left._call("power_on")
            self.ownership.side_effect = RuntimeError("预约已失效")
            with self.assertRaisesRegex(RuntimeError, "失效"):
                arm.Arm("right").connect()
            with self.assertRaisesRegex(RuntimeError, "失效"):
                left._call("power_on")
        self.sdk.s5_power_on.assert_not_called()
        self.sdk.s5_login.assert_called_once()
        self.sdk.s5_logout.assert_called_once()
        self.assertFalse(self.marker.exists())

    def test_guard_rechecked_after_sdk_read_and_not_inherited(self):
        left = arm.Arm("left")
        with left:
            left._write_guard = Mock()
            def mode():
                left._write_guard.side_effect = RuntimeError("owner_lost")
                return 0
            left.mode = mode
            with self.assertRaisesRegex(RuntimeError, "owner_lost"):
                left._call("enable")
        with left:
            self.assertIsNone(left._write_guard)
            with self.assertRaisesRegex(RuntimeError, "工位授权"):
                left.check_writable()
        self.sdk.s5_enable.assert_not_called()

    def test_release_only_after_last_session(self):
        with arm.Arm("left") as left:
            self.assertFalse(left.released)
            with arm.Arm("right") as right:
                self.assertTrue(self.marker.is_file())
                with self.assertRaises(RuntimeError):
                    arm.Arm("left").connect()
            self.assertTrue(right.released)
            self.assertTrue(self.marker.is_file())
        self.assertTrue(left.released)
        self.assertFalse(self.marker.exists())
        self.assertEqual(self.sdk.s5_logout.call_count, 2)

    def test_dirty_logout_blocks_reentry_and_keeps_both_failures(self):
        self.sdk.s5_logout.side_effect = [-52, 0]
        with arm.Arm("left") as left:
            with self.assertRaisesRegex(RuntimeError, "failed read.*logout rc=-52"):
                with arm.Arm("right") as right:
                    raise RuntimeError("failed read")
            self.assertFalse(right.released)
            with self.assertRaisesRegex(RuntimeError, "禁止继续写入"):
                left.check_writable()
        self.assertTrue(self.marker.is_file())
        with self.assertRaisesRegex(RuntimeError, "交还未核实"):
            arm.Arm("right").connect()
        self.assertEqual(self.sdk.s5_login.call_count, 2)
        self.assertEqual(self.sdk.s5_logout.call_count, 2)
        self.sdk.s5_disable.assert_not_called()
        self.sdk.s5_power_off.assert_not_called()
        self.sdk.s5_abort.assert_not_called()

    def test_controller_identity_failure_no_write(self):
        with patch("arm._identity", side_effect=RuntimeError("identity mismatch")):
            with self.assertRaisesRegex(RuntimeError, "identity mismatch"):
                arm.Arm("left").connect()
        self.sdk.s5_logout.assert_called_once()
        self.sdk.s5_abort.assert_not_called()
        self.assertFalse(self.marker.exists())

    def test_changed_receipt_is_not_removed(self):
        with self.assertRaisesRegex(RuntimeError, "归属不明"):
            with arm.Arm("left") as left:
                self.marker.write_text("different session")
        self.assertFalse(left.released)
        self.assertEqual(self.marker.read_text(), "different session")


@unittest.skipUnless(sys.platform == "linux", "真实 flock 检查由 Jetson 本机编译时运行")
class Locks(unittest.TestCase):
    def setUp(self):
        scratch = tempfile.TemporaryDirectory()
        self.addCleanup(scratch.cleanup)
        self.root = Path(scratch.name)
        self.data = self.root / "data"
        self.data.mkdir()
        self.old = self.root / "prior" / "left.lock"

    def test_independent_and_release(self):
        with ExitStack() as holder:
            arm._lock_devices(holder, self.data, [self.old])
            self.assertFalse(self.old.parent.exists())
            with self.assertRaisesRegex(RuntimeError, "设备锁"), ExitStack() as contender:
                arm._lock_devices(contender, self.data, [])
        with ExitStack() as later:
            arm._lock_devices(later, self.data, [])

    def test_station_fd_and_rpc_lock_are_both_required(self):
        from python import runtime
        token = "b" * 32
        with patch.object(runtime, "DATA", self.data), runtime._lease() as fd, \
                patch.dict(os.environ, JAKA_STATION_FD=str(fd), JAKA_STATION_TOKEN=token):
            runtime._record(fd, token)
            pending = self.data / ".station.pending"
            pending.touch(mode=0o600)
            pending.write_text(token + "\n")
            # 合法子进程可继承工位预约，旧程序仍可抢先占用物理锁。
            command = """
import sys, arm
from pathlib import Path
from python import runtime
runtime.DATA = Path(sys.argv[1])
assert arm._station_fd() == int(sys.argv[2])
from contextlib import ExitStack
with ExitStack() as stack:
    try:
        arm._lock_devices(stack, runtime.DATA, ())
    except RuntimeError as exc:
        assert "设备锁" in str(exc)
        sys.exit(17)
"""
            def child():
                return subprocess.run([sys.executable, "-B", "-c", command, str(self.data), str(fd)],
                                      cwd=Path(__file__).resolve().parents[1], pass_fds=(arm._station_fd(),),
                                      timeout=5).returncode
            self.assertEqual(child(), 0)
            with ExitStack() as old:
                arm._lock_devices(old, self.data, ())
                self.assertEqual(child(), 17)
            with patch.dict(os.environ, JAKA_STATION_TOKEN="d"*32), self.assertRaises(RuntimeError):
                arm._station_fd()
            with (self.data / ".station.lock").open("rb") as other, \
                    patch.dict(os.environ, JAKA_STATION_FD=str(other.fileno())), self.assertRaises(RuntimeError):
                arm._station_fd()
            pending.unlink()
            with self.assertRaises(RuntimeError):
                arm._station_fd()

    def test_old_process_excludes_new(self):
        import fcntl
        self.old.parent.mkdir()
        self.old.write_bytes(b"keep")
        with self.old.open("rb") as f:
            fcntl.flock(f, fcntl.LOCK_EX | fcntl.LOCK_NB)
            with self.assertRaisesRegex(RuntimeError, "left.lock"), ExitStack() as stack:
                arm._lock_devices(stack, self.data, [self.old])
        with ExitStack() as stack:
            arm._lock_devices(stack, self.data, [self.old])
            code = ('import sys,fcntl; f=open(sys.argv[1],"rb")\n'
                    'try: fcntl.flock(f,fcntl.LOCK_EX|fcntl.LOCK_NB)\n'
                    'except BlockingIOError: sys.exit(17)\n')
            rc = subprocess.run([sys.executable, "-I", "-B", "-c", code, str(self.old)]).returncode
            self.assertEqual(rc, 17)
        self.assertEqual(self.old.read_bytes(), b"keep")

    def test_process_exit_never_authorizes_reuse(self):
        marker = self.data / ".track-owner"
        marker.write_text("unconfirmed session\n")
        for _ in range(2):
            with self.assertRaisesRegex(RuntimeError, "交还未核实"), ExitStack() as stack:
                arm._lock_devices(stack, self.data, [])
            self.assertEqual(marker.read_text(), "unconfirmed session\n")
        marker.unlink()
        marker.symlink_to(self.data / "missing")
        with self.assertRaisesRegex(RuntimeError, "交还未核实"), ExitStack() as stack:
            arm._lock_devices(stack, self.data, [])

    def test_missing_local_or_symlink(self):
        with self.assertRaises(RuntimeError), ExitStack() as stack:
            arm._lock_devices(stack, self.root / "missing", [])
        link = self.root / "link"
        link.symlink_to(self.data, target_is_directory=True)
        with self.assertRaises(OSError), ExitStack() as stack:
            arm._lock_devices(stack, link, [])


if __name__ == "__main__":
    unittest.main()
