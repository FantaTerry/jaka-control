"""普通节卡 SDK 调用。构造不联网，connect 只登录，close 只注销。EDG 在 python/jaka_edg.py。"""
import ctypes as ct
from contextlib import ExitStack, contextmanager
import hashlib
import math
import os
from pathlib import Path
import socket
import threading
import time

ROOT = Path(__file__).resolve().parent
SITE = Path("/home/admin/jaka_demo_202701")
# 历史调试工具曾锁这些对象。只兼容现场现存的锁，不新建、不写入。
_LEGACY = Path("/home/admin/edg_gate_test")
_LEGACY_LOCKS = (_LEGACY / "data", _LEGACY / "field_20261223/live/.power.lock",
                 _LEGACY / "field_20261223/live/left.lock", _LEGACY / "field_20261223/live/right.lock")
CABINETS = {"left": ("192.168.71.37", "08:da:33:a0:00:54"),
            "right": ("192.168.71.36", "08:da:33:a0:00:53")}
FIELDS = "online powered enabled inpos error estop protective limit drag tool_id user_id ft_status ft_error".split()
_sessions = set()
_session_guard = threading.RLock()
_locks = ExitStack()
_owner = None
_receipt = None
_unconfirmed = False


class ArmError(RuntimeError):
    """A failed SDK operation. A write attempt does not establish completion."""
    def __init__(self, message, *, stage, rc, attempted=False, abort_rc=None):
        super().__init__(message)
        self.stage, self.rc = stage, rc
        self.attempted, self.abort_rc = attempted, abort_rc


def _reserve(side):
    with _session_guard:
        _claim(side)


def _station_fd():
    """工位预约与旧物理锁分开验证。子进程须继承同一已锁描述符。"""
    from python.runtime import owner_fd, verify_owner
    fd = owner_fd()
    if fd is None:
        raise RuntimeError("缺少工位预约，请通过本机服务操作")
    verify_owner(fd)
    return fd


def _lock_devices(stack, local, legacy):
    """锁本工程的 data 目录。仅当旧锁已存在时同时锁住它。"""
    import fcntl
    for path in (local, *legacy):
        flags = os.O_RDONLY | os.O_NOFOLLOW | os.O_CLOEXEC | os.O_NONBLOCK
        if path == local:
            flags |= os.O_DIRECTORY
        try:
            fd = os.open(path, flags)
        except FileNotFoundError:
            if path == local:
                raise RuntimeError(f"缺少 {local}，请先运行 bash build.sh") from None
            continue
        stack.callback(os.close, fd)
        try:
            fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            raise RuntimeError(f"检测到在用的设备锁 {path}，请先结束占用程序") from None
        if path == local:
            try:
                os.stat(".track-owner", dir_fd=fd, follow_symlinks=False)
            except FileNotFoundError:
                pass
            else:
                raise RuntimeError("控制权交还未核实，禁止接管，请现场核对两柜状态")


def _claim(side):
    """同一进程可同时连左右柜。与 EDG、底盘点动共用本工程的设备锁。"""
    global _owner, _receipt, _unconfirmed
    if ROOT != SITE or socket.gethostname() != "helios-desktop":
        raise RuntimeError(f"请在 helios-desktop 的 {SITE} 运行")
    if side in _sessions or (_sessions and (_unconfirmed or _owner != threading.get_ident() or "base" in _sessions or side == "base")):
        raise RuntimeError("禁止重复登录或跨线程共用控制柜")
    _station_fd()
    if not _sessions:
        try:
            _lock_devices(_locks, ROOT / "data", _LEGACY_LOCKS)
            if side != "base":
                # The EDG guard checks the same marker even after process death.
                _receipt = f"rpc {os.getpid()} {time.monotonic_ns()}\n"
                with (ROOT / "data/.track-owner").open("x", encoding="ascii") as marker:
                    marker.write(_receipt)
                    marker.flush()
                    os.fsync(marker.fileno())
                _unconfirmed = False
        except BaseException:
            _locks.close()
            raise
    _owner = threading.get_ident()
    _sessions.add(side)


def _release(side, *, confirmed=True):
    global _unconfirmed
    with _session_guard:
        if not confirmed:
            _unconfirmed = True
        _sessions.remove(side)
        if not _sessions:
            try:
                if side != "base" and not _unconfirmed:
                    marker = ROOT / "data/.track-owner"
                    if marker.is_symlink() or marker.read_text(encoding="ascii") != _receipt:
                        raise RuntimeError("普通 SDK 会话归属不明，禁止重新接管")
                    marker.unlink()
            finally:
                _locks.close()


@contextmanager
def reserve_base():
    _reserve("base")
    try:
        yield
    finally:
        _release("base")


def _identity(side):
    ip, mac = CABINETS[side]
    rows = Path("/proc/net/arp").read_text().splitlines()
    if not any(len(r) == 6 and (r[0], r[2], r[3], r[5]) == (ip, "0x2", mac, "eno1")
               for r in map(str.split, rows)):
        raise RuntimeError(f"{side} 控制柜地址、MAC 或网卡与原机不一致")


def load_library():
    """仅加载本地库并声明参数，不创建控制柜连接。"""
    # 单独查一侧也走这里，不依赖是否要求同时检查 system。
    if os.getenv("LD_PRELOAD") or os.getenv("LD_LIBRARY_PATH"):
        raise RuntimeError("运行库环境有覆盖，拒绝加载机械臂库")
    for name, manifest in (("build/libarm_api.so", "build/BIN_SHA256"),
                           ("vendor/lib/libjakaAPI.so", "build/vendor.sha256")):
        path, index = ROOT / name, ROOT / manifest
        if (path.resolve() != path or index.resolve() != index or not path.is_file() or not index.is_file()
                or index.read_bytes() != f"{hashlib.sha256(path.read_bytes()).hexdigest()}  {name}\n".encode()):
            raise RuntimeError(f"机械臂库与清单不符 {name}")
    lib = ct.CDLL(str(ROOT / "build/libarm_api.so"))
    mapped = {Path(row.split(None, 5)[-1]).resolve() for row in Path("/proc/self/maps").read_text().splitlines()
              if "libjakaAPI.so" in row}
    if mapped != {ROOT / "vendor/lib/libjakaAPI.so"}:
        raise RuntimeError(f"节卡库路径错误，请退出加载旧 SDK 的环境。当前 {mapped}")
    return _bind(lib)


def _bind(lib):
    H, I, D = ct.c_void_p, ct.c_int, ct.c_double
    V, P = ct.POINTER(D), ct.POINTER(I)
    lib.s5_new.argtypes, lib.s5_new.restype = (), H
    lib.s5_free.argtypes, lib.s5_free.restype = (H,), None
    signatures = dict(login=[ct.c_char_p], version=[ct.POINTER(ct.c_char)], status=[P],
                      joints=[V], tcp=[V], frame=[I, I, V], payload=[V], wrench=[I, V, P],
                      sensor=[P], mode=[P], fk=[V, V], ik=[V, V, V], idle=[P], step_v2=[I, D, V, P])
    for name in ("logout", "power_on", "enable", "disable", "power_off", "abort", "sensor_on"):
        signatures[name] = []
    for name, args in signatures.items():
        fn = getattr(lib, "s5_" + name)
        fn.argtypes, fn.restype = [H, *args], I
    return lib


def _six(v):
    values = tuple(v)
    if len(values) != 6 or not all(math.isfinite(x) for x in values):
        raise ValueError("需六个有限数值")
    return (ct.c_double * 6)(*values)


class Arm:
    def __init__(self, side):
        self.side = side
        self.ip = CABINETS[side][0]
        self.handle = self.lib = None
        self.connected = self._reserved = False
        self.released = False
        self._login_pid = None
        self._write_guard = None

    def connect(self):
        _reserve(self.side)
        self._write_guard = None
        self._reserved = True
        self.released = False
        self._login_pid = os.getpid()
        try:
            self.lib = load_library()
            self.handle = ct.c_void_p(self.lib.s5_new())
            if not self.handle:
                raise RuntimeError("创建 JAKAZuRobot 失败")
            self._check("login_in", self.lib.s5_login(self.handle, self.ip.encode()))
            self.connected = True
            self._pgi_uncertain = self._pgi_init_attempted = False
            _identity(self.side)
            buf = ct.create_string_buffer(512)
            self._call("version", buf)
            self.version = buf.value.decode(errors="replace")
            if "V2.3.2dev_linux" not in self.version:
                raise RuntimeError(f"SDK 版本不匹配 {self.version}")
            return self
        except BaseException as exc:
            self.__exit__(type(exc), exc, exc.__traceback__)
            raise

    def close(self):
        if not self._reserved:
            return
        if self._login_pid != os.getpid() or _owner != threading.get_ident():
            raise RuntimeError(f"{self.side} 只能在登录线程注销")
        confirmed = False
        try:
            if self.connected:
                self._call("logout")
            confirmed = True
        finally:
            self.connected = False
            try:
                if self.handle:
                    self.lib.s5_free(self.handle)
            finally:
                self.handle = None
                self._reserved = False
                self._write_guard = None
                _release(self.side, confirmed=confirmed)
                self.released = confirmed

    __enter__ = connect

    def __exit__(self, kind, exc, trace):
        try:
            self.close()
        except Exception as cleanup:
            if exc is None:
                raise
            raise RuntimeError(f"{exc}，另有注销失败，交还未核实 {cleanup}") from exc

    def check_connected(self):
        if (not self.connected or not self.handle or _owner != threading.get_ident()
                or self._login_pid != os.getpid()):
            raise RuntimeError(f"{self.side} 未登录或不在登录线程")

    def check_writable(self):
        self.check_connected()
        if _unconfirmed:
            raise RuntimeError("本次登录存在未核实的控制权交还，禁止继续写入")
        _station_fd()
        if self._write_guard is None:
            raise RuntimeError("缺少当前设备动作的工位授权")
        self._write_guard()

    def _check(self, name, rc, *, attempted=False):
        if rc:
            detail = {-90001:"SDK 异常", -90002:"无效句柄", -90003:"增量越界",
                      -90004:"设备非空闲或状态变化", -90005:"起点读数不一致或未停稳",
                      -90006:"触及原工程关节余量或 J5 禁区", -90007:"未确认 REAL"}.get(rc, "")
            raise ArmError(f"{self.side} {self.ip} {name} rc={rc} {detail}", stage=name,
                           rc=rc, attempted=attempted)

    def _call(self, name, *args):
        self.check_connected()
        write = name in ("power_on", "enable", "disable", "power_off", "sensor_on", "abort")
        if write and name != "abort":
            if self.mode() != 0:
                raise RuntimeError(f"{self.side} 未确认 REAL 模式")
            self.check_writable()
        self._check(name, getattr(self.lib, "s5_" + name)(self.handle, *args), attempted=write)

    def mode(self):
        """get_sim_enable 的原始标志。0 为 REAL，SDK 调用失败单独抛出。"""
        flag = ct.c_int(-1)
        self._call("mode", ct.byref(flag))
        return flag.value

    def status(self):
        data = (ct.c_int * len(FIELDS))()
        self._call("status", data)
        return dict(zip(FIELDS, data))

    def _vector(self, name, *args, length=6):
        data = (ct.c_double * length)()
        self._call(name, *args, data)
        if not all(map(math.isfinite, data)):
            raise RuntimeError(f"{self.side} {name} 数据无效")
        return tuple(data)

    def joints(self):
        return self._vector("joints")  # 实际关节角 rad

    def tcp(self):
        return self._vector("tcp")  # 当前用户坐标系下 x,y,z mm 和 rx,ry,rz rad

    def frames(self):
        s = self.status()
        return dict(tool_id=s["tool_id"], tool=self._vector("frame", 1, s["tool_id"]),
                    user_id=s["user_id"], user=self._vector("frame", 0, s["user_id"]),
                    payload_kg_mm=self._vector("payload", length=4))

    def fk(self, q):
        return self._vector("fk", _six(q))

    def ik(self, pose, seed):
        return self._vector("ik", _six(seed), _six(pose))

    def sensor(self):
        data = (ct.c_int * 2)()
        self._call("sensor", data)
        return dict(enabled=data[0], reference={0: "sensor", 1: "tcp"}.get(data[1], data[1]))

    def wrench(self, kind=3):
        """2 原始值，3 去重力与偏置。Fx,Fy,Fz (N), Tx,Ty,Tz (N·m)。"""
        if kind not in (2, 3):
            raise ValueError("kind 仅允许 2 或 3")
        v, state = (ct.c_double * 6)(), (ct.c_int * 2)()
        self._call("wrench", kind, v, state)
        if tuple(state) != (1, 0) or not all(map(math.isfinite, v)):
            raise RuntimeError(f"{self.side} 腕力不可用 status={state[0]} error={state[1]}")
        return tuple(v)

    def _healthy(self):
        s = self.status()
        if s["online"] != 1 or any(s[k] for k in ("error", "estop", "protective", "limit", "drag")):
            raise RuntimeError(f"{self.side} 控制柜状态异常 {s}")
        return s

    def idle(self, *, powered_off=False):
        mask = ct.c_int()
        self._call("idle", ct.byref(mask))
        # 未上电时 inpos 可能无效。仅在再次确认断电且未使能后忽略该位，
        # 其余占用、暂停任务、保护等检查与上电状态相同。
        if powered_off and mask.value & (1 << 4):
            s = self._healthy()
            if (s["powered"], s["enabled"]) != (0, 0):
                raise RuntimeError(f"{self.side} 核对断电空闲时状态改变")
            mask.value &= ~(1 << 4)
        if mask.value:
            labels = ("伺服中","程序非空闲","已加载程序","力控中","未到位","队列非空",
                      "暂停中","限位","急停","碰撞")
            reasons = [key for i,key in enumerate(labels) if mask.value & (1 << i)]
            raise RuntimeError(f"{self.side} 未确认空闲，{reasons}")
        return True

    def power_on(self):
        s = self._healthy()
        if (s["powered"], s["enabled"]) != (0, 0) or not self.idle(powered_off=True):
            raise RuntimeError("未确认当前断电")
        self._call("power_on")

    def enable(self):
        s = self._healthy()
        if (s["powered"], s["enabled"]) != (1, 0) or not self.idle():
            raise RuntimeError("使能前需已上电、未使能、无其他运动任务")
        self._call("enable")

    def disable(self):
        if self._healthy()["enabled"] != 1 or not self.idle():
            raise RuntimeError("未确认已使能且空闲")
        self._call("disable")

    def power_off(self):
        s = self._healthy()
        if (s["powered"], s["enabled"]) != (1, 0) or not self.idle():
            raise RuntimeError("断电前需已上电、已下使能且空闲")
        self._call("power_off")

    def sensor_on(self):
        if self._healthy()["powered"] != 1 or not self.idle() or self.sensor()["enabled"] != 0:
            raise RuntimeError("请确认上电、空闲且腕力传感器尚未启用")
        self._call("sensor_on")

    def abort(self):
        self._call("abort")  # 普通运动中止请求，不能代替现场急停

    def step(self, joint, delta_deg, *, reviewed):
        """单臂空载小步。角度为度，关节编号 1~6。仅已尝试点动才请求中止。"""
        if type(joint) is not int or not 1 <= joint <= 6 or not 0.05 <= abs(delta_deg) <= 0.5:
            raise ValueError("单关节调试仅允许 J1~J6，角度绝对值 0.05~0.5 度")
        s = self._healthy()
        if (s["enabled"], s["powered"], s["inpos"]) != (1, 1, 1) or not self.idle():
            raise RuntimeError("机械臂未就绪或被占用")
        before = _six(reviewed)
        q = list(before)
        delta = math.radians(delta_deg)
        q[joint-1] += delta
        self.check_writable()
        evidence = (ct.c_int * 2)()
        stages = ("arguments", "mode", "idle", "actual", "joint", "status", "reference", "joint_move")
        rc = None
        stage = "joint_move"
        try:
            rc = self.lib.s5_step_v2(self.handle, joint-1, delta, before, evidence)
            stage = stages[evidence[0]]
            self._check(stage, rc, attempted=bool(evidence[1]))
            if not evidence[1]:
                raise RuntimeError("缺少点动尝试记录")
            stage = "readback"
            end = time.monotonic() + 4
            while time.monotonic() < end:
                time.sleep(0.05)
                s = self._healthy()
                if (s["enabled"], s["powered"]) != (1, 1):
                    raise RuntimeError("运动中使能或电源状态变化")
                actual = self.joints()
                if s["inpos"] == 1 and max(abs(a-b) for a,b in zip(q,actual)) < math.radians(0.02) and self.idle():
                    return actual
            raise TimeoutError("未确认到位，请现场检查")
        except BaseException as exc:
            if not evidence[1]:
                raise
            abort_rc = 0
            try:
                self.abort()
            except Exception as failure:
                abort_rc = getattr(failure, "rc", None)
            if not isinstance(exc, Exception):
                raise
            raise ArmError(f"{self.side} 点动已尝试，阶段 {stage}，joint_move rc={rc}，"
                           f"abort rc={abort_rc}，请核实实际停止状态。{exc}",
                           stage=stage, rc=rc, attempted=True, abort_rc=abort_rc) from exc
