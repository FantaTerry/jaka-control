"""Standard Robots 底盘。读取不切模式，显式 stop 才能请求停车。

随附 SRP 1.4.1 返回的 SystemState 没有速度采样时间。请求号、推送次数和
接收时间均不能证明反馈未冻结。未核定源时钟与独立失令停车前拒绝静止
授权和点动，保留读取原始值、显式停车及预约的通路。
"""
from concurrent.futures import Future, TimeoutError as FutureTimeout
from contextlib import contextmanager
import hashlib
from importlib.util import find_spec
import os
from pathlib import Path
import sys
import threading
import time

# 沿用原始请求时效预算和停车总等待预算。均不是经实测的物理停车时限。
BASE_MAX_AGE_MS = 300
_STOP_S = .5
_READ_S = 3.0  # SDK 单次同步调用的默认超时，限制自检/预约首次等待的总时长。
_BASE_LOCK = Path(__file__).resolve().parent / "data" / ".base-stationary"


def _ms():
    return time.monotonic_ns() // 1_000_000


class BaseUnavailable(RuntimeError):
    def __init__(self, reason, detail):
        self.reason = reason
        super().__init__(detail)


@contextmanager
def _base_lock(*, stopping=False):
    # 停车独立于运动预约。重复的停车写也不得排队或与未返回的 SDK 调用重叠。
    import fcntl
    path = _BASE_LOCK.with_name(".base-stop") if stopping else _BASE_LOCK
    fd = os.open(path, os.O_RDONLY | os.O_CREAT | os.O_NOFOLLOW | os.O_CLOEXEC | os.O_NONBLOCK, 0o600)
    try:
        try:
            fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            if stopping:
                raise RuntimeError("BUSY 底盘已有待确认停车请求") from None
            raise RuntimeError("BUSY 底盘已有运动或静止预约") from None
        yield
    finally:
        os.close(fd)


def _bounded(action, timeout, failure):
    """只等待有限时间，超时不意味着同步 SDK 调用已取消。"""
    done = Future()

    def worker():
        try:
            done.set_result(action())
        except Exception as exc:
            done.set_exception(exc)

    threading.Thread(target=worker, daemon=True).start()
    try:
        return done.result(timeout)
    except FutureTimeout as exc:
        raise TimeoutError(failure) from exc


def read_base():
    """只读一次。超时、断连、依赖错误及缺失样本均不能用缓存填补。"""
    def read():
        with Chassis() as base:
            facts = base.state()
        if _ms() - facts["request_ms"] >= BASE_MAX_AGE_MS:
            raise BaseUnavailable("base_stale", "底盘响应在断开连接期间已过期")
        return facts

    return _bounded(read, _READ_S, "底盘只读检查超时")


class _Reservation:
    """只有专用读取线程可以调用底盘 SDK。监督端每拍只看最近证据。"""
    def __init__(self):
        self._first = threading.Event()
        self._closing = threading.Event()
        self._last = self._fault = None

    def _lost(self, reason, detail):
        # 本次预约一旦撤销，不能因后来读到零速或线程恢复而复活。
        if self._fault is None:
            self._fault = (reason, detail)
        self._first.set()
        raise BaseUnavailable(*self._fault)

    def _accept(self, facts):
        prior, now = self._last, _ms()
        v = facts["vx_mm_s"], facts["vy_mm_s"], facts["w_mrad_s"]
        if any(type(value) is not int for value in v):
            self._lost("base_unknown", "底盘速度字段无效")
        if any(v):
            self._lost("base_moving", f"底盘移动 vx,vy={v[:2]} mm/s w={v[2]} mrad/s")
        stamp = facts["sample_ms"]
        if (facts["ready_stationary"] is not True or facts["stationary"] is not True
                or type(stamp) is not int or not facts["source"] or facts["operation"] != "OPERATION_AUTO"
                or (prior and prior["source"] != facts["source"])):
            self._lost("base_unknown", facts.get("reason") or "底盘静止来源或状态未核实")
        if (not 0 < stamp <= now or now - stamp >= BASE_MAX_AGE_MS
                or prior and (stamp <= prior["sample_ms"] or now-prior["sample_ms"] >= BASE_MAX_AGE_MS)):
            self._lost("base_stale", "底盘速度反馈超时、冻结或时钟异常")
        self._last = facts.copy()

    def _watch(self):
        try:
            with Chassis() as base:
                while not self._closing.is_set():
                    self._accept(base.state())
                    self._first.set()
                    if self._closing.wait(BASE_MAX_AGE_MS / 3000):
                        break
        except Exception as exc:
            if self._fault is None:
                self._fault = (getattr(exc, "reason", "base_unknown"), f"底盘预约读取失败，{exc}")
        finally:
            self._first.set()

    def sample_ms(self):
        """返回可信源的原始单调时刻，绝不按读取或转发时间续期。"""
        last = self._last
        if self._fault:
            raise BaseUnavailable(*self._fault)
        if last is None or self._closing.is_set():
            self._lost("base_unknown", "未持有有效底盘静止预约")
        age = _ms() - last["sample_ms"]
        if not 0 <= age < BASE_MAX_AGE_MS:
            self._lost("base_stale", f"底盘速度反馈年龄 {age} ms，须小于 {BASE_MAX_AGE_MS} ms")
        return last["sample_ms"]

    def state(self):
        self.sample_ms()
        last = self._last
        return dict(last, age_ms=_ms()-last["sample_ms"])


def verify_stationary(facts):
    """Apply the motion reservation's checks to one self-check sample."""
    _Reservation()._accept(facts)


@contextmanager
def reserve_stationary():
    """从任务前查到所有执行端交还均持有，点动冲突立即拒绝。"""
    from arm import _station_fd
    _station_fd()
    with _base_lock():
        guard = _Reservation()
        worker = threading.Thread(target=guard._watch, daemon=True)
        worker.start()
        try:
            if not guard._first.wait(_READ_S):
                guard._lost("base_stale", "底盘预约首次反馈超时")
            guard.sample_ms()
            yield guard
        finally:
            guard._closing.set()
            worker.join(BASE_MAX_AGE_MS / 1000)


_SITE = Path(__file__).resolve().parent / "build/chassis_site"


def dependency_manifest():
    """两个原始 wheel 展开后的固定清单。仅在构建、验包或实际使用底盘时检查。"""
    files = []
    for path in sorted(_SITE.rglob("*"), key=lambda p: p.as_posix()):
        if path.is_symlink() or path.resolve() != path:
            raise RuntimeError(f"底盘依赖路径异常 {path}")
        if not path.is_dir():
            if not path.is_file():
                raise RuntimeError(f"非普通底盘依赖 {path}")
            files.append(f"{hashlib.sha256(path.read_bytes()).hexdigest()}  build/chassis_site/{path.relative_to(_SITE)}\n")
    manifest = "".join(files).encode("utf-8")
    # sros_sdk_py 1.4.1 + protobuf 7.36.2 cp310-abi3 aarch64，含包元数据和许可证。
    if hashlib.sha256(manifest).hexdigest() != "ca935955e9fe5ec3008071d63a020e77f0a5dac71fb4e9699eec67d4fa24ce1b":
        raise RuntimeError("底盘依赖缺失、文件多余或版本不符，请在干净构建目录重新构建")
    return manifest


def _load_sdk():
    # 只在连接请求中导入。禁止用当前进程或系统的同名包补齐缺失文件。
    dependency_manifest()
    sys.path.insert(0, str(_SITE))
    try:
        for name, module in tuple(sys.modules.items()):
            if name.split(".")[0] in ("sros_sdk_py", "google") and name.startswith(
                    ("sros_sdk_py", "google.protobuf", "google._upb")):
                origin = getattr(module, "__file__", None)
                if origin and not Path(origin).resolve().is_relative_to(_SITE):
                    raise RuntimeError(f"底盘依赖已经从其他位置加载 {name} {origin}")
        if find_spec("google").origin is not None:
            raise RuntimeError("当前环境存在冲突的 google 包")
        for name in ("google.protobuf", "sros_sdk_py"):
            spec = find_spec(name)
            if not spec or spec.origin != str(_SITE / name.replace(".", "/") / "__init__.py"):
                raise RuntimeError(f"底盘依赖来源不符 {name}")
        from google import protobuf
        if protobuf.__version__ != "7.36.2":
            raise RuntimeError(f"当前进程已加载 protobuf {protobuf.__version__}，请使用随包的 7.36.2")
        from sros_sdk_py import SrpClient, SrpConnectionConfig
    except (ImportError, OSError, AttributeError, ValueError) as exc:
        raise RuntimeError(f"底盘依赖加载失败，请使用独立的工位 Python 进程重试，{exc}") from exc
    finally:
        sys.path.remove(str(_SITE))
    return SrpClient, SrpConnectionConfig


def _readiness(s):
    """主动查询可以发现障碍，但 SystemState 不能提供可信速度采样时刻。"""
    m = s.mc_state
    if m.v_x or m.v_y or m.w:
        return False, False, f"底盘速度 ({m.v_x}, {m.v_y}) mm/s，角速度 {m.w} mrad/s"
    if not (s.operation_state and s.sys_state and s.emergency_state and m.state):
        return None, None, "底盘系统、模式、急停或运动状态缺失"
    task, action, mission = s.movement_state, s.action_state, s.running_mission
    if (task.state not in (task.MT_NA, task.MT_FINISHED)
            or action.state not in (action.AT_ZERO, action.AT_FINISHED)
            or mission.state not in (mission.MISSION_STATUS_NA, mission.MISSION_STATUS_FINISHED)):
        return None, False, "有待处理或未结束的底盘任务"
    if (s.sys_state != s.SYS_STATE_IDLE or s.emergency_state != s.STATE_EMERGENCY_NONE
            or s.oba_enable_state != s.OBA_ENABLED or s.fault_codes or s.faults
            or s.is_factory_mode or s.is_poweroff_mode or s.fleet_mode != s.FLEET_MODE_OFFLINE
            or s.load_state == s.LOAD_FULL or s.multi_load_state
            or s.control_mutex_lock_state != s.UNLOCKED or s.operation_state != s.OPERATION_AUTO
            or m.state != m.MC_IDLE or s.new_movement_task_state != s.NEW_MOVEMENT_TASK_STATE_READY):
        return None, False, "底盘非自动单机空闲，或保护、占用、载荷条件不满足"
    return None, None, "速度回读为零，SRP 缺少速度采样时刻，不能证明静止"


class Chassis:
    def __init__(self, ip="192.168.71.50", username="", passwd=""):
        self.ip, self.username, self.passwd = ip, username, passwd
        self._client = None

    def connect(self):
        if self._client is not None:
            raise RuntimeError("底盘已连接")
        SrpClient, SrpConnectionConfig = _load_sdk()
        config = SrpConnectionConfig(ip=self.ip)
        if self.username:
            config.username = self.username
        if self.passwd:
            config.passwd = self.passwd
        self._client = SrpClient()
        try:
            self._client.disable_reconnect()
            if not self._client.connect(config):
                raise ConnectionError(f"底盘连接失败：{self.ip}")
        except BaseException:
            self.close()
            raise
        return self

    __enter__ = connect

    def __exit__(self, *exc):
        self.close()

    def close(self):
        if self._client is not None:
            client, self._client = self._client, None
            client.disconnect()

    def _read(self):
        client = self._client
        if client is None or not client.is_connected():
            raise ConnectionError("底盘未连接")
        # SDK 1.4.1 请求失败会返回 None，不能用上次缓存填补。
        s = client.fetch_system_state()
        if s is None or client is not self._client or not client.is_connected():
            raise ConnectionError("未收到本次底盘状态")
        return s

    def state(self):
        """本次 SRP 响应。姿态仅在 LOCATION_STATE_RUNNING 下提供。"""
        request = _ms()
        s = self._read()
        now = _ms()
        if not 0 <= now - request < BASE_MAX_AGE_MS:
            raise BaseUnavailable("base_stale", f"底盘状态响应耗时 {now - request} ms")
        m, p = s.mc_state, s.location_pose
        stationary, ready, reason = _readiness(s)
        return dict(source=f"SRP {self.ip}", request_ms=request, response_age_ms=now-request,
                    sample_ms=None, age_ms=None, stationary=stationary, ready_stationary=ready,
                    reason=reason, system=s.SysState.Name(s.sys_state), operation=s.OperationState.Name(s.operation_state),
                    emergency=s.EmergencyState.Name(s.emergency_state), oba=s.ObaEnableState.Name(s.oba_enable_state),
                    manual_oba=s.manual_control_oba_state, fleet=s.FleetMode.Name(s.fleet_mode),
                    lock=s.ControlMutexLockState.Name(s.control_mutex_lock_state),
                    ready=s.NewMovementTaskState.Name(s.new_movement_task_state),
                    movement=s.movement_state.TaskState.Name(s.movement_state.state),
                    action=s.action_state.TaskState.Name(s.action_state.state),
                    mission=s.running_mission.MissionStatus.Name(s.running_mission.state),
                    load=s.LoadState.Name(s.load_state), multi_load=s.multi_load_state,
                    faults=[str(f) for f in s.faults] + list(s.fault_codes),
                    motion=m.MCState.Name(m.state), vx_mm_s=m.v_x, vy_mm_s=m.v_y, w_mrad_s=m.w,
                    location=s.LocationState.Name(s.location_state),
                    pose_mm_mrad=[p.x, p.y, p.yaw] if s.location_state == s.LOCATION_STATE_RUNNING else None)

    def stop(self):
        """遥控零速失败可能进一步请求软件急停。超时不得假设已停车，不切模式。"""
        client = self._client
        end = time.monotonic() + _STOP_S

        def request():
            state = self.state()
            if state["operation"] != "OPERATION_MANUAL":
                if state["stationary"] is True:
                    return
                raise RuntimeError("未证实遥控模式或已停稳，无法遥控停车")
            # 保留原有的停车失败兜底，丢失连接或同步调用超时后绝不重登重发。
            for attempt in range(5):
                if client is not self._client or time.monotonic() >= end:
                    raise TimeoutError("底盘会话已变或停车超时")
                try:
                    client.set_remote_control_speed(0, 0, 0)
                    after = self.state()
                except Exception:
                    break
                if after["operation"] != "OPERATION_MANUAL":
                    raise RuntimeError("底盘遥控模式已变")
                if after["stationary"] is True and time.monotonic() < end:
                    return
                if after["stationary"] is None:
                    raise RuntimeError("底盘已回报零速，缺少采样时间")
                if attempt < 4:
                    time.sleep(.1)
            if client is not self._client or time.monotonic() >= end:
                raise TimeoutError("底盘会话已变或停车超时")
            client.emergency_stop()
            raise RuntimeError("已请求底盘软件急停，结果未知")

        def stop_once():
            # 调用者超时退出后，锁仍随实际 SDK 调用保留到返回。
            with _base_lock(stopping=True):
                request()

        try:
            _bounded(stop_once, _STOP_S, "停车同步调用超时")
        except Exception as exc:
            raise RuntimeError(f"{exc}，停车未确认，立即现场急停并核验") from exc

    def jog(self, vx_mm_s, w_mrad_s, duration_ms, *, watchdog_confirmed=False,
            unloaded_confirmed=False, permit=None):
        """保留既有参数以明确拒绝旧代码。现场声明不能证明独立失令停车。"""
        if (any(type(x) is not int for x in (vx_mm_s, w_mrad_s, duration_ms))
                or bool(vx_mm_s) == bool(w_mrad_s) or abs(vx_mm_s) > 50
                or abs(w_mrad_s) > 80 or not 1 <= duration_ms <= 150):
            raise ValueError("点动限单轴整数，±50 mm/s 或 ±80 mrad/s，1~150 ms")
        with _base_lock():
            raise RuntimeError("底盘独立失令停车未核定，禁止切遥控或点动")
