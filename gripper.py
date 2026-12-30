"""节卡 PGI-140 单臂空载调试。复用 Arm 登录，不单独连接控制柜。

连接和退出不改变开度或供电。初始化会引起自检动作。只有人工确认无载、
周围无干涉时才能初始化或调开度。柜内信号无设备采样戳，须现场核实动作。
"""
import ctypes as ct
import math
import time

_FIELDS = ("tio_enabled", "voltage_code", "pin_mode", "channel_mode", "channel",
           "slave_id", "baudrate", "data_bits", "stop_bits", "parity", "tio_matches")
_ERRORS = {
    -7010: "参数、授权或连接句柄无效",
    -7011: "TIO 配置不符，请核对 24V、RS485L、Modbus RTU、从站 1、115200 8N1",
    -7012: "机械臂状态异常、未停稳或有其他程序占用",
    -7013: "节卡 SDK 调用异常",
    -7014: "TIO 信号表长度异常",
    -7015: "未确认 REAL 模式",
}
_SIGNAL_ROWS, _SIGNAL_COLUMNS = 256, 5


def _decode_signals(rows, fault_register):
    """按通道、功能码与地址解析控制柜缓存，名称和写入目标均不代表反馈。"""
    # DH Robotics PGI v3.0, §2.3.3.5–7. The installed SDK supplies the
    # slave ID at channel level, already checked by pgi_read. The manual
    # does not establish a fault register for the installed firmware.
    fields = {0x0200: ("init_state", 2), 0x0201: ("grip_state", 3),
              0x0202: ("position", 1000)}
    if fault_register != -1:
        _range("grip_fault_register", fault_register, 0x0203, 0xffff)
        fields[fault_register] = ("fault", 0xffff)
    cache = dict(init_state=None, grip_state=None, position=None, fault=None)
    frequencies, issues = {}, []
    for address, (field, maximum) in fields.items():
        candidates = [(value, frequency) for channel, kind, reg, value, frequency in rows
                      if (channel, kind, reg) == (1, 3, address)]
        if len(candidates) != 1:
            issues.append(f"0x{address:04X} " + ("重复" if candidates else "无对应读信号"))
            continue
        value, frequency = candidates[0]
        if not 0 <= value <= maximum or not 0 <= frequency <= 20:
            issues.append(f"0x{address:04X} 数值或频率无效")
            continue
        cache[field] = value
        frequencies[field] = frequency
        if not frequency:
            issues.append(f"0x{address:04X} 未启用周期刷新")
    return cache, frequencies, issues


class GripperError(RuntimeError):
    def __init__(self, rc, operation, stage, attempted):
        detail = _ERRORS.get(rc, "节卡 SDK 返回错误")
        super().__init__(f"PGI {operation}失败，{detail}，阶段 {stage}，"
                         f"attempted={attempted} rc={rc}。请核对实物，程序不会重发。")
        self.stage, self.attempted, self.rc = stage, attempted, rc


def _check(rc, operation, stage="read", attempted=False):
    if rc:
        raise GripperError(rc, operation, stage, attempted)


def require_unloaded(info, *, initialized):
    """Only device feedback with a validated sampling age can qualify a PGI write."""
    age = info.get("sample_age_ms")
    if (info.get("tio_matches") is not True or info.get("feedback_verified") is not True
            or info.get("fresh") is not True or type(age) not in (int, float)
            or not math.isfinite(age) or age < 0 or info.get("initialized") is not initialized
            or info.get("fault") != 0 or info.get("grip_state") != 1):
        raise RuntimeError("夹爪未确认新鲜反馈、初始化状态、空载到位及无故障，禁止写入")


def _range(name, value, low, high):
    if type(value) is not int or not low <= value <= high:
        raise ValueError(f"{name} 应为 {low} 到 {high} 之间的整数")


class Gripper:
    """已连接 Arm 上的夹爪。所有调用均在该 Arm 所在线程串行执行。"""

    def __init__(self, arm):
        arm.check_connected()
        self._arm = arm
        self._handle = arm.handle
        self._last = None
        arm.lib.pgi_read.argtypes = (ct.c_void_p, ct.POINTER(ct.c_int), ct.c_int)
        arm.lib.pgi_read.restype = ct.c_int
        arm.lib.pgi_write_v2.argtypes = (ct.c_void_p, ct.c_int, ct.c_int, ct.c_int, ct.c_int,
                                         ct.POINTER(ct.c_int))
        arm.lib.pgi_write_v2.restype = ct.c_int

    def _session(self):
        arm = self._arm
        if arm is None:
            raise RuntimeError("夹爪已解绑")
        arm.check_connected()
        if not arm.handle or arm.handle is not self._handle:
            raise RuntimeError("控制柜会话已改变，请重新创建 Gripper")
        return arm

    def read(self):
        """只读控制柜 TIO 配置。另用 read_feedback() 查询已配置的信号表。"""
        arm = self._session()
        data = (ct.c_int * len(_FIELDS))()
        _check(arm.lib.pgi_read(arm.handle, data, len(data)), "读取 TIO")
        status = dict(zip(_FIELDS, data))
        status["tio_matches"] = bool(status["tio_matches"])
        status.update(position=None, fault=None, initialized=None,
                      last_commanded_position=self._last, source="cabinet_tio",
                      read_ns=time.monotonic_ns(), sample_age_ms=None, fresh=None)
        return status

    def read_feedback(self):
        """读取 PGI 的柜内信号缓存，不写配置、不发送串口指令。

        status_cache 记录初始化、夹持、位置和可选故障原值。TIO 无设备采样
        时间戳，顶层实际值保持未知。缓存变化不能独立证明夹稳或无故障。
        """
        from python.track_config import cfg
        arm = self._session()
        out = self.read()
        out.update(feedback_verified=False, grip_state=None, source="cabinet_tio_cache",
                   status_cache=dict(init_state=None, grip_state=None, position=None, fault=None),
                   signal_frequency={}, fault_register=cfg.grip_fault_register)
        if not out["tio_matches"]:
            out.update(feedback_state="tio_mismatch", feedback_detail="TIO 配置不匹配，不解析缓存")
            return out
        getter = getattr(arm.lib, "pgi_feedback", None)
        if getter is None:
            out.update(feedback_state="unsupported", feedback_detail="基础库缺少 pgi_feedback，请重建")
            return out
        getter.argtypes = (ct.c_void_p, ct.POINTER(ct.c_int), ct.c_int, ct.POINTER(ct.c_int))
        getter.restype = ct.c_int
        raw = (ct.c_int * (_SIGNAL_ROWS * _SIGNAL_COLUMNS))()
        count = ct.c_int(-1)
        rc = getter(arm.handle, raw, len(raw), ct.byref(count))
        out["cache_read_ns"] = out["read_ns"] = time.monotonic_ns()  # local RPC completion only
        if rc or not 0 <= count.value <= _SIGNAL_ROWS:
            out.update(feedback_state="unavailable",
                       feedback_detail=f"TIO 读表失败 rc={rc} 记录数={count.value}")
            return out
        rows = [raw[i:i+_SIGNAL_COLUMNS] for i in range(0, count.value*_SIGNAL_COLUMNS,
                                                       _SIGNAL_COLUMNS)]
        cache, frequencies, issues = _decode_signals(rows, cfg.grip_fault_register)
        detail = ["柜内缓存无设备采样时间，需现场复核"]
        if cfg.grip_fault_register == -1:
            detail.append("无已核准的故障寄存器")
        out.update(feedback_state="invalid_mapping" if issues else "cache_only",
                   status_cache=cache, signal_frequency=frequencies,
                   feedback_detail="，".join(issues + detail))
        return out

    def _write(self, register, value, unloaded):
        if unloaded is not True:
            raise ValueError("只允许空载调试，须确认 unloaded=True")
        arm = self._session()
        if getattr(arm, "_pgi_uncertain", False) is True:
            raise RuntimeError("本轮夹爪上次写入结果不明，禁止继续写入")
        initialized = register != 0x0100
        require_unloaded(self.read_feedback(), initialized=initialized)
        if not initialized and (getattr(arm, "_pgi_init_attempted", False) is True or self._last is not None):
            raise RuntimeError("当前会话已发过夹爪命令，禁止重复初始化")
        arm.check_writable()
        evidence = (ct.c_int * 2)()
        arm._pgi_uncertain = True
        rc = arm.lib.pgi_write_v2(arm.handle, register, value, 1, int(initialized), evidence)
        if not evidence[1]:
            arm._pgi_uncertain = False
        elif not initialized:
            arm._pgi_init_attempted = True
        stage = ("arguments", "tio_config", "idle", "send_tio_rs_command")[evidence[0]]
        _check(rc, f"写寄存器 0x{register:04X}", stage, bool(evidence[1]))
        if not evidence[1]:
            raise RuntimeError("缺少夹爪写入尝试记录")
        arm._pgi_uncertain = False

    def initialize(self, *, unloaded=False, force=None, speed=None):
        """显式发起一次空载初始化。只有观察到初始化状态变化才继续设置力、速度。"""
        from python.track_config import cfg, check
        force = cfg.grip_force if force is None else force
        speed = cfg.grip_speed if speed is None else speed
        _range("force", force, 20, 100)
        _range("speed", speed, 1, 100)
        if unloaded is not True:
            raise ValueError("初始化可能运动，须确认 unloaded=True")
        check()
        self._write(0x0100, 1, unloaded)
        time.sleep(cfg.grip_init_wait_ms / 1000)
        try:
            after = self.read_feedback()
            require_unloaded(after, initialized=True)
            self._write(0x0101, force, unloaded)
            self._write(0x0104, speed, unloaded)
        except (RuntimeError, OSError, ValueError) as exc:
            raise RuntimeError(f"初始化请求已发送，后续核对或参数设置失败，勿重发。{exc}") from exc
        return dict(after, sent=True, force=force, speed=speed, parameters_sent=True,
                    init_transition_seen=True)

    def set_position(self, position, *, unloaded=False, initialized=False):
        """0 到 1000 的原始开度。旧 rc_ctrl_node 设 0 关、1000 开，先核对现场方向。"""
        _range("position", position, 0, 1000)
        if initialized is not True:
            raise ValueError("须明确 initialized=True 并由设备反馈独立核验")
        self._write(0x0103, position, unloaded)
        self._last = position
        return dict(sent=True, target=position, position=None)

    def close(self):
        """只解绑对象。保留供电和开度，不会停止已发出的动作。"""
        if self._arm is not None:
            self._arm.check_connected()
            self._arm = self._handle = None
