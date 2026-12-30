"""工位显式管理。仅管理本进程的连接，退出与异常处理均不产生写操作。"""
import hashlib
import json
import subprocess
import sys
from dataclasses import dataclass, field
from pathlib import Path
from contextlib import ExitStack
import time

from arm import Arm
from .runlog import get_logger


ROOT = Path(__file__).resolve().parents[1]
log = get_logger("station")
SIDES = ("left", "right")
# 每一阶段先完成并核实两臂，再进入下一阶段。下电只操作臂电源。
STAGES = {"up": ("power-on", "enable"), "down": ("disable", "power-off"), "init-grippers": ()}
TRANSITIONS = {"power-on": ((0, 0), (1, 0)), "enable": ((1, 0), (1, 1)),
               "disable": ((1, 1), (1, 0)), "power-off": ((1, 0), (0, 0))}


def _feedback(arm):
    from gripper import Gripper
    g = Gripper(arm)
    try:
        return g.read_feedback()
    finally:
        g.close()


# 整机据实汇报。任务只检查自己的依赖，当前空载抓取没有写夹爪的权限。
GRASP = ("system", *SIDES)
LABEL = {"system":"系统", "left":"左臂", "right":"右臂", "left_grip":"左夹爪",
         "right_grip":"右夹爪", "base":"底盘", "camera":"相机", "zone":"区域"}
GROUPS = {"core": ("system", *SIDES), "all": tuple(LABEL), "arms": SIDES, "grippers": ("left_grip", "right_grip"),
          "grasp_demo": GRASP, **{name:(name,) for name in LABEL}}


@dataclass(frozen=True)
class Finding:
    status: str
    reason: str
    detail: str = ""
    checked_ns: int = field(default_factory=time.monotonic_ns)
    device_status: str = ""


def _system():
    import os, resource, socket
    from arm import SITE
    from .trajectory import verify_build
    from .track_config import cfg
    verify_build()
    if ROOT != SITE or socket.gethostname() != "helios-desktop":
        return Finding("FAIL", "工位或部署目录不符", f"期望 helios-desktop {SITE}，当前 {ROOT}")
    if os.getenv("LD_PRELOAD") or os.getenv("LD_LIBRARY_PATH"):
        return Finding("FAIL", "运行库环境有覆盖", "请在干净的工位环境核对加载路径")
    if os.path.lexists(ROOT/"data/.track-owner"):
        return Finding("UNKNOWN", "控制权占用或交还未核实", "核实实际控制端和清理回执")
    soft, hard = resource.getrlimit(resource.RLIMIT_RTPRIO)
    detail = f"配置 {cfg.digest[:12]}，rtprio={soft}/{hard}，需 {cfg.rt_priority}"
    if cfg.rt_required and hard != resource.RLIM_INFINITY and hard < cfg.rt_priority:
        return Finding("FAIL", "实时额度不足", detail + "，请检查工位权限")
    return Finding("PASS", "构建、配置及实时额度已核对", detail)


_DEVICE_OK = "在线、已上电使能、空闲，工装和腕力正常"


def _arm_finding(side, row):
    from .track_config import cfg
    from .safety import check_feedback
    s = row["status"]
    detail = (f"{row['ip']} 在线={s.get('online')} 上电={s.get('powered')} 使能={s.get('enabled')} "
              f"空闲={row.get('idle')} 报警={s.get('error')} 急停={s.get('estop')} 保护停={s.get('protective')} "
              f"工具 {s.get('tool_id')}，用户系 {s.get('user_id')}，"
              f"腕力 {row.get('ft')} N/N·m，空载上限 {cfg.preload_n:g} N / {cfg.preload_nm:g} N·m，"
              f"RPC 返回时刻 ns {row['received_ns']}")
    try:
        check_feedback(side, row)
    except ValueError as exc:
        return Finding("FAIL", str(exc), detail, row["t"], "FAIL")
    return Finding("PASS", _DEVICE_OK, detail, row["t"], "PASS")


def _grip_finding(info):
    from gripper import require_unloaded
    detail = (f"来源 {info.get('source')}，样本年龄 {info.get('sample_age_ms')} ms，"
              f"初始化 {info.get('initialized')}，故障 {info.get('fault')}，"
              f"status_cache={info.get('status_cache')}，须核实设备寄存器与采样时间")
    if info.get("tio_matches") is False or info.get("fault") not in (None, 0):
        return Finding("FAIL", "TIO 不符或存在已知故障", detail)
    if info.get("feedback_state") == "cache_only" and info.get("feedback_verified") is not True:
        return Finding("SKIPPED", "仅有柜内缓存，未查到独立设备状态", detail)
    if info.get("feedback_verified") is not True or info.get("fresh") is not True or info.get("fault") is None:
        return Finding("UNKNOWN", "反馈、时效或故障寄存器未确认", detail)
    if info.get("initialized") is False:
        return Finding("FAIL", "未初始化，须独立核实后处理", detail)
    try:
        require_unloaded(info, initialized=True)
    except RuntimeError as exc:
        return Finding("UNKNOWN", str(exc), detail)
    return Finding("PASS", "已初始化，空载到位", detail)


def _side_rows(side, arm_check, grip_check):
    from .track_snapshot import read_arm
    rows = {}
    grip = side + "_grip"
    try:
        with Arm(side) as arm:
            if arm_check:
                try:
                    state = arm.status()
                    if not state["powered"] or not state["enabled"]:
                        rows[side] = Finding("FAIL", f"通信可用，上电={state['powered']}，使能={state['enabled']}，均须为 1", str(state))
                    else:
                        row = read_arm(arm, state=state)
                        rows[side] = _arm_finding(side, row)
                except Exception as exc:
                    rows[side] = Finding("UNKNOWN", f"本轮读数不完整，{exc}", "恢复通信和反馈后重查")
            if grip_check:
                try:
                    rows[grip] = _grip_finding(_feedback(arm))
                except Exception as exc:
                    rows[grip] = Finding("UNKNOWN", f"同侧读取失败，{exc}")
    except Exception as exc:
        if arm_check:
            rows[side] = Finding("UNKNOWN", f"连接或交还未确认，{exc}", "核对控制柜及占用后重查")
        if grip_check and grip not in rows:
            rows[grip] = Finding("SKIPPED", "同侧通道不可用", str(exc))
        elif grip_check and not arm_check:
            rows[grip] = Finding("UNKNOWN", f"同侧交还未确认，{exc}")
    return rows


def _bounded_side(side, arm_check, grip_check):
    # 在独立进程的主线程中完成一次只读登录。阻塞时不在其他线程复用或强制注销其句柄。
    from arm import _station_fd
    from .track_config import cfg
    command = (f"import sys; sys.path.insert(0, {str(ROOT)!r}); "
               "from python.station import _side_rows; import json,sys; "
               "rows=_side_rows(sys.argv[1],sys.argv[2]=='1',sys.argv[3]=='1'); "
               "print(json.dumps({k:vars(v) for k,v in rows.items()}))")
    result = subprocess.run([sys.executable, "-I", "-B", "-c", command, side, str(int(arm_check)), str(int(grip_check))],
                            cwd=ROOT, stdin=subprocess.DEVNULL, capture_output=True, text=True, pass_fds=(_station_fd(),),
                            timeout=cfg.station_wait_ms/1000, check=True)
    return {k:Finding(**v) for k,v in json.loads(result.stdout.splitlines()[-1]).items()}


def _base_finding():
    from chassis import read_base, BASE_MAX_AGE_MS, verify_stationary
    b = read_base()
    status = {True:"PASS", False:"FAIL", None:"UNKNOWN"}[b["ready_stationary"]]
    if status == "PASS":
        verify_stationary(b)
    stamp = b["sample_ms"]*1_000_000 if status == "PASS" else time.monotonic_ns()
    return Finding(status, b["reason"] or "底盘已核实静止",
                   f"{b}，须有独立速度样本，年龄 < {BASE_MAX_AGE_MS} ms", stamp)


def _zone_frame(path):
    from .track_config import cfg
    from .track_inputs import TrackInputs
    with TrackInputs(zone_path=path) as src:
        start = time.monotonic_ns()//1_000_000
        src.reset(start)
        while time.monotonic_ns()//1_000_000 - start < cfg.zone_wait_ms:
            now = time.monotonic_ns()//1_000_000
            f = src.zone.poll(now)
            if f:
                raw = src.zone.raw_batch[f["seq"]]
                if f["reason"] in ("zone_unknown", "monitor_loss"):
                    raw = dict(raw, quality_ok=False)
                return raw
            time.sleep(cfg.period_ms/1000)
    raise TimeoutError(f"{cfg.zone_wait_ms} ms 无新区域帧")


@dataclass(frozen=True)
class Report:
    group: str
    rows: dict

    @property
    def code(self):
        states = {r.status for r in self.rows.values()}
        return 1 if "FAIL" in states else 0 if states == {"PASS"} else 2

    def display(self, detail=False):
        title = {"core":"控制核心检查", "all":"全机检查"}.get(self.group, f"{self.group} 检查")
        print(title, ("通过", "未通过", "未确认")[self.code])
        now = time.monotonic_ns()
        for name, r in self.rows.items():
            print(f"{LABEL[name]}\t{r.status:<8} {r.reason}")
            if detail:
                print(f"  检查时刻 {r.checked_ns} ns，距今 {(now-r.checked_ns)/1e6:.1f} ms　{r.detail}")
        if self.group in ("all", "grasp_demo"):
            checks = self.rows if self.group == "grasp_demo" else GRASP
            blocked = [LABEL[k] for k in checks if self.rows[k].status != "PASS"]
            print("grasp_demo ", "自动检查未通过，需复查" + "、".join(blocked) if blocked
                  else "已查项目通过，另须现场确认底盘可靠锁止、独立防护及双臂起点")
        return self.code


def check(group="core", *, zone=None):
    """只读工位事实。独立项各自收集，结果不签发控制许可。"""
    if group not in GROUPS:
        raise ValueError("未知检查对象")
    selected = GROUPS[group]
    if group == "grasp_demo" and zone is not None:
        selected = (*selected, "camera", "zone")
    if zone is not None and "zone" not in selected and "camera" not in selected:
        raise ValueError("所选检查不使用区域管道")
    return _collect(group, selected, zone)


def _collect(group, selected, zone):
    rows = {}
    if "system" in selected:
        try:
            rows["system"] = _system()
        except (FileNotFoundError, ValueError) as exc:
            rows["system"] = Finding("FAIL", f"构建或配置不匹配，{exc}", "重新核对工位构建")
        except Exception as exc:
            rows["system"] = Finding("UNKNOWN", str(exc))
    if group in ("core", "grasp_demo") and rows["system"].status != "PASS":
        for name in selected[1:]:
            rows[name] = Finding("SKIPPED", "系统检查未通过，未登录控制柜或读取输入")
        return Report(group, rows)
    for side in SIDES:
        grip = side + "_grip"
        if side in selected or grip in selected:
            try:
                rows.update(_bounded_side(side, side in selected, grip in selected))
            except Exception as exc:
                reason = "只读查询超时，核对通信及交还" if isinstance(exc, subprocess.TimeoutExpired) else str(exc)
                rows[side] = Finding("UNKNOWN", reason)
                rows[grip] = Finding("SKIPPED", "同侧通道未核实", reason)
    if "base" in selected:
        try:
            rows["base"] = _base_finding()
        except Exception as exc:
            rows["base"] = Finding("UNKNOWN", str(exc), "核对底盘连接和速度样本")
    if "camera" in selected or "zone" in selected:
        try:
            from cameras import check_observation
            raw = _zone_frame(zone) if zone else None
            for name in ("camera", "zone"):
                if name in selected:
                    rows[name] = Finding(*check_observation(name, frame=raw))
        except Exception as exc:
            for name in ("camera", "zone"):
                if name in selected and name not in rows:
                    rows[name] = Finding("UNKNOWN", str(exc), "核对区域发布器及独占管道")
    now = time.monotonic_ns()
    for name in (*SIDES, "base"):
        r = rows.get(name)
        if r and r.status == "PASS":
            from .track_config import cfg
            bound = cfg.reference_window_ms
            if name == "base":
                from chassis import BASE_MAX_AGE_MS
                bound = BASE_MAX_AGE_MS
            if not 0 <= now-r.checked_ns < bound*1_000_000:
                why = f"汇总时反馈已过期，须重新采样（< {bound} ms）"
                rows[name] = Finding("UNKNOWN", why, r.detail, r.checked_ns)
    return Report(group, {k:rows[k] for k in selected})


def _grasp_check(source, task, phase):
    from .track_config import cfg
    from .track_snapshot import capture
    from .safety import ready
    from .track_supervisor import _first_zone

    def guard():
        if task is not None and task._cancelled:
            raise RuntimeError("已取消抓取")
        if task is not None and task._runtime is not None:
            task._runtime.check()

    guard()
    data = capture()
    ready(data)
    if source.zone is not None:
        _first_zone(source, guard)
    guard()
    if not 0 <= time.monotonic_ns()-data["stamp"] < cfg.reference_window_ms*1_000_000:
        raise RuntimeError(f"{phase} 双臂反馈已过期，请重新核对")
    return data


def begin_grasp(stack, args, task):
    from chassis import _base_lock
    from .track_inputs import TrackInputs
    source = stack.enter_context(TrackInputs(zone_path=args.zone))
    # 仅保留本机互斥，不建立底盘连接，不生成静止证据。
    stack.enter_context(_base_lock())
    _grasp_check(source, task, "准备前")
    # 仅复用已上电且就绪的双臂。授权范围不含上电、使能或夹爪动作。
    return source


def prepared_grasp(source, task):
    return _grasp_check(source, task, "准备后")


def _power(arm):
    s = arm.status()
    state = (s["powered"], s["enabled"])
    if (state not in ((0, 0), (1, 0), (1, 1)) or s["online"] != 1 or
            any(s[k] for k in ("error", "estop", "protective", "limit", "drag"))):
        raise RuntimeError(f"{arm.side} 状态异常 {s}")
    return state


def _pair(arms, expected=None):
    state = {}
    for side, arm in arms.items():
        if arm.mode() != 0:
            raise RuntimeError(f"{side} 非 REAL，禁止准备")
        value = _power(arm)
        if expected is not None and value != expected[side]:
            raise RuntimeError(f"{side} 电源或使能发生变化，期望 {expected[side]}，实际 {value}")
        if not arm.idle(powered_off=value == (0, 0)):
            raise RuntimeError(f"{side} 机器人未空闲")
        state[side] = value
    return state


def _plan(action, current):
    future = current.copy()
    work = []
    for phase in STAGES[action]:
        before, after = TRANSITIONS[phase]
        for side in future:
            if future[side] == before:
                work.append((phase, side))
                future[side] = after
    return work


def _guard_grip(side, info, initializing=False):
    from gripper import require_unloaded
    cache = info.get("status_cache") or {}
    # 无时戳的缓存只用于提示危险，绝不构成许可。持续全零也可能是无效缓存。
    if (info.get("grip_state") in (0, 2, 3) or cache.get("grip_state") in (2, 3)
            or (cache.get("init_state") == 1 and cache.get("grip_state") == 0)
            or cache.get("init_state") == 2 or info.get("fault") not in (None, 0)
            or cache.get("fault") not in (None, 0)):
        raise RuntimeError(f"{side} 夹爪状态异常、在动作或可能夹持，先现场核实 {info}")
    if initializing:
        if info.get("tio_matches") is not True:
            raise RuntimeError(f"{side} TIO 不符，未修改配置")
        require_unloaded(info, initialized=False)
    else:
        if info.get("initialized") is not True and info.get("initialized") is not False:
            raise RuntimeError(f"{side} 夹爪初始化未知，不能确认空载")
        require_unloaded(info, initialized=info["initialized"])


def _confirm(cfg, text, state, runtime, arms):
    """一次确认仅覆盖已展示的动作。每次写入前核实期限、配置和所有者。"""
    from .track_config import check
    expiry = time.monotonic_ns() + cfg.station_confirm_ms * 1_000_000
    scope = (f"{text}。当前 (上电, 使能) {state}，配置 {cfg.digest[:12]}。"
             "逐柜核实 REAL、静止、无待恢复任务，伺服与 EDG 均已退出，独占设备。"
             "确认空载、夹爪无夹持、底盘静止、全行程净空，独立防护与急停有效")
    request = json.dumps([scope, cfg.digest], sort_keys=True).encode()
    runtime.authorize(scope, hashlib.sha256(request).hexdigest(), expiry)

    def valid():
        check()
        runtime.check()
        if time.monotonic_ns() >= expiry:
            raise RuntimeError("计划确认已过期，停止后续写入")

    begun = False

    def before_write():
        nonlocal begun
        valid()
        if not begun:
            runtime.begin_write()
            begun = True
            valid()
            # SDK 内部预读及初始化等待之后，每次实际写入再验证本次授权。
            for arm in arms.values():
                arm._write_guard = valid
    return before_write


def _wait(arm, expected, cfg, sensor=False):
    # 每次写操作只执行一次。超时限制只读轮询，不能抢占正在执行的 SDK 调用。
    end = time.monotonic() + cfg.station_wait_ms / 1000
    while True:
        actual = _power(arm)
        if sensor and actual != expected:
            raise RuntimeError(f"{arm.side} 启用腕力期间电源或使能改变")
        done = actual == expected and (not sensor or arm.sensor()["enabled"] == 1)
        left = end - time.monotonic()
        if left <= 0:
            raise TimeoutError(f"{arm.side} 未按时确认状态，现场核实，勿自动重发")
        if done:
            return
        time.sleep(min(left, cfg.station_poll_ms / 1000))


def _verify_init(side, result):
    """控制柜缓存没有设备采样时间。现场确认不得代替真实寄存器读数。"""
    from gripper import require_unloaded
    log.debug(f"{side} 初始化请求结果 {result}")
    _guard_grip(side, result)
    if (result.get("sent") is not True or result.get("parameters_sent") is not True or
            result.get("init_transition_seen") is not True):
        raise RuntimeError(f"{side} 初始化回读或参数写入未确认，停止后续操作，勿重发")
    require_unloaded(result, initialized=True)


def _init(arms, expected, cfg, runtime):
    from gripper import Gripper
    pending = []
    _pair(arms, expected)
    for side in arms:
        if expected[side] != (1, 1):
            raise RuntimeError(f"{side} 初始化前须上电使能且空闲")
        info = _feedback(arms[side])
        log.debug(f"{side} 初始化前 {info}")
        if info.get("feedback_verified") is True and info.get("initialized") is True:
            _guard_grip(side, info)
            log.info(f"{side} 已核实初始化，跳过")
        else:
            _guard_grip(side, info, initializing=True)
            pending.append(side)
    if not pending:
        return False
    before_write = _confirm(cfg, f"初始化 {','.join(pending)}，夹爪可能开合，力 {cfg.grip_force}%，速度 {cfg.grip_speed}%",
                            expected, runtime, arms)
    for side in pending:
        _pair(arms, expected)
        g = Gripper(arms[side])
        try:
            _guard_grip(side, g.read_feedback(), initializing=True)
            before_write()
            result = g.initialize(unloaded=True)
        finally:
            g.close()
        _verify_init(side, result)
        _pair(arms, expected)
    return True


def _change(arms, action, sensor_on, cfg, runtime):
    expected = _pair(arms)
    work = _plan(action, expected)
    changed = False
    if work or (sensor_on and any(arm.sensor()["enabled"] != 1 for arm in arms.values())):
        summary = [f"{side} {phase}" for phase, side in work]
        if sensor_on:
            summary.append("按需启用所选腕力，不清零")
        text = "依次执行 " + " → ".join(summary)
        if action == "down":
            text += "。仅操作臂电源与使能，不关柜、不松爪"
        before_write = _confirm(cfg, text, expected, runtime, arms)
        for phase, side in work:
            _pair(arms, expected)
            if action == "down":
                for key, state in expected.items():
                    if state[0]:
                        _guard_grip(key, _feedback(arms[key]))
            log.debug(f"{side} 请求 {phase}")
            before_write()
            changed = True
            arm = arms[side]
            if phase == "power-on":
                arm.power_on()
            elif phase == "enable":
                arm.enable()
            elif phase == "disable":
                arm.disable()
            elif phase == "power-off":
                arm.power_off()
            expected[side] = TRANSITIONS[phase][1]
            _wait(arm, expected[side], cfg)
            log.info(f"{side} {phase} 已回读 {expected[side]}")
        _pair(arms, expected)
        if sensor_on:
            for side, arm in arms.items():
                _pair(arms, expected)
                value = arm.sensor()["enabled"]
                if value not in (0, 1):
                    raise RuntimeError(f"{side} 腕力启用状态不明")
                if value == 0:
                    before_write()
                    changed = True
                    arm.sensor_on()
                    _wait(arm, expected[side], cfg, sensor=True)
    elif action == "init-grippers":
        changed = _init(arms, expected, cfg, runtime)
    if action == "up":
        _pair(arms, expected)
        for side, arm in arms.items():
            sensor = arm.sensor()
            log.debug(f"{side} 腕力 {sensor}")
            if sensor_on and sensor["enabled"] != 1:
                raise RuntimeError(f"{side} 腕力未启用")
    actual = _pair(arms, expected)
    log.info(f"已复核所选臂 (上电, 使能) {actual} 本操作不授权轨迹或夹持。")
    return {"power":actual, "changed":changed}


def manage(action, group, *, runtime, sensor_on=False):
    """仅供持有工位的执行进程调用。夹爪初始化须单独授权。"""
    from .track_config import cfg, check as verify_config
    if runtime is None:
        raise RuntimeError("须由工位服务管理设备")
    if (action not in STAGES or group not in (*SIDES, "arms") or type(sensor_on) is not bool
            or (sensor_on and action != "up")):
        raise ValueError("须明确操作与设备范围，腕力启用仅供 up 使用")
    verify_config()
    selected = SIDES if group == "arms" else (group,)
    with ExitStack() as stack:
        arms = {}
        try:
            for side in selected:
                runtime.check()
                arms[side] = stack.enter_context(Arm(side))
                if arms[side].mode() != 0:
                    raise RuntimeError(f"{side} 非 REAL，禁止准备")
            return _change(arms, action, sensor_on, cfg, runtime)
        except BaseException:
            state = {}
            for side in selected:
                try:
                    state[side] = arms[side].status() if side in arms else "未连接，状态未知"
                except Exception as exc:
                    state[side] = f"状态回读失败 {exc}"
            log.warning(f"停止后续写入，不重发、不自动回滚。现场核实各侧实际状态 {state}")
            raise


def stop_base():
    """显式保护停车。沿用底盘的独立停车锁，未确认停稳则向调用者报错。"""
    from chassis import Chassis
    with Chassis() as base:
        base.stop()
