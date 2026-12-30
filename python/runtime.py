"""本机工位。服务只管所有权和作业，监督与驱动始终在独立进程的主线程。"""
import argparse
from contextlib import contextmanager
from dataclasses import asdict, is_dataclass
import fcntl
import hashlib
import json
import os
from pathlib import Path
import secrets
import select
import socket
import stat
import struct
import subprocess
import sys
import threading
import time

from .external_path import unique_fields
from .permit import confirm_y, foreground
from .track_config import cfg

ROOT = Path(__file__).resolve().parents[1]
DATA = ROOT / "data"
BEAT = cfg.heartbeat_ms / 1000
TIMEOUT = cfg.heartbeat_timeout_ms / 1000
PROTOCOL = 7
MAX_PACKET = 65536
KEYS = dict(pause="SPACE", resume="R", cancel="Q", slow="3", normal="1", align="T",rearm="S")
SUCCESS = ("REACHED", "ENDED", "HELD", "PREVIEWED", "CHECKED", "COMPLETED")


def _require(ok, reason):
    if not ok:
        raise RuntimeError(reason)


def _encode(obj):
    return json.dumps(obj, allow_nan=False, separators=(",", ":"), ensure_ascii=False).encode()


def _send(link, **msg):
    raw = _encode(dict(v=PROTOCOL, **msg))
    _require(len(raw) <= MAX_PACKET and link.send(raw) == len(raw), "本地消息过大或发送失败")


def _recv(link):
    raw = link.recv(MAX_PACKET+1)
    if not raw:
        raise EOFError("对端已退出")
    _require(len(raw) <= MAX_PACKET, "本地消息过大")
    msg = json.loads(raw, object_pairs_hook=unique_fields)
    _require(type(msg) is dict and type(msg.get("v")) is int and msg.pop("v") == PROTOCOL, "工位协议不符")
    if "error" in msg:
        raise RuntimeError(msg["error"])
    return msg


def _peer(link):
    pid, uid, _ = struct.unpack("3i", link.getsockopt(socket.SOL_SOCKET, socket.SO_PEERCRED, 12))
    _require(uid == os.geteuid() and pid > 0, "本地身份不符")
    return pid


def _front(pid, tty):
    # 服务独立核对提交者的进程组、控制终端和标准输入输出，拒绝重连转交。
    data = (Path("/proc")/str(pid)/"stat").read_text().rsplit(")", 1)[1].split()
    group, device, active = int(data[2]), int(data[4]), int(data[5])
    _require(group == active and active > 0 and device != 0, "任务所有者已离开前台")
    for n in ("0", "1"):
        info = (Path("/proc")/str(pid)/"fd"/n).stat()
        _require(stat.S_ISCHR(info.st_mode) and device == info.st_rdev and
                 list(tty) == [info.st_dev,info.st_ino,info.st_rdev,group], "终端已改变")


def _safe_file(fd, path):
    info = os.fstat(fd)
    _require(stat.S_ISREG(info.st_mode) and info.st_nlink == 1 and info.st_uid == os.geteuid()
             and stat.S_IMODE(info.st_mode) == 0o600 and os.path.samestat(path.lstat(),info), "预约文件异常")


def _receipt(token):
    p = DATA/".station.pending"
    fd = os.open(p, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK)
    try:
        _safe_file(fd,p)
        _require(os.read(fd,64) == (token+"\n").encode(), "工位预约凭据不符")
    finally:
        os.close(fd)


def owner_fd():
    value = os.environ.get("JAKA_STATION_FD")
    return int(value) if value else None


def verify_owner(fd):
    token = os.environ.get("JAKA_STATION_TOKEN","")
    _require(fd is not None and fd >= 3 and len(token)==32 and all(x in "0123456789abcdef" for x in token),
             "缺少本次工位预约")
    try:
        path = DATA/".station.lock"
        _safe_file(fd,path)
        _receipt(token)
        _require(os.pread(fd,180,0).startswith(f"B6 {token} ".encode()), "工位预约已失效")
        with path.open("rb") as other:
            try:
                fcntl.flock(other,fcntl.LOCK_SH | fcntl.LOCK_NB)
            except BlockingIOError:
                fcntl.flock(fd,fcntl.LOCK_EX | fcntl.LOCK_NB)
            else:
                raise RuntimeError("工位预约未持有")
    except OSError as exc:
        raise RuntimeError(f"工位预约无法核实 {exc}") from exc


def _record(fd, token, session="-", digest="-"):
    raw = f"B6 {token} {session} {digest}\n".encode("ascii")
    _require(os.pwrite(fd,raw,0)==len(raw), "预约写入失败")
    os.ftruncate(fd,len(raw))
    os.fsync(fd)


def _sync_dir():
    fd = os.open(DATA,os.O_DIRECTORY | os.O_NOFOLLOW)
    try:
        os.fsync(fd)
    finally:
        os.close(fd)


def _clear():
    return not any(os.path.lexists(DATA/name) for name in (".track-owner",".station.pending"))


@contextmanager
def _lease():
    path = DATA/".station.lock"
    _require(DATA.is_dir() and DATA.resolve()==DATA and DATA.stat().st_uid==os.geteuid()
             and not DATA.stat().st_mode & 0o022, "工位 data 目录不可信")
    project = DATA.parent if DATA.name=="data" else DATA
    maintenance = os.open(project,os.O_DIRECTORY | os.O_NOFOLLOW)
    try:
        fcntl.flock(maintenance,fcntl.LOCK_SH | fcntl.LOCK_NB)
        with _claim(path) as fd:
            yield fd
    finally:
        os.close(maintenance)


@contextmanager
def _claim(path):
    fd = os.open(path,os.O_CREAT | os.O_RDWR | os.O_NOFOLLOW | os.O_NONBLOCK,0o600)
    try:
        _safe_file(fd,path)
        fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        _require(_clear() and not os.path.lexists(DATA/".station.sock"), "占用或交还未核实，禁止重接管")
        yield fd
    finally:
        # 不主动 LOCK_UN。父进程退出时执行进程仍可能持有同一打开实例。
        os.close(fd)


class _Gate:
    """执行端。只有授权和退出交接允许等待，监督循环只消费已到达的消息。"""
    def __init__(self, link):
        self.link, self.lease_fd = link, owner_fd()
        self.token = os.environ["JAKA_STATION_TOKEN"]
        self.grant = self.intent = None
        self.started = self.cancelled = False
        self.last = time.monotonic()
        self.last_state = self.offer = None

    def check(self):
        while select.select([self.link],[],[],0)[0]:
            try:
                msg = _recv(self.link)
            except (OSError, EOFError) as exc:
                raise RuntimeError("工位服务已失联") from exc
            if "pulse" in msg:
                self.last = msg["pulse"]
            elif msg.get("key") == "Q":
                self.cancelled = True
            elif "key" in msg:
                if not self.intent or self.intent["key"] != "SPACE":
                    self.intent = msg
            elif "grant" in msg:
                _require(self.grant is None, "重复授权")
                self.grant = msg["grant"]
            else:
                raise RuntimeError("未识别的监督请求")
        _require(not self.cancelled and 0 <= time.monotonic()-self.last < TIMEOUT, "作业取消或所有者失联")

    def authorize(self, action, digest, expires_ns):
        self.check()
        _require(not self.started and self.grant is None, "本次授权已使用")
        challenge = dict(action=action,digest=digest,expires_ns=expires_ns,nonce=secrets.token_hex(16))
        _send(self.link,challenge=challenge)
        while self.grant is None:
            select.select([self.link],[],[],BEAT)
            self.check()
            _require(time.monotonic_ns() < expires_ns, "授权超时")
        _require(self.grant == challenge, "授权与当前任务不符")

    def begin_write(self):
        self.check()
        _require(not self.started and self.grant and time.monotonic_ns()<self.grant["expires_ns"], "授权缺失或过期")
        verify_owner(self.lease_fd)
        self.started = True

    def bind(self, session_id, review):
        digest = hashlib.sha256(review).hexdigest()
        _require(self.grant and digest==self.grant["digest"], "接管前审核内容已变")
        self.begin_write()
        _record(self.lease_fd,self.token,session_id,digest)
        self.check()
        return self.lease_fd,self.token

    def publish(self, snapshot):
        signature = (snapshot.state, snapshot.pause_id, snapshot.segment_id, snapshot.can_resume)
        if not snapshot.can_resume or signature[0]!="PAUSED":
            self.offer = None
        elif not self.last_state or signature!=self.last_state[0]:
            self.offer = secrets.token_hex(12)
        if self.last_state and signature==self.last_state[0] and snapshot.stamp_ms-self.last_state[1]<cfg.sample_ms:
            return
        try:
            row = asdict(snapshot) if is_dataclass(snapshot) else vars(snapshot)
            _send(self.link,snapshot=dict(row,offer=self.offer))
        except BlockingIOError:
            return
        self.last_state = signature,snapshot.stamp_ms

    def command(self, snapshot, now_ms):
        self.check()
        intent, self.intent = self.intent, None
        if not intent:
            return "."
        key = intent["key"]
        if key != "SPACE" and (intent["pause"]!=snapshot.pause_id or intent["segment"]!=snapshot.segment_id
                              or not 0<=now_ms-intent["stamp"]<=cfg.control_age_ms):
            return "."
        if key=="R":
            if not (self.offer and intent.get("offer")==self.offer and snapshot.state=="PAUSED" and snapshot.can_resume):
                return "."
            self.offer = None
        return key


def _validate(spec):
    from .station import GROUPS
    name = spec.get("name")
    keys = {
        "check":{"group","zone"}, "grasp_demo":{"grasp","zone","speed_mm_s","start"},
        "up":{"group","sensor_on"}, "down":{"group"}, "init-grippers":{"group"},
        "hold":{"side","speed_mm_s"}, "follow":{"side","path","zone","speed_mm_s"},
        "move_relative":{"side","path","zone","speed_mm_s"}, "stream":{"side","hand","zone","speed_mm_s"}}
    _require(name in keys and set(spec)-{"name"}<=keys[name], "未登记的操作或参数")
    if name in ("up","down","init-grippers","check"):
        allowed = GROUPS if name=="check" else ("left","right","arms")
        _require(spec.get("group") in allowed and type(spec.get("sensor_on",False)) is bool, "设备范围无效")
        if name=="check" and spec.get("zone") is not None:
            _require(spec["group"] == "grasp_demo" or "zone" in GROUPS[spec["group"]] or
                     "camera" in GROUPS[spec["group"]], "设备组不需要区域输入")
    for key in ("zone","hand"):
        path = spec.get(key)
        if path is not None:
            _require(isinstance(path,str) and os.path.isabs(path) and all(c.isprintable() for c in path),
                     "须提供明确的本机 FIFO 路径")
    if name not in ("up","down","init-grippers","check"):
        _motion(spec).describe()
    return spec


def _grasp_scope(control, requirements):
    if control != {"left","right"} or requirements != {"base":"isolated", "workspace":"guarded"}:
        raise ValueError("抓取声明与工位允许范围不符")


def _motion(spec):
    from .dual_arm import DualArm
    arms = DualArm(mode="live",speed_mm_s=spec.get("speed_mm_s",cfg.plan_speed_mm_s),
                   side=spec.get("side","both"),zone=spec.get("zone"))
    name = spec["name"]
    if name=="grasp_demo":
        from tasks import grasp_demo
        if arms.side != "both":
            raise ValueError("空载演示需要双臂")
        _grasp_scope(grasp_demo.CONTROL, grasp_demo.REQUIRE)
        _require(isinstance(spec.get("grasp",{}),dict), "抓取点输入无效")
        start = spec.get("start")
        _require(start is None or (start in ("current","preset") and "grasp" not in spec),
                 "选择起点时不能同时指定自定义抓取点")
        path = grasp_demo.make_path(spec.get("grasp"), speed_mm_s=arms.speed_mm_s)
        task = arms.pair(path, grasp_demo=True)
        task._args.grasp_start = start
        return task
    if name=="stream":
        _require(spec.get("hand"),"须提供手柄 FIFO")
        return arms.stream(hand=spec["hand"])
    if name=="hold":
        return arms.hold()
    _require(type(spec.get("path")) is dict,"只接受已读入的路径")
    return (arms.pair if name=="follow" else arms.carry)(spec["path"])


def _execute(spec, gate):
    from . import station
    name = spec["name"]
    gate.check()
    if name=="check":
        return dict(status="CHECKED",report=asdict(station.check(spec["group"],zone=spec.get("zone"))),
                    release_confirmed=True,evidence_complete=True)
    from .trajectory import verify_build
    verify_build()
    if name in ("up","down","init-grippers"):
        receipt = station.manage(name,spec["group"],sensor_on=spec.get("sensor_on",False),runtime=gate)
        return dict(status="COMPLETED",devices=receipt,release_confirmed=True,evidence_complete=True)
    task = _motion(spec)
    task._runtime = gate
    result = task.wait()
    released = result.released or (not gate.started and result.release_verified is None)
    return dict(**asdict(result),release_confirmed=released,evidence_complete=task._valid)


def _worker(fd):
    with socket.socket(fileno=fd) as link:
        verify_owner(owner_fd())
        spec = _recv(link)["spec"]
        link.setblocking(False)
        gate = _Gate(link)
        try:
            result = _execute(spec,gate)
        except Exception as exc:
            result = dict(status="CANCELLED" if gate.cancelled else "FAILED",
                          message=str(exc),release_confirmed=not gate.started,evidence_complete=False)
        link.settimeout(TIMEOUT)
        try:
            _send(link,result=result)
            # 先等服务接收终态，再退出。不得以心跳写失败代替回执或丢弃仍在途的报文。
            while not _recv(link).get("received"):
                pass
        except (EOFError,OSError):
            return


def _command(kind, fd):
    entry = "serve" if kind == "serve" else "_worker"
    return [sys.executable, "-I", "-B", "-c",
            f"import sys; sys.path.insert(0, {str(ROOT)!r}); from python.runtime import {entry} as f; f({fd})"]


class _Service:
    def __init__(self, fd):
        self.fd = fd
        self.owner = self.worker = self.process = None
        self.view = dict(online=True,active=False,phase="IDLE",snapshot=None,
                         release_confirmed=True,evidence_complete=None)
        self.quit = False
        self.scope = None

    def open_scope(self,conn,tty):
        _require(not self.scope and not self.process and self.view["release_confirmed"] and _clear(),"BUSY")
        pid = _peer(conn)
        _front(pid,tty)
        self.scope = conn
        self.script = secrets.token_hex(16)
        self.script_pid,self.script_tty = pid,tty
        self.stopped = False
        self.view.update(active=True,phase="BETWEEN",job=secrets.token_hex(12),snapshot=None,owner=pid,
                         requested=None,name="task",result=None)
        _send(conn,script=self.script)

    def end_scope(self):
        self.scope.close()
        self.scope = None
        if self.process:
            self.cancel("脚本已退出")
        else:
            self.view.update(active=False,phase="IDLE" if not self.stopped else "CANCELLED")
            if self.temporary:
                self.quit = True

    def between(self,op,pid,proof):
        if self.stopped or self.process:
            return False
        if op=="cancel":
            self.stopped=True
            self.view.update(phase="CANCELLED",requested=op)
        elif op=="pause":
            self.view.update(phase="BETWEEN_PAUSED",requested=op)
        elif (op=="resume" and self.view["phase"]=="BETWEEN_PAUSED" and pid==self.script_pid
              and proof==self.script):
            self.view.update(phase="BETWEEN",requested=op)
        else:
            return False
        return True


    def submit(self, conn, spec, tty):
        _require(not self.process and self.view["release_confirmed"] and _clear(), "BUSY 或上次交还未核实")
        _validate(spec)
        pid = _peer(conn)
        if spec["name"]!="check":
            _front(pid,tty)
        else:
            tty = None
        token = secrets.token_hex(16)
        _record(self.fd,token)
        with (DATA/".station.pending").open("x",encoding="ascii") as mark:
            os.fchmod(mark.fileno(),0o600)
            mark.write(token+"\n")
            mark.flush()
            os.fsync(mark.fileno())
        _sync_dir()
        a,b = socket.socketpair(socket.AF_UNIX,socket.SOCK_SEQPACKET)
        with b:
            env = dict(os.environ, JAKA_STATION_FD=str(self.fd), JAKA_STATION_TOKEN=token)
            # 激活脚本为音频设置的单一路径不传给控制进程。其余覆盖仍由工位检查拒绝。
            venv = ROOT / ".venv"
            if (sys.prefix == str(venv) and not env.get("LD_PRELOAD") and
                    env.get("LD_LIBRARY_PATH") == str(venv / "portaudio/usr/lib/aarch64-linux-gnu")):
                del env["LD_LIBRARY_PATH"]
            process = subprocess.Popen(_command("worker",b.fileno()),cwd=ROOT,stdin=subprocess.DEVNULL,
                start_new_session=True,pass_fds=(self.fd,b.fileno()),env=env)
        self.owner,self.worker,self.process = conn,a,process
        self.token,self.pid,self.tty = token,pid,tty
        self.result = self.challenge = self.resumed = None
        self.permitted = False
        self.last_owner = time.monotonic()
        self.next_beat = 0
        self.view = dict(online=True,active=True,job=secrets.token_hex(12),owner=pid,name=spec["name"],
                         phase="PREPARING",snapshot=None,release_confirmed=False,evidence_complete=None,
                         side=spec.get("side",spec.get("group","both")),
                         stationary_base=False,requested=None)
        a.setblocking(False)
        _send(a,spec=spec)
        _send(conn,accepted=self.view["job"])

    def cancel(self, reason):
        if not self.process or self.view["requested"]=="cancel":
            return
        self.view.update(requested="cancel",reason=reason)
        if self.worker:
            try:
                _send(self.worker,key="Q")
            except OSError:
                self.worker.close()
                self.worker = None

    def control(self, msg, conn):
        key = msg["op"]
        v = self.view
        if not v["active"] or msg.get("job")!=v["job"] or v["requested"]=="cancel":
            return False
        if key=="cancel":
            self.cancel("用户取消")
            return True
        s = v["snapshot"]
        if not s or not self.worker or self.result:
            if key=="pause" and not self.result:
                self.cancel("准备阶段尚无停稳依据，取消本次启动")
                return True
            return False
        if key!="pause":
            _front(_peer(conn),msg.get("tty"))
            _front(self.pid,self.tty)
            if (not 0<=time.monotonic_ns()//1_000_000-s["stamp_ms"]<=cfg.control_age_ms or
                (msg.get("pause"),msg.get("segment"))!=(s["pause_id"],s["segment_id"])):
                return False
        if key=="rearm" and not (v["name"]=="stream" and s["state"]=="IDLE" and not s["armed"] and s["neutral"]):
            return False
        if key=="resume":
            if (s["state"]!="PAUSED" or not s["can_resume"] or not s.get("offer")
                    or self.resumed==s["offer"] or msg.get("offer")!=s["offer"]):
                return False
            if s.get("human_required") and msg.get("manual") is not True:
                return False
            self.resumed = s["offer"]
        _send(self.worker,key=KEYS[key],pause=s["pause_id"],segment=s["segment_id"],stamp=s["stamp_ms"],offer=s.get("offer"))
        v["requested"] = key
        return True

    def handle(self, conn, first=False):
        _peer(conn)
        msg = _recv(conn)
        op = msg["op"]
        if op=="begin":
            _require(not self.temporary or first,"临时服务已占用")
            self.open_scope(conn,msg["tty"])
        elif op=="submit":
            if self.scope:
                _require(_peer(conn)==self.script_pid and msg.get("script")==self.script and
                         self.view["phase"]=="BETWEEN" and not self.stopped, "BUSY、步骤间暂停或本轮已结束")
                _front(self.script_pid,self.script_tty)
            else:
                _require(not msg.get("script") and (not self.temporary or first), "临时服务已占用或脚本失效")
            self.submit(conn,msg["spec"],msg.get("tty"))
        elif op=="status":
            _send(conn,view=self.view)
        elif op=="shutdown":
            _require(not self.scope and not self.process and self.view["release_confirmed"] and _clear(), "占用中或交还未确认")
            self.quit = True
            _send(conn,ok=True)
        else:
            _require(op in KEYS, "未知工位操作")
            if self.scope and not self.process:
                _send(conn,ok=msg.get("job")==self.view["job"] and self.between(op,_peer(conn),msg.get("script")))
            else:
                _send(conn,ok=self.control(msg,conn))

    def _client_event(self):
        msg = _recv(self.owner)
        _require(msg["job"]==self.view["job"],"作业不符")
        if "pulse" in msg:
            _require(0<=time.monotonic()-msg["pulse"]<TIMEOUT,"心跳过期")
            self.last_owner = msg["pulse"]
        elif "grant" in msg:
            _front(self.pid,self.tty)
            _require(self.challenge and self.challenge==msg["grant"] and not self.permitted
                     and time.monotonic_ns()<self.challenge["expires_ns"]
                     and self.view["requested"]!="cancel" and time.monotonic()-self.last_owner<TIMEOUT,
                     "授权失效")
            _send(self.worker,grant=self.challenge)
            self.permitted = True
            self.view.update(phase="AUTHORIZED")
        else:
            self.cancel("授权被拒绝")

    def _work_event(self):
        msg = _recv(self.worker)
        _require(self.result is None,"终态重复")
        if "challenge" in msg:
            _require(self.challenge is None and self.tty and self.owner and self.view["requested"]!="cancel",
                     "授权不可用")
            self.challenge = msg["challenge"]
            self.view.update(phase="REVIEW")
            _send(self.owner,challenge=self.challenge)
        elif "snapshot" in msg:
            _require(self.permitted,"未授权的活动状态")
            s = msg["snapshot"]
            self.view.update(snapshot=s,phase=s["state"])
        else:
            self.result = msg["result"]
            _send(self.worker,received=True)
            self.view.update(phase="CLEANUP")

    def tick(self, ready):
        if self.scope:
            try:
                _front(self.script_pid,self.script_tty)
                if self.scope in ready:
                    _require(_recv(self.scope).get("op")=="end","脚本连接异常")
                    _send(self.scope,ok=True)
                    self.end_scope()
            except (EOFError,OSError,ValueError,RuntimeError,TypeError):
                self.stopped = True
                self.end_scope()
        if not self.process:
            return
        if self.owner in ready:
            try:
                self._client_event()
            except (EOFError,OSError,ValueError,RuntimeError,KeyError,TypeError):
                self.owner.close()
                self.owner = None
                self.cancel("所有者已失联")
        now = time.monotonic()
        if self.worker and now>=self.next_beat and not self.result and self.view["requested"]!="cancel":
            try:
                if self.tty:
                    _front(self.pid,self.tty)
                _require(now-self.last_owner<TIMEOUT,"所有者心跳超时")
                _send(self.worker,pulse=now)
            except (OSError,ValueError,TypeError,RuntimeError):
                self.cancel("终端失焦、心跳或监督通信失效")
            self.next_beat = now+BEAT
        if self.worker in ready:
            try:
                self._work_event()
            except (EOFError,OSError,ValueError,RuntimeError,KeyError,TypeError):
                self.worker.close()
                self.worker = None
        if self.worker is None and self.process.poll() is not None:
            self.finish()

    def finish(self):
        result = self.result or dict(status="FAILED",message="执行进程未提交终态",evidence_complete=False)
        try:
            _require(self.process.returncode==0 and result.get("release_confirmed") is True
                     and not os.path.lexists(DATA/".track-owner"),"缺少本次交还证据")
            _receipt(self.token)
            (DATA/".station.pending").unlink()
            _sync_dir()
        except (OSError,RuntimeError) as exc:
            result.update(status="FAILED",release_confirmed=False,
                          message=f"{result.get('message','')} {exc}".strip())
        if result["status"] in SUCCESS and self.view["requested"]=="cancel":
            result.update(status="CANCELLED",message=self.view.get("reason","已取消"))
        self.view.update(active=False,phase=result["status"],result=result,
                         release_confirmed=result["release_confirmed"],evidence_complete=result["evidence_complete"])
        if self.owner:
            try:
                _send(self.owner,result=result)
                # SOCK_SEQPACKET 关闭时若仍有未读心跳，客户端可能收到 ECONNRESET。
                # 仅在执行器已退出后等待客户端收到结果并关闭写端。
                deadline = time.monotonic()+TIMEOUT
                while True:
                    remaining = deadline-time.monotonic()
                    if remaining<=0 or not select.select([self.owner],[],[],remaining)[0]:
                        break
                    if not self.owner.recv(MAX_PACKET):
                        break
            except OSError:
                pass
            self.owner.close()
        self.owner = self.process = None
        if self.scope:
            self.stopped = result["status"] not in SUCCESS or (result["status"]=="CHECKED" and
                any(r["status"]!="PASS" for r in result["report"]["rows"].values()))
            self.view.update(active=True,phase="BLOCKED" if self.stopped else "BETWEEN",
                             job=secrets.token_hex(12),snapshot=None,requested=None)
        elif self.temporary:
            self.quit = True

    def run(self, listener, initial):
        self.temporary = initial is not None
        waiting = {initial:time.monotonic()} if initial else {}
        try:
            while not self.quit:
                inputs = [listener,*waiting]+[x for x in (self.owner,self.worker,self.scope) if x]
                ready = select.select(inputs,[],[],BEAT/2)[0]
                self.tick(ready)
                if self.quit:
                    break
                if listener in ready:
                    conn,_ = listener.accept()
                    conn.setblocking(False)
                    if len(waiting)<32:
                        waiting[conn] = time.monotonic()
                    else:
                        conn.close()
                for conn,at in list(waiting.items()):
                    if conn not in ready and time.monotonic()-at < cfg.first_status_ms/1000:
                        continue
                    del waiting[conn]
                    try:
                        if conn in ready:
                            self.handle(conn,conn is initial)
                    except (EOFError,OSError,ValueError,RuntimeError,KeyError,TypeError,RecursionError) as exc:
                        try:
                            _send(conn,error=str(exc))
                        except OSError:
                            pass
                    if conn is not self.owner and conn is not self.scope:
                        conn.close()
                        if conn is initial:
                            self.quit = True
                    if self.quit:
                        break
        finally:
            for conn in [*waiting,self.owner,self.worker,self.scope]:
                if conn:
                    conn.close()


def serve(fd=-1):
    """空闲时只持工位预约，不加载设备 SDK，不登录。"""
    address = DATA/".station.sock"
    with _lease() as lease, socket.socket(socket.AF_UNIX,socket.SOCK_SEQPACKET) as listener:
        # bind 后地址已可见，但尚不能连接。监听就绪后才发布，绝不覆盖同名文件。
        staging = DATA/".station.bind"
        listener.bind(str(staging))
        identity = staging.lstat()
        try:
            staging.chmod(0o600)
            listener.listen(16)
            os.link(staging, address, follow_symlinks=False)
            staging.unlink()
            first = socket.socket(fileno=fd) if fd>=0 else None
            _Service(lease).run(listener,first)
        finally:
            for path in (address, staging):
                try:
                    if os.path.samestat(identity,path.lstat()):
                        path.unlink()
                except FileNotFoundError:
                    pass


def _connect():
    path = DATA/".station.sock"
    info = path.lstat()
    _require(stat.S_ISSOCK(info.st_mode) and info.st_uid==os.geteuid() and not info.st_mode & 0o077,
             "服务地址不可信")
    conn = socket.socket(socket.AF_UNIX,socket.SOCK_SEQPACKET)
    try:
        conn.settimeout(cfg.first_status_ms/1000)
        conn.connect(str(path))
        _peer(conn)
        return conn
    except BaseException:
        conn.close()
        raise


def _request(op, **args):
    with _connect() as conn:
        _send(conn,op=op,**args)
        return _recv(conn)


def status():
    try:
        return _request("status")["view"]
    except FileNotFoundError:
        return dict(online=False,active=False,phase="OFFLINE",snapshot=None,
                    release_confirmed=None,unresolved=not _clear())


def _control(op, job, s=None):
    msg = dict(job=job)
    if op not in ("pause","cancel"):
        if not s:
            return False
        msg.update(tty=foreground(),pause=s["pause_id"],segment=s["segment_id"],offer=s.get("offer"))
        if op=="resume" and s.get("human_required"):
            if not s["can_resume"]:
                return False
            confirm_y(f"作业 {job}，暂停 {s['pause_id']}，核对净空并恢复本段",
                      expires_ns=time.monotonic_ns()+cfg.station_confirm_ms*1_000_000)
            msg["manual"] = True
    return _request(op,**msg)["ok"]


class JobError(RuntimeError):
    def __init__(self, result):
        self.result = result
        super().__init__(result.get("message") or result["status"])


class Job:
    """一个所有者连接对应一项作业。确认只发生在发起端，wait 不发出命令。"""
    def __init__(self, conn, child, spec, tty, script):
        self._conn,self._child = conn,child
        self._done = threading.Event()
        self._result = None
        try:
            _send(conn,op="submit",spec=spec,tty=tty,script=script)
            self.id = _recv(conn)["accepted"]
            conn.settimeout(None)
            threading.Thread(target=self._pulse,daemon=True).start()
            # 只有主线程可读交互终端。已授权后立即交还调用方，运动异步执行。
            event = _recv(conn)
            if "challenge" in event:
                permit = event["challenge"]
                _require(tty and foreground()==tty,"终端身份变更")
                confirm_y(permit["action"],expires_ns=permit["expires_ns"])
                _require(foreground()==tty and time.monotonic_ns()<permit["expires_ns"],"授权失效")
                _send(conn,job=self.id,grant=permit)
                threading.Thread(target=self._receive,daemon=True).start()
            else:
                self._finish(event["result"])
        except EOFError as exc:
            self._close()
            raise RuntimeError("工位服务未受理或已退出，核对占用，禁止重试接管") from exc
        except BaseException:
            self._close()
            raise

    def _pulse(self):
        while not self._done.wait(BEAT):
            try:
                _send(self._conn,job=self.id,pulse=time.monotonic())
            except OSError:
                break

    def _close(self):
        self._done.set()
        self._conn.close()
        if self._child:
            threading.Thread(target=self._child.wait,daemon=True).start()

    def _finish(self, result):
        # 写方向 EOF 是本轮结果的收讫通知，随后的心跳不再写入。
        try:
            self._conn.shutdown(socket.SHUT_WR)
        except OSError:
            pass
        if self._child:
            try:
                self._child.wait(timeout=TIMEOUT)
                self._child = None
            except subprocess.TimeoutExpired:
                pass
        self._result = result
        self._close()

    def _receive(self):
        try:
            self._finish(_recv(self._conn)["result"])
        except Exception as exc:
            self._finish(dict(status="FAILED",message=f"任务通信失效 {exc}",
                              release_confirmed=False,evidence_complete=False))

    def snapshot(self):
        if self._done.is_set():
            return {}
        view = status()
        return (view["snapshot"] or {}) if view.get("job")==self.id else {}

    def pause(self):
        return not self._done.is_set() and _control("pause",self.id)

    def resume(self, snapshot=None):
        return not self._done.is_set() and _control("resume",self.id,self.snapshot() if snapshot is None else snapshot)

    def cancel(self):
        return not self._done.is_set() and _control("cancel",self.id)

    def result(self):
        return self._result

    def wait(self, timeout=None):
        try:
            if not self._done.wait(timeout):
                raise TimeoutError("等待超时，任务未自动重发或交还")
        except KeyboardInterrupt:
            self.cancel()
            raise
        if self._result["status"] not in SUCCESS or not self._result["release_confirmed"]:
            raise JobError(self._result)
        return self._result


class _Device:
    def __init__(self, robot, group):
        self.robot,self.group = robot,group

    @property
    def gripper(self):
        _require(self.group in ("left","right"),"请选择夹爪侧")
        return _Device(self.robot,self.group+"_grip")

    def check(self):
        return self.robot.check(self.group)

    def state(self):
        view = self.robot.status()
        snap = view.get("snapshot") if view.get("active") else None
        data = snap.get(self.group) if snap and self.group in ("left","right") else None
        valid = bool(data and 0<=time.monotonic_ns()-data["first_seen_ns"]<cfg.telemetry_age_ms*1000000)
        return dict(source="EDG",valid=valid,sample=data)

    def _read(self, field, unit, convert=1.0):
        state = self.state()
        sample = state.pop("sample")
        value = [x*convert for x in sample[field]] if state["valid"] else None
        return dict(state,unit=unit,value=value,first_seen_ns=sample["first_seen_ns"] if sample else None)

    def joints(self):
        import math
        return self._read("q_rad","deg",180/math.pi)

    def tcp(self):
        return self._read("tcp_mm","base_link mm")

    def wrench(self):
        return self._read("wrench","N / N·m")

    def _motion(self, name, **kw):
        _require(self.group in ("left","right","arms"),"设备不支持机械臂运动")
        return self.robot.run(name,side="both" if self.group=="arms" else self.group,**kw)

    def follow(self, path, **kw):
        return self._motion("follow",path=path,**kw)

    def move_relative(self, path, **kw):
        return self._motion("move_relative",path=path,**kw)

    def hold(self, **kw):
        return self._motion("hold",**kw)

    def stream(self, hand, **kw):
        return self._motion("stream",hand=hand,**kw)


class Robot:
    """connect 只连接现有服务。Robot() 也可在确无所有者时临时运行。"""
    def __init__(self, *, resident=False):
        self.resident = resident
        self._script = None
        for name in ("left","right","arms","base","cameras","zone"):
            setattr(self,name,_Device(self,"camera" if name=="cameras" else name))

    @classmethod
    def connect(cls):
        _require(status()["online"],"工位服务离线")
        return cls(resident=True)

    @staticmethod
    def status():
        return status()

    @staticmethod
    def shutdown():
        return _request("shutdown")["ok"]

    def check(self, group="core", *, zone=None):
        from .station import Report, Finding, GROUPS
        _require(group in GROUPS, "未知设备组")
        if not self._script and status()["active"]:
            return Report(group,{name:Finding("SKIPPED","作业占用中，未重新登录或读取输入，请查看 status")
                                 for name in GROUPS[group]})
        try:
            report = self.run("check",group=group,zone=zone).wait()["report"]
        except JobError as exc:
            if "report" not in exc.result:
                raise
            report = exc.result["report"]
            for row in report["rows"].values():
                row.update(device_status="")
                if row["status"]!="FAIL":
                    row.update(status="UNKNOWN", reason="本次会话交还未核实")
        return Report(report["group"],{name:Finding(**row) for name,row in report["rows"].items()})

    def run(self, name, **options):
        for key in ("zone","hand"):
            if options.get(key) is not None:
                _require(isinstance(options[key], (str, Path)) and str(options[key]).strip(), "输入路径不能为空")
                options[key] = os.path.abspath(options[key])
        for key in ("path","grasp"):
            if isinstance(options.get(key),(str,Path)):
                options[key] = json.loads(Path(options[key]).read_text(encoding="utf-8-sig"),
                                          object_pairs_hook=unique_fields)
        spec = _validate(dict(name=name,**options))
        tty = None if name=="check" else foreground()
        conn,child = self._open()
        return Job(conn,child,spec,tty,self._script)

    def _open(self):
        child = None
        try:
            conn = _connect()
        except FileNotFoundError:
            _require(not self.resident and _clear() and not os.path.lexists(DATA/".station.sock"),
                     "服务不可用或存在未核实交还")
            conn,b = socket.socketpair(socket.AF_UNIX,socket.SOCK_SEQPACKET)
            conn.settimeout(cfg.first_status_ms/1000)
            with b:
                child = subprocess.Popen(_command("serve",b.fileno()),cwd=ROOT,pass_fds=(b.fileno(),),
                                         start_new_session=True,stdin=subprocess.DEVNULL)
        return conn,child

    @contextmanager
    def task(self):
        """给顺序脚本保留本轮所有权。步骤逐次受理，暂停期间不缓存下一条动作。"""
        _require(not self._script,"禁止嵌套申请工位")
        tty = foreground()
        conn,child = self._open()
        bound = Robot(resident=True)
        try:
            _send(conn,op="begin",tty=tty)
            bound._script = _recv(conn)["script"]
            yield bound
        finally:
            try:
                if bound._script:
                    _send(conn,op="end")
                    _recv(conn)
            finally:
                conn.close()
                if child:
                    threading.Thread(target=child.wait,daemon=True).start()

    def _between(self,op):
        view=status()
        return _request(op,job=view.get("job"),script=self._script)["ok"]

    def pause(self):
        return self._between("pause")

    def resume(self):
        return self._between("resume")

    def cancel(self):
        return self._between("cancel")



def _preview(args):
    from tasks.grasp_demo import STAGES, make_path
    from .external_path import peak_mm_s
    path = make_path(args.grasp, speed_mm_s=args.speed_mm_s)
    knots = path["knots"]
    print("grasp_demo 空载演示，未连接设备。双臂同步，不操作夹爪。")
    print("时间 ms  动作      左 / 右 TCP (base_link, mm)                         相对偏航")
    for stage, (stamp, left, right), yaw in zip(STAGES, knots, path["yaw_deg"]):
        coords = "  ".join("({:8.3f}, {:8.3f}, {:8.3f})".format(*p) for p in (left,right))
        print(f"{stamp:7d}  {stage}\t{coords}  {yaw:+7.3f}°")
    print(f"标称时长 {knots[-1][0] / 1000:.3f} s，规划峰速 {peak_mm_s(knots):.2f} mm/s")
    return 0


def cli(argv):
    parser = argparse.ArgumentParser(prog="main.py", allow_abbrev=False,
        description="Robot130 工位。无参数只显示帮助。preview 离线查看，check 会读取设备。",
        epilog="serve 常驻服务，status 查看状态，shutdown 仅空闲时退出。pause 请求暂停，normal 解除人工限制，resume 须有新的恢复许可。")
    sub = parser.add_subparsers(dest="op",required=True)
    for op in ("serve","status","shutdown","rt",*KEYS):
        sub.add_parser(op,allow_abbrev=False)
    base = sub.add_parser("base",allow_abbrev=False,help="显式向底盘发送停止请求")
    base.add_argument("action",choices=("stop",))
    for op, help_text in (("preview","离线预览九点轨迹"),("run","提交一次空载双臂抓取作业")):
        r = sub.add_parser(op,allow_abbrev=False,help=help_text)
        r.add_argument("name",choices=("grasp_demo",))
        if op=="run":
            r.add_argument("--start",choices=("current","preset"),
                           help="current 从当前位置跑，preset 先定姿移到原起点。省略时仅核对原起点，不自动移位")
            r.add_argument("--zone",help="如另用区域监控，指定本次专用 FIFO。指定后必须持续有效")
        r.add_argument("--grasp",type=Path,help="双臂抓取点 JSON，省略时使用空载示例")
        r.add_argument("--speed-mm-s",type=float,default=cfg.plan_speed_mm_s,
                       help=f"请求峰速，默认及上界 {cfg.plan_speed_mm_s:g} mm/s")
    from .station import GROUPS
    c = sub.add_parser("check",allow_abbrev=False,help="默认只读检查系统和双臂，all 显式检查整机")
    c.add_argument("group",nargs="?",default="core",choices=tuple(GROUPS))
    c.add_argument("--zone")
    c.add_argument("--detail",action="store_true")
    for name in ("up","down","init-grippers"):
        d = sub.add_parser(name,allow_abbrev=False)
        d.add_argument("group",choices=("left","right","arms"))
        if name=="up":
            d.add_argument("--sensor-on",action="store_true")
    if not argv:
        parser.print_help()
        return 0
    args = parser.parse_args(argv)
    op = args.op
    if op=="preview":
        return _preview(args)
    if op=="rt":
        from .trajectory import prepare_realtime
        prepare_realtime()
        return 0
    if op=="base":
        from .station import stop_base
        stop_base()
        return 0
    robot = Robot()
    if op=="serve":
        return serve()
    if op=="status":
        print(json.dumps(status(),ensure_ascii=False,indent=2))
        return 0
    if op=="shutdown":
        robot.shutdown()
        return 0
    if op=="check":
        return robot.check(args.group,zone=args.zone).display(args.detail)
    if op in KEYS:
        view = status()
        accepted = view["active"] and _control(op,view["job"],view["snapshot"])
        print("已受理，执行状态见 status" if accepted else "未受理")
        return 0 if accepted else 1
    if op=="run":
        options = dict(zone=args.zone,speed_mm_s=args.speed_mm_s,start=args.start)
        if args.grasp:
            options["grasp"] = args.grasp
        job = robot.run(args.name,**options)
    else:
        options = dict(sensor_on=args.sensor_on) if op=="up" else {}
        job = robot.run(op,group=args.group,**options)
    print(f"Job {job.id} 已受理")
    result = job.wait()
    print(result["status"],result.get("devices",""),"交还已核实")
    return 0
