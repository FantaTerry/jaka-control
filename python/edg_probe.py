"""离线复核双柜观测记录。实机 EDG 观测尚未登记，禁止旧入口自行接管。"""
import csv
import hashlib
import json
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
COUNT = 4000
SIDES = ("left", "right")


def require(ok, message):
    if not ok:
        raise RuntimeError(message)


def verify_build():
    manifest = ROOT / "build/edg_probe.sha256"
    seen = set()
    for line in manifest.read_text(encoding="ascii").splitlines():
        sha, name = line.split("  ", 1)
        f = ROOT / name
        require(f.is_relative_to(ROOT) and f.resolve() == f and f.is_file() and
                hashlib.sha256(f.read_bytes()).hexdigest() == sha, "观测构建不匹配 " + name)
        seen.add(name)
    require({"build/edg_probe", "build/edg_probe.imports", "src/field.cpp", "src/site.hpp",
             "src/edg_evidence.hpp", "vendor/lib/libjakaAPI.so", "build_feedback.sh",
             "python/edg_link.py", "python/jaka_edg.py", "python/safety.py", "python/runlog.py"} <= seen,
            "独立观测构建清单不全")
    imports = (ROOT / "build/edg_probe.imports").read_text(encoding="ascii")
    require("::edg_init(" in imports and "::edg_get_stat(" in imports and
            not any(s in imports for s in ("::servo_", "::edg_servo_", "::enable_robot",
                                          "::disable_robot", "::power_", "::set_", "::motion_abort")),
            "观测程序 SDK 导入不符合仅反馈约束")


def _fields(path):
    return dict(l.split("=",1) for l in path.read_text().splitlines() if "=" in l)


def _inspect(directory, side):
    folder = directory/side
    info = _fields(folder/"summary.txt")
    require(info["side"] == side and info["program"] == "edg_probe", "观测摘要身份不符")
    with (folder/"frames.csv").open() as f:
        rows = list(csv.DictReader(f))
    good = [r for r in rows if r["committed"] == "1"]
    details = dict(summary=info, count=len(good))
    if rows and rows[-1]["committed"] != "1":
        r = rows[-1]
        details["failure"] = {k:r.get(k) for k in ("slot","read_stage","read_last_result",
                "read_start_delay_ns","read_elapsed_ns","read_overrun_ns","polls","repeats",
                "crossed","prev_ctrl_c","c")}
    checks = dict(result="stopped",reason="capture_complete",committed=str(COUNT),
                  send_attempts="0",send_rc_zero="0",servo_off_rc="-99999",edg_off_rc="0",
                  logout_rc="0",uncertain="0",interrupted="0",postcheck="1",first_saved_slot="0")
    valid = all(info.get(k)==v for k,v in checks.items()) and len(good)==len(rows)==COUNT
    due, stamp, prev = [], [], None
    delays, drifts = [], []
    for i,r in enumerate(good):
        host, target = int(r["frame_ns"]), int(r["due_ns"])
        counter = int(r["c"])
        delta = host-target
        valid &= (int(r["slot"])==i and r["read_stage"]=="fresh" and r["read_last_result"]=="new"
                  and 0<=delta<=2_000_000 and int(r["read_overrun_ns"])==0
                  and all(int(r[k])==0 for k in ("rc_stat","rc_pre","rc_post","send_ns","done_ns"))
                  and int(r["rc_send"])==-99999 and r["s"]==r["s0"] and r["ns"]==r["ns0"]
                  and r["c"]==r["c0"] and (prev is None or
                  ((counter-prev)%256==1 and target-due[-1]==8_000_000)))
        prev=counter
        due.append(target)
        stamp.append(host)
        delays.append(delta)
        drifts.append(math.hypot(*(float(r["measured_mm_"+k]) for k in "xyz")))
    if good:
        details.update(max_read_ms=max(delays)/1e6, p99_read_ms=sorted(delays)[int((len(delays)-1)*.99)]/1e6,
                       max_drift_mm=max(drifts), repeated_slots=sum(int(r["repeats"])!=0 for r in good))
        valid &= max(drifts)<=.20
    if (folder/"rx.txt").is_file():
        details["socket"] = _fields(folder/"rx.txt")
        with (folder/"rx.csv").open() as f:
            rx=list(csv.DictReader(f))
        if not valid and rx:
            details["last_rx"]=rx[-1]
    details["pass"] = valid
    return details,due,stamp


def _network(path):
    with path.open() as f:
        data = [json.loads(line) for line in f]
    if not data or not all(isinstance(row, dict) for row in data):
        raise ValueError("网络计数记录缺失或格式异常")
    result = dict(samples=len(data), partial=sum(r.get("status")!="ok" for r in data))
    for k in ("udp_InErrors","udp_RcvbufErrors","udp_InCsumErrors","eno1_rx_dropped",
              "eno1_rx_missed_errors","eno1_rx_errors","eno1_rx_fifo_errors"):
        a,b=data[0].get(k),data[-1].get(k)
        result[k+"_delta"]=b-a if None not in (a,b) and b>=a else None
    for s in SIDES:
        bound = [r for r in data if r.get(s+"_socket_count")==1]
        if bound and len({r[s+"_inodes"] for r in bound})==1:
            result[s+"_max_queue"]=max(r[s+"_rx_queue"] for r in bound)
            result[s+"_last_drops"]=bound[-1][s+"_drops"]
    return result


def audit(directory):
    result = {"session": directory.name}
    arms = {}
    for side in SIDES:
        try:
            result[side],due,stamp = _inspect(directory,side)
            arms[side] = due,stamp
        except (OSError,KeyError,TypeError,ValueError,RuntimeError,csv.Error) as exc:
            result[side] = {"pass": False, "error":str(exc)}
    if len(arms)==2:
        a,b=arms["left"],arms["right"]
        result["same_slots"] = a[0]==b[0]
        result["max_pair_skew_ms"] = max((abs(x-y) for x,y in zip(a[1],b[1])),default=0)/1e6
    result["pass"] = (all(result[s]["pass"] for s in SIDES) and result["same_slots"]
                      and result["max_pair_skew_ms"]<=2)
    try:
        result["network"]=_network(directory/"network.jsonl")
    except (OSError,KeyError,TypeError,ValueError) as exc:
        result["network_error"]=str(exc)
    return result


def observe(*, authorized=False):
    raise RuntimeError("独立 EDG 观测未登记为工位作业，不能通过旧授权启停设备")
