"""Offline JAKA S5 evidence. No SDK, network, session generation or device commands.

The optional cabinet CSV is a normalized export, not a native file format.
s, ns and c must identify the EDG frame itself. Host time, sample order and
nearest timestamps cannot establish this identity. Missing data stays blank.
"""
import argparse
import configparser
import csv
from math import cos, degrees, dist, hypot, isfinite, sin, trunc
from pathlib import Path
from statistics import median

SIDES = ("left", "right")
AXES = tuple(tuple(f"j{n}_{k}" for k in ("target_rad", "actual_rad", "actual_rad_s"))
             for n in range(1, 7))
JOINTS = range(1, 7)
FITS = tuple((lag, n) for lag in (3, 4) for n in (1, 2))
PERIOD = 8_000_000  # 固定协议周期（ns），不能用来代替实测间隔
TICK = PERIOD/1e9
STAMP_TOLERANCE_NS = 2_000_000  # 仅旧版非快照归档按柜时 8 ± 2 ms 判断相邻帧


def recorded_sides(session):
    """Only an explicit TRACK-4 selection can declare a one-arm archive."""
    declared = SIDES
    ticket = session/"track.txt"
    header = None
    if ticket.is_file():
        with ticket.open("rb") as f:
            line = f.readline(1024)
            if line.startswith(b"TRACK-4 "):
                header = line.decode("ascii").split()
                if len(header) != 9 or header[6] not in (*SIDES, "both") or not (
                        header[-1] == "Y" or header[2] == "track_live" and header[6] == "both" and
                        header[-1] in ("Y-W9-L", "Y-W9-R", "Y-W9-LR")):
                    raise ValueError("归档授权格式或活动侧不符")
                selection = header[6]
                declared = SIDES if selection == "both" else (selection,)
                force = f.readline(1024).split()
                plan = f.readline(1024).decode("ascii").split()
                if (len(force) != 6*len(declared) or len(plan) != 5 or
                        plan[:2] != ["V2", selection]):
                    raise ValueError("归档预载、轨迹与活动侧不符")
    present = tuple(s for s in SIDES if (session/s).exists())
    if present != declared:
        raise ValueError("归档缺失活动侧或包含未选侧，不能按现存目录降级")
    for side in declared:
        keys = {}
        for line in (session/side/"summary.txt").read_text().splitlines():
            k, sep, value = line.partition("=")
            if sep and k in ("selection", "side", "program", "config_sha256", "active_committed"):
                if k in keys:
                    raise ValueError("归档侧别或配置字段重复")
                keys[k] = value
        if keys.get("side") != side:
            raise ValueError("归档摘要侧别不符")
        if header:
            if (keys.get("selection") != header[6] or keys.get("program") != header[2] or
                    keys.get("config_sha256") != header[7] or "active_committed" not in keys):
                raise ValueError("归档授权与活动侧摘要不符")
        elif keys.get("selection", "both") != "both" or "active_committed" in keys:
            raise ValueError("新归档缺少对应的活动侧授权")
    return declared


def check_unpaired(row):
    for key in ("sync_peer_ns", "paired_committed", "send_skew_ns", "peer_frame_ns",
                "peer_first_seen_ns", "peer_ctrl_s", "peer_ctrl_ns", "peer_ctrl_c",
                "self_minus_peer_read_ns"):
        if row.get(key):
            raise ValueError(f"单侧记录包含对侧字段 {key}")


def finite(s):
    v = float(s)
    if not isfinite(v):
        raise ValueError("数据包含非有限数")
    return v


def read_csv(path, fields):
    if path.name in ("frames.csv", "feedback.csv") and not path.exists():
        raise ValueError(f"缺少 {path}。正常会话须预先设置 JAKA_RECORD=1，已结束的帧无法补录")
    with path.open(encoding="utf-8-sig", newline="") as f:
        rows = csv.DictReader(f, strict=True)
        header = rows.fieldnames or []
        missing = set(fields) - set(header)
        if missing or len(set(header)) != len(header):
            raise ValueError(f"{path} 缺列或重名列 {sorted(missing)}")
        for r in rows:
            if None in r or None in r.values():
                raise ValueError(f"{path} 第 {rows.line_num} 行列数不符")
            yield r


def key(r, suffix=""):
    s, ns, c = (int(r[v+suffix]) for v in ("s", "ns", "c"))
    if s <= 0 or not 0 <= ns < 10**9 or not 0 <= c < 256:
        raise ValueError("无效的柜端时间或序号")
    return s * 10**9 + ns, c


def cabinet(path, side):
    records = {}
    last = -1
    for r in read_csv(path, ("side", "s", "ns", "c")):
        t, seq = key(r)
        if r["side"] != side or t <= last:
            raise ValueError(f"{path} 侧别错误、时间倒序或重复")
        axes = {j: axis for j, axis in enumerate(AXES, 1) if any(k in r for k in axis)}
        if len(axes) not in (1, 6) or any(k not in r for axis in axes.values() for k in axis):
            raise ValueError(f"{path} 请给一个关节的完整三列或全六轴 18 列")
        source = int(r["consumed_slot"]) if r.get("consumed_slot") else None
        if source is not None and source < 0:
            raise ValueError(f"{path} 无法确认消费拍号时请留空")
        records[t, seq] = {j: tuple(finite(r[k]) for k in axis) for j, axis in axes.items()}, source
        last = t
    if not records:
        raise ValueError(f"{path} 无数据")
    return records


def tcp(q, dq):
    """Mirror src/tcp_limits.hpp for rejected rows with blank or zero metrics."""
    links = ((0, -.22535, 120.15, 0), (0, 0, 0, 1.5708), (430, 0, 0, 0),
             (368.5, 0, -114, 0), (0, -113.5, 0, 1.5708), (.26137, 117.5, .25782, -1.5708))
    R = [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]]
    p, v, w = [0.]*3, [0.]*3, [0.]*3

    def shift(x, y, z):
        d = [a*x + b*y + c*z for a, b, c in R]
        for i in range(3):
            p[i] += d[i]
            a, b = (i+1) % 3, (i+2) % 3
            v[i] += w[a]*d[b] - w[b]*d[a]

    def rotate(a, b, angle):
        c, s = cos(angle), sin(angle)
        for row in R:
            row[a], row[b] = c*row[a] + s*row[b], c*row[b] - s*row[a]

    for (x, y, z, roll), angle, speed in zip(links, q, dq):
        shift(x, y, z)
        rotate(1, 2, roll)
        for i in range(3):
            w[i] += R[i][2]*speed
        rotate(0, 1, angle)
    shift(0, 0, 180)
    return p, hypot(*v)


def fit(dq, cmd, i, n):
    # Two increments over ONE period is an anomaly hypothesis, not a velocity.
    if any(j not in cmd for j in range(i-n, i+1)) or cmd[i] == cmd[i-n]:
        return None
    estimate = (trunc(degrees(a-b)*1000/TICK)/1000 for a, b in zip(cmd[i], cmd[i-n]))
    return int(max(abs(degrees(d)-x) for d, x in zip(dq, estimate)) < 1e-8)


def six(r, field):
    return tuple(finite(r[field+str(j)]) for j in range(1, 7))


def compare_cabinet(row, trace, t, seq, q, dq, prev, cmd):
    axes, source = trace[t, seq]
    row["cabinet_matched"] = 1
    if source is not None:
        if source >= row["slot"] or source not in cmd:
            raise ValueError(f"拍 {row['slot']} 对应的柜端消费拍 {source} 无历史实发记录")
        row.update(cab_consumed_slot=source, cab_consumed_lag_slots=row["slot"]-source)
    previous = trace.get((prev["t"], prev["c"])) if prev and row["adjacent"] else None
    for j, (goal, actual, rate) in axes.items():
        for k, val in zip(AXES[j-1], (goal, actual, rate)):
            row["cab_"+k] = val
        row[f"cab_j{j}_follow_deg"] = degrees(actual-goal)
        row[f"edg_minus_cab_j{j}_deg"] = degrees(q[j-1]-actual)
        row[f"edg_minus_cab_j{j}_rad_s"] = dq[j-1]-rate
        if source is not None:
            row[f"cab_j{j}_target_minus_sent_deg"] = degrees(goal-cmd[source][j-1])
        if previous:
            # Compare one nominal command period only. No gap interpolation.
            slope = (goal-previous[0][j][0])/TICK
            row[f"edg_minus_cab_j{j}_target_rate_deg_s"] = degrees(dq[j-1]-slope)
    if len(axes) == 6:
        _, angles, rates = zip(*axes.values())
        row.update(cab_tcp_mm_s=tcp(angles, rates)[1],
                   edg_vs_cab_dq_max_deg_s=max(abs(degrees(x-y)) for x, y in zip(dq, rates)),
                   edg_vs_cab_q_max_deg=max(abs(degrees(x-y)) for x, y in zip(q, angles)))
        if previous:
            row["edg_vs_cab_target_rate_max_deg_s"] = max(
                abs(row[f"edg_minus_cab_j{j}_target_rate_deg_s"]) for j in JOINTS)


def archived_window(path):
    # Do not substitute today's config when diagnosing an old session.
    cfg = configparser.ConfigParser(interpolation=None, inline_comment_prefixes=("#",))
    if not cfg.read(path.parent/"tracking.ini", encoding="utf-8-sig"):
        return None
    width = cfg.getint("following", "follow_window", fallback=None)
    if width is not None and width < 1:
        raise ValueError(f"{path} 归档 follow_window 应为正整数")
    return width


def compare_window(rows, width, cmd):
    """Last width adjacent intervals, trapezoids on cabinet times as in FeedbackWindow."""
    if not width or len(rows) <= width:
        return
    window = rows[-width-1:]
    if not all(r.get("adjacent") for r in window[1:]):
        return
    first, end = window[0], window[-1]
    begin, stop = first["slot"], end["slot"]
    end.update(window_start=begin, window_ms=sum(r["ctrl_dt_ms"] for r in window[1:]))
    # A read precedes that slot's send. Use only confirmed sends up to i-1.
    sent = all(k in cmd for k in range(begin-1, stop))
    for j in JOINTS:
        name = f"j{j}_"
        delta = degrees(end[name+"rad"]-first[name+"rad"])
        integral = degrees(sum((a[name+"rad_s"]+b[name+"rad_s"])*b["ctrl_dt_ms"]/2000
                               for a, b in zip(window, window[1:])))
        end[name+"position_delta_deg"] = delta
        end[name+"integrated_deg"] = integral
        end[name+"consistency_deg"] = delta-integral
        if sent:
            end[name+"cmd_delta_deg"] = degrees(cmd[stop-1][j-1]-cmd[begin-1][j-1])
    end["consistency_joint"] = max(JOINTS, key=lambda j: abs(end[f"j{j}_consistency_deg"]))


def compare_target(row, q, target):
    # Replace one angle at a time in FK only. No modified target is sent.
    origin = tcp(target, (0,)*6)[0]
    for j in JOINTS:
        corrected = q[:j-1] + target[j-1:j] + q[j:]
        row[f"j{j}_match_rad"] = target[j-1]
        row[f"j{j}_match_error_deg"] = degrees(q[j-1]-target[j-1])
        row[f"tcp_if_j{j}_matched_mm"] = dist(tcp(corrected, (0,)*6)[0], origin)
    row["match_joint"] = max(JOINTS, key=lambda j: abs(row[f"j{j}_match_error_deg"]))


def analyze(path, trace=None):
    side = path.name
    meta = dict(line.split("=", 1) for line in (path/"summary.txt").read_text().splitlines() if "=" in line)
    if meta["side"] != side or meta["program"] not in ("track_live", "track_shadow"):
        raise ValueError(f"{path} 需要对应侧 track_live 或 track_shadow 记录")
    if (path/"rx.txt").is_file():
        for line in (path/"rx.txt").read_text().splitlines():
            name, sep, value = line.partition("=")
            if sep and name.startswith("phase_"):
                meta[name] = value
    live = meta["program"] == "track_live"
    lock = tuple(map(finite, meta["reference_rad"].split()))
    if len(lock) != 6 or meta["reference_valid"] != "1":
        raise ValueError(f"{path} 无有效锁定关节")
    output, samples, cmd = [], [], {}
    width = archived_window(path)
    timeout_ns = int(meta.get("feedback_timeout_ms", 0))*1_000_000
    first = int(meta["first_saved_slot"])
    start = prev = anchor = None
    fields = ("slot", "rc_pre", "rc_stat", "rc_post", "committed", "frame_ns", "s", "ns", "c")
    for r in read_csv(path/"frames.csv", fields):
        if meta.get("selection") in SIDES:
            check_unpaired(r)
        i = int(r["slot"])
        if i != first + len(output):
            raise ValueError(f"{path} 记录拍号不连续")
        row = dict(side=side, slot=i, committed=int(r["committed"]), valid_sample=0)
        output.append(row)
        if row["committed"] not in (0, 1):
            raise ValueError("无效提交标志")
        if "feedback_reused" in r:
            if r["feedback_reused"] not in ("0", "1"):
                raise ValueError(f"{path} 第 {i} 拍反馈复用标志错误")
            row.update(feedback_reused=int(r["feedback_reused"]), checked_frames=int(r["checked_frames"]),
                       feedback_gap_kind=r["feedback_gap_kind"])
            if r.get("first_seen_ns"):
                row["first_seen_ns"] = int(r["first_seen_ns"])
        if "capture_follow" in r or (not live and "shadow_clock" in r):
            for name in ("capture_follow", "capture_age_ns", "peer_capture_age_ns", "capture_trim_ns",
                         "shadow_clock", "due_ns", "probe_count", "probe_rc", "wake_late_ns",
                         "edge_lo_ns", "edge_hi_ns", "edge_age_ns", "peer_edge_age_ns", "next_trim_ns"):
                if r.get(name):
                    row[name] = int(r[name])
            if len(output) > 1:
                last = output[-2]
                if row["due_ns"] - last["due_ns"] != PERIOD + last.get("next_trim_ns", 0) + last.get("capture_trim_ns", 0):
                    raise ValueError(f"{path} 第 {i} 拍与上拍记录的调时量不符")
        if live and row["committed"]:
            if int(r["rc_send"]) or int(r["send_ns"]) <= 0:
                raise ValueError(f"{path} 已提交拍缺少发令成功记录")
            cmd[i] = six(r, "q_cmd_rad")
            row["send_ns"] = int(r["send_ns"])
            for j in JOINTS:
                row[f"j{j}_sent_rad"] = cmd[i][j-1]
            if start is None and cmd[i] != cmd.get(i-1, lock):
                start = i
        host = int(r["frame_ns"])
        if row.get("feedback_reused"):
            # 该拍的实发目标已存入 cmd。缓存不产生新观测，也不重置前次有效帧。
            if host <= 0 or row["checked_frames"] or key(r) != key(r, "0"):
                raise ValueError(f"{path} 第 {i} 拍复用快照不一致")
            t, seq = key(r)
            if prev and ((t, seq) != (prev["t"], prev["c"]) or six(r, "q_rad") != prev["q"] or
                         six(r, "dq_rad_s") != prev["dq"] or row.get("first_seen_ns") != prev["seen"]):
                raise ValueError(f"{path} 第 {i} 拍复用快照与前一有效帧不同")
            row.update(s=t//10**9, ns=t%10**9, c=seq, frame_ns=host)
            continue
        if (host <= 0 or any(int(r[k]) for k in ("rc_pre", "rc_stat", "rc_post")) or
                r.get("read_last_result") in ("none", "incomplete", "error", "crossed", "repeat") or
                key(r) != key(r, "0")):
            prev = None
            continue
        t, seq = key(r)
        q, dq = six(r, "q_rad"), six(r, "dq_rad_s")
        p, speed = tcp(q, dq)
        row.update(s=t//10**9, ns=t%10**9, c=seq, frame_ns=host, valid_sample=1,
                   sdk_tcp_mm_s=speed, adjacent=0)
        for j in JOINTS:
            row[f"j{j}_rad"] = q[j-1]
            row[f"j{j}_rad_s"] = dq[j-1]
            row[f"j{j}_from_lock_deg"] = degrees(q[j-1]-lock[j-1])
            if i-1 in cmd:
                row[f"j{j}_prior_cmd_error_deg"] = degrees(q[j-1]-cmd[i-1][j-1])
        for k in ("peer_frame_ns", "peer_ctrl_s", "peer_ctrl_ns", "peer_ctrl_c", "self_minus_peer_read_ns"):
            if r.get(k):
                row[k] = int(r[k])
        if anchor is None:
            anchor = host-t
        row["host_minus_ctrl_drift_ms"] = (host-t-anchor)/1e6
        valid = r.get("feedback_valid") != "0"
        if prev:
            dt = t-prev["t"]
            jump = (seq-prev["c"]) % 256
            if "feedback_reused" in r:
                adjacent = jump == 1 and dt > 0 and (not timeout_ns or dt <= timeout_ns)
            else:
                adjacent = jump == 1 and abs(dt-PERIOD) <= STAMP_TOLERANCE_NS
            row.update(seq_step=jump, ctrl_dt_ms=dt/1e6, host_dt_ms=(host-prev["host"])/1e6,
                       adjacent=int(adjacent and prev["valid"] and valid))
            if dt > 0:
                row["position_rate_mm_s"] = dist(p, prev["p"])*1e9/dt
                for j in JOINTS:
                    row[f"j{j}_position_rad_s"] = (q[j-1]-prev["q"][j-1])*1e9/dt
            if jump == 2 and trace and (prev["t"], prev["c"]) in trace and (t, seq) in trace:
                # The skipped counter may wrap. Restrict to this one observed gap.
                row["middle_seq_in_export"] = int(any(prev["t"] < tt < t and (cc+1)%256 == seq for tt, cc in trace))
        if trace and (t, seq) in trace:
            compare_cabinet(row, trace, t, seq, q, dq, prev, cmd)
        samples.append(row)
        compare_window(samples, width, cmd)
        prev = dict(t=t, c=seq, p=p, host=host, q=q, dq=dq, seen=row.get("first_seen_ns"), valid=valid)
        if not live:
            continue
        for lag, steps in FITS:
            row[f"fit_lag{lag}_step{steps}"] = fit(dq, cmd, i-lag, steps)
        if r.get("follow_valid") == "1":
            match = int(r["follow_slot"])
            if match < 0 or match >= i:
                raise ValueError("匹配目标不是历史拍")
            row.update(match_slot=match, lag_slots=i-match, follow_reason=r.get("follow_reason", ""))
            for name in ("follow_mm", "follow_deg", "along_mm", "cross_mm", "follow_warning", "follow_hard", "follow_age_ms",
                         "projected_slot", "projected_lag_ms", "projected_mm", "soft_mm",
                         "projected_along_mm", "projected_cross_mm", "projection_valid"):
                if r.get(name):
                    row[name] = finite(r[name])
            if match in cmd:
                compare_target(row, q, cmd[match])
            if row.get("follow_hard") and i-1 in cmd:
                # Only for a rejected event. Search older targets for geometric
                # proximity, never for a replacement command or acceptance rule.
                distance, slot = min((dist(p, tcp(target, (0,)*6)[0]), k)
                                     for k, target in cmd.items() if k < i)
                row.update(nearest_saved_slot=slot, nearest_saved_mm=distance)
    if not output:
        raise ValueError(f"{path} 无逐拍数据")
    if trace and not any(r.get("cabinet_matched") for r in output):
        raise ValueError(f"{path} 没有与柜端导出完全匹配的 (s,ns,c)，请核对时基和侧别")
    return meta, output, start


def compare_pair(left, right):
    """Validate reciprocal peer keys, never compare clocks belonging to two cabinets."""
    peers = {r["slot"]: r for r in right}
    fields = ("peer_frame_ns", "peer_ctrl_s", "peer_ctrl_ns", "peer_ctrl_c")
    samples = ("frame_ns", "s", "ns", "c")
    paired, mismatch = [], 0
    for a in left:
        b = peers.get(a["slot"])
        if not b or any(not r["valid_sample"] or not all(k in r for k in fields) for r in (a, b)):
            continue
        match = all(x[k] == y[m] for x, y in ((a, b), (b, a)) for k, m in zip(fields, samples))
        a["peer_verified"] = b["peer_verified"] = int(match)
        if not match:
            mismatch += 1
            continue
        a["pair_read_skew_ns"] = b["pair_read_skew_ns"] = abs(a["frame_ns"]-b["frame_ns"])
        if "send_ns" in a and "send_ns" in b:
            a["pair_send_skew_ns"] = b["pair_send_skew_ns"] = abs(a["send_ns"]-b["send_ns"])
        paired.append(a)
    print(f"  双臂同拍互证 {len(paired)} 拍，互记键冲突 {mismatch} 拍。缺任一侧记录的拍不计。")
    if paired:
        peak = max(r["pair_read_skew_ns"] for r in paired)
        sends = [r["pair_send_skew_ns"] for r in paired if "pair_send_skew_ns" in r]
        send = f"{max(sends)/1e6:.6f} ms" if sends else "无双侧实发记录"
        print(f"    主机最大读帧时差 {peak/1e6:.6f} ms，最大发令时差 {send}。不代表柜内同步。")


def describe_joints(rows):
    windows = [r for r in rows if "window_start" in r]
    if windows:
        maxima = [max(abs(r[f"j{j}_consistency_deg"]) for r in windows) for j in JOINTS]
        print("    角度变化与速度积分之差的绝对峰值 (°)　" +
              "　".join(f"J{j} {v:.6f}" for j, v in enumerate(maxima, 1)))
        peak = max(windows, key=lambda r: abs(r[f"j{r['consistency_joint']}_consistency_deg"]))
        j = peak["consistency_joint"]
        prefix = f"j{j}_"
        cmd = peak.get(prefix+"cmd_delta_deg")
        delta = "缺实发记录" if cmd is None else f"{cmd:+.6f}°"
        print(f"    位置与速度积分差最大在 J{j}，拍 {peak['window_start']}–{peak['slot']} "
              f"({peak['window_ms']:.3f} ms)　角度变化 {peak[prefix+'position_delta_deg']:+.6f}°，"
              f"速度积分 {peak[prefix+'integrated_deg']:+.6f}°，差 {peak[prefix+'consistency_deg']:+.6f}°，"
              f"两端前一拍实发目标变化 {delta}")
    else:
        print("    缺归档 follow_window 或连续有效反馈不足，跳过窗口积分")
    last = rows[-1]
    if "match_joint" in last:
        j = last["match_joint"]
        print(f"    末拍匹配 {last['match_slot']}，最大角差 J{j} {last[f'j{j}_match_error_deg']:+.6f}°，"
              f"仅在正解中替换 J{j} 后 TCP 偏差 {last[f'tcp_if_j{j}_matched_mm']:.6f} mm")
        if j != 2:
            print(f"    同拍 J2 偏差 {last['j2_match_error_deg']:+.6f}°，"
                  f"仅在正解中替换 J2 后 TCP 偏差 {last['tcp_if_j2_matched_mm']:.6f} mm")
    if "nearest_saved_slot" in last:
        print(f"    搜索已保存的全部历史实发目标，TCP 最近的是拍 {last['nearest_saved_slot']}，"
              f"偏差 {last['nearest_saved_mm']:.6f} mm（仅几何比较）")


def describe(meta, rows, start):
    label = meta["side"]
    print(f"  {label} {meta['program']} {meta['reason']}　保存 {rows[0]['slot']}–{rows[-1]['slot']} 拍")
    if "feedback_reused" in rows[0]:
        print(f"    独立快照 {sum(r['valid_sample'] for r in rows)} 拍，复用 {sum(r['feedback_reused'] for r in rows)} 拍，"
              f"源缺号 {sum(r['feedback_gap_kind']=='source_gap' for r in rows)} 拍，"
              f"已观测中间帧 {sum(r['feedback_gap_kind']=='observed_between_slots' for r in rows)} 拍")
    if "phase_used" in meta:
        if int(meta["phase_used"]):
            print(f"    启动相位已对齐　估计距 SDK 换帧 {int(meta['phase_nominal_margin_ns'])/1e6:.3f} ms")
        else:
            print("    采集相位使用固定起点或未完成对齐")
    if rows[0].get("capture_follow"):
        pairs = sum("capture_age_ns" in r and "peer_capture_age_ns" in r for r in rows[:-1])
        trim = sum(r["capture_trim_ns"] for r in rows[:-1])
        print(f"    预采调时　保存区间双侧有效 {pairs}/{len(rows)-1} 拍，累计 {trim/1e6:+.4f} ms")
    if rows[0].get("shadow_clock"):
        pairs = [r for r in rows[:-1] if r["committed"] and "edge_age_ns" in r and "peer_edge_age_ns" in r]
        trim = sum(r["next_trim_ns"] for r in rows[:-1])
        print(f"    shadow 调时　保存区间双侧有效 {len(pairs)}/{len(rows)-1} 拍，累计 {trim/1e6:+.4f} ms，"
              f"等待中最大唤醒延迟 {max(r['wake_late_ns'] for r in rows)/1e6:.4f} ms")
        if pairs:
            age = [r["edge_age_ns"]/1e6 for r in pairs]
            print(f"    本侧计划读取距 SDK 估计换帧 {min(age):.3f} 至 {max(age):.3f} ms")
    if "discrete_warnings" in meta:
        pair = (f"　双侧主机最大读帧时差 {finite(meta['peak_read_skew_ms']):.4f} ms"
                if "peak_read_skew_ms" in meta else "")
        print(f"    已提交拍预警　离散 {int(meta['discrete_warnings'])}，实际采用 {int(meta['soft_warnings'])}"
              f"　投影有效 {int(meta['projected_slots'])} 拍{pair}")
    if "postcheck_state" in meta:
        print(f"    停后 {meta['postcheck_state']} / {meta.get('postcheck_detail', '未知')}", end="")
        if "post_error_mm" in meta:
            print(f"　末目标偏差 {finite(meta['post_error_mm']):.4f} mm", end="")
        if "post_nearest_back" in meta:
            print(f"　最近目标回退 {int(meta['post_nearest_back'])} 拍（几何匹配）", end="")
        print()
    if "follow_limit_mm" in meta and rows[-1].get("follow_hard") and "follow_mm" in rows[-1]:
        print(f"    末拍 {rows[-1]['follow_reason']}　TCP 偏差 {rows[-1]['follow_mm']:.6f} mm，"
              f"本轮门限 {finite(meta['follow_limit_mm']):.6f} mm")
    if not rows[0]["slot"]:
        quiet = [r for r in rows if (start is None or r["slot"] < start) and r.get("seq_step") == 1
                 and "position_rate_mm_s" in r]
        if quiet:
            print(f"    起动前/无实发位移　速度换算峰值 {max(r['sdk_tcp_mm_s'] for r in quiet):.3f}，"
                  f"位置差分中位 {median(r['position_rate_mm_s'] for r in quiet):.3f} mm/s")
    else:
        print("    缺前段，无法判定真实起步或静止基线")
    last = rows[-1]
    for prev, r in zip(rows, rows[1:]):
        if r.get("seq_step", 1) != 1:
            msg = f"    拍 {r['slot']}　序号 {prev['c']}→{r['c']}　柜端 {r['ctrl_dt_ms']:.6f} ms，主机 {r['host_dt_ms']:.6f} ms"
            if r.get("feedback_gap_kind") in ("source_gap", "observed_between_slots"):
                msg += "　" + ("源缺号" if r["feedback_gap_kind"] == "source_gap" else "已观测中间帧")
            if "middle_seq_in_export" in r:
                msg += "　柜端导出内" + ("有" if r["middle_seq_in_export"] else "未见") + "中间序号"
            print(msg)
    if last["valid_sample"]:
        print(f"    末拍柜端键 (s,ns,c) = ({last['s']},{last['ns']},{last['c']})")
        pos = f"{last['position_rate_mm_s']:.3f}" if "position_rate_mm_s" in last else "缺数据"
        print(f"    末拍速度换算 {last['sdk_tcp_mm_s']:.3f}，位置差分 {pos} mm/s")
    elif last.get("feedback_reused"):
        print("    末拍复用已检查快照，不重复计样")
    else:
        print("    末拍没有完整一致的反馈")
    if start is not None:
        counts = []
        for lag, n in FITS:
            name = f"fit_lag{lag}_step{n}"
            hits = [r[name] for r in rows if r.get(name) is not None]
            if hits:
                counts.append(f"滞后{lag}拍取{n}步 {sum(hits)}/{len(hits)}" + ("*" if last.get(name) else ""))
        if counts:
            print("    六轴速度吻合　" + "　".join(counts))
        near = [r["lag_slots"] for r in rows[-41:-1] if r["slot"] >= start and "lag_slots" in r]
        if near:
            print(f"    末拍前 {len(near)} 个有效匹配中，反馈相对离散目标的拍差中位 {median(near):g}")
        onset = [r for r in rows if start <= r["slot"] < start+40 and "j2_match_error_deg" in r]
        if onset:
            peak = max(onset, key=lambda r: abs(r["j2_match_error_deg"]))
            print(f"    首个可见非零目标拍 {start} 起最多 40 拍　J2 对历史匹配目标最大偏差"
                  f" {peak['j2_match_error_deg']:+.6f}°（拍 {peak['slot']}）")
    describe_joints(rows)
    joined = [r for r in rows if r.get("cabinet_matched")]
    if joined:
        mapped = [r for r in joined if "cab_consumed_slot" in r]
        total = sum(r["valid_sample"] for r in rows) if "feedback_reused" in rows[0] else len(rows)
        print(f"    柜端精确匹配 {len(joined)}/{total}，另有明确消费拍号 {len(mapped)} 拍")
        for j in JOINTS:
            name = f"cab_j{j}_follow_deg"
            if name in joined[0]:
                peak = max(joined, key=lambda r: abs(r[name]))
                angle = max(abs(r[f"edg_minus_cab_j{j}_deg"]) for r in joined)
                speed = max(abs(r[f"edg_minus_cab_j{j}_rad_s"]) for r in joined)
                print(f"    J{j} 实际减柜端目标峰值 {peak[name]:+.6f}°（拍 {peak['slot']}），"
                      f"EDG 与柜端实测的角度、速度差绝对峰值 {angle:.6f}°、{speed:.6f} rad/s")
                if mapped:
                    diff = max(abs(r[f"cab_j{j}_target_minus_sent_deg"]) for r in mapped)
                    print(f"      J{j} 柜内目标与所映射主机实发目标差绝对峰值 {diff:.6f}°")
        match = joined[-1]
        if "cab_tcp_mm_s" in match:
            target = match.get("edg_vs_cab_target_rate_max_deg_s")
            text = "无相邻数据" if target is None else f"{target:.6f}°/s"
            print(f"    最后匹配拍 {match['slot']}　柜端实际速度换算 {match['cab_tcp_mm_s']:.3f} mm/s，"
                  f"EDG 六轴速度与柜端实际最大差 {match['edg_vs_cab_dq_max_deg_s']:.6f}°/s，"
                  f"与柜内相邻目标差 ÷ 8 ms 的最大差 {text}")
    else:
        print("    缺该侧柜端导出，无法确认柜内执行情况")


def main(argv=None):
    ap = argparse.ArgumentParser(description="仅用本地双臂跟踪归档对照关节角、速度、目标和帧序号，无 SDK")
    ap.add_argument("sessions", nargs="+", type=Path, help="含本轮活动侧记录的跟踪会话目录")
    ap.add_argument("--out", type=Path, help="新建目录，写入每轮每侧的逐拍 CSV，默认只打印")
    ap.add_argument("--cabinet", type=Path, help="仅单轮。目录含 left.csv 和/或 right.csv，列 side,s,ns,c," + ",".join(AXES[0]) + "。支持任一单轴或全六轴 18 列")
    args = ap.parse_args(argv)
    traces = {}
    try:
        if args.cabinet:
            if len(args.sessions) != 1:
                ap.error("--cabinet 一次只能对照一轮")
            for side in SIDES:
                path = args.cabinet/(side+".csv")
                if path.is_file():
                    traces[side] = cabinet(path, side)
            if not traces:
                ap.error("缺少 left.csv 或 right.csv")
        if args.out:
            if len({p.resolve().name for p in args.sessions}) != len(args.sessions):
                ap.error("导出时各会话目录名须不同")
            args.out.mkdir()
        print("位置差分为柜端时间区间均速。* 表示末拍六轴速度也吻合对应目标差 ÷ 8 ms（向零截断至 0.001°/s）。")
        print("只统计有位移的目标差，不同假设可能同时吻合。吻合不能证明字段来源、实际速度或指令执行。")
        for session in args.sessions:
            session = session.resolve(strict=True)
            print(session.name)
            selected = recorded_sides(session)
            if set(traces).difference(selected):
                raise ValueError("柜端记录包含本轮未选侧")
            result = [analyze(session/side, traces.get(side)) for side in selected]
            if len(result) == 2:
                if result[0][0]["program"] != result[1][0]["program"]:
                    raise ValueError("双侧会话模式不同")
                compare_pair(result[0][1], result[1][1])
            if args.out:
                folder = args.out/session.name
                folder.mkdir()
            for meta, rows, start in result:
                describe(meta, rows, start)
                if args.out:
                    with (folder/(meta["side"]+".csv")).open("x", newline="", encoding="utf-8-sig") as f:
                        writer = csv.DictWriter(f, fieldnames=dict.fromkeys(k for r in rows for k in r))
                        writer.writeheader()
                        writer.writerows(rows)
        if args.out:
            print("逐拍对照已写入", args.out)
    except (KeyError, OSError, csv.Error, configparser.Error, ValueError, OverflowError) as exc:
        ap.error(f"无法完成归档对照 {exc}")


if __name__ == "__main__":
    main()
