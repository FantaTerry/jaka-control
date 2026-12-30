"""Offline inspection of one observation, execution or synthetic session."""
import argparse
import csv
import math
import sys
from pathlib import Path
from statistics import median


def _receiver(path,side):
    """Per-socket snapshot and SDK thread placement, when captured."""
    if not path.is_file():
        return
    fields=dict(line.split('=',1) for line in path.read_text(encoding='utf8').splitlines() if '=' in line)
    drops=fields.get('drops','')
    print(side,'UDP socket cumulative drops',drops if drops.isdecimal() else 'unavailable',
          '(socket snapshot, no per-slot attribution)')
    for name,value in fields.items():
        if not name.startswith('thread_') or not value.startswith('edgcli '):
            continue
        _,_,masks=value.partition(' mask ')
        initial,_,result=masks.partition(' set_rc ')
        rc,_,effective=result.partition(' effective ')
        print(side,'SDK edgcli',name,'initial CPUs',initial or '-','effective CPUs',effective or '-',
              'set_rc',rc if rc and rc!='-99999' else 'unavailable or not requested')


def _postcheck(summary):
    state=summary.get('postcheck_state')
    if state in ('passed','failed','skipped'):
        print('exit postcheck',state,'detail',summary.get('postcheck_detail','-'))
    elif summary.get('postcheck')=='1':
        print('exit postcheck passed (legacy flag)')
    elif summary.get('postcheck')=='0':
        print('exit postcheck unknown (legacy flag 0, failed or skipped)')
    else:
        print('exit postcheck unrecorded')


def _timing(row,reason):
    """Describe the observed deadline crossing without inferring its cause."""
    stage=row.get('read_stage')
    deadline=int(row.get('read_deadline_ns') or 0)
    end=int(row.get('read_end_ns') or 0)
    if stage=='late_before_read' or (reason=='late_read' and row.get('polls')=='0'):
        print('Host deadline passed before the first SDK read. No read was attempted in this slot.')
        entered=int(row.get('read_enter_ns') or 0)
        if deadline and entered:
            print('Host entered receive','after the deadline.' if entered>deadline else 'within the deadline.')
            begin=int(row.get('read_begin_ns') or 0)
            if entered<=deadline and begin>deadline:
                print('The deadline had passed at the end of the slot wait.')
    elif stage in ('retry_expired','late_before_retry') or reason=='no_fresh_feedback':
        print('Host accepted no coherent new feedback by the deadline. Retry window expired.')
        print('In-time reads with unchanged cabinet stamp',row.get('repeats','-'),
              'and changes during read',row.get('crossed','-'))
        if 0<end<=deadline:
            last={'repeat':'previous frame','crossed':'inconsistent stamps'}.get(row.get('read_last_result'))
            if last:
                print('Last SDK read returned',last,f'with {(deadline-end)/1e6:.6f} ms left.')
    elif stage in ('late_pre','late_stat','late_post'):
        point={'late_pre':'first timestamp','late_stat':'state','late_post':'second timestamp'}[stage]
        print('Host deadline first observed exceeded after the SDK',point,'read.')
    else:
        explanation={
            'late_read':'Host read deadline exceeded. Exact stage unavailable.',
            'motion_frame_gap':'Cabinet counter did not advance by one.',
            'feedback_time':'Feedback failed the host time or slot window check.',
            'missed_slot':'Cycle check outside the scheduled slot window.',
            'cadence':'Cycle interval outside 7.6 to 10 ms.',
            'peer_send':'Local peer send failed or missed the synchronization deadline.',
            'peer_phase_or_time':'Local peer phase or timestamp check failed.',
            'peer_timeout':'Local dual-arm synchronization timed out.',
            'peer_lost':'Local peer link failed. Check the other arm log.',
            'track_pair_late':'Local tracking exchange exceeded its deadline.',
            'send_skew':'Arm cycle timestamps differed by more than 1 ms.',
            'send_overrun':'Send completion reached or passed the next slot.',
        }.get(reason)
        if not explanation:
            return
        print(explanation)
    print('Slot timing alone cannot establish network delay or packet loss.')


def _tail(row,reason):
    """Show the last recorded slot, even if processing failed after a fresh read."""
    state='last committed' if row['committed']=='1' else 'uncommitted'
    print(state,'slot',row['slot'],'polls',row['polls'],'repeats',row['repeats'],
          'crossed',row.get('crossed','-'),'send rc',row['rc_send'])
    if 'read_stage' in row:
        print('read_stage',row['read_stage'],'read_last_result',row.get('read_last_result','-'),
              'rc pre/stat/post',*(row.get('rc_'+k,'-') for k in ('pre','stat','post')))
    _timing(row,reason)

    # Subtract integer host timestamps before converting to milliseconds.
    # Zero is a missing timestamp, but zero delay or overrun is meaningful.
    due=int(row.get('due_ns') or 0)
    if due:
        def offset(name):
            stamp=int(row.get(name+'_ns') or 0)
            return f'{(stamp-due)/1e6:+.6f}' if stamp else '-'
        print('host monotonic due_ns',due,'offsets in ms')
        for keys in (('read_enter','read_ready','read_begin','read_deadline'),
                     ('read_last_begin','read_stat_begin','read_stat_end','read_end','read_decision'),
                     ('prev_frame','frame','calc_start','calc_end','send','done')):
            fields=[f'{k}={offset(k)}' for k in keys if k+'_ns' in row]
            if fields:
                print(' ',*fields)
    if 'read_stage' in row:
        for keys in (('read_enter_delay','read_start_delay','read_elapsed','read_overrun'),
                     ('read_last_duration','read_stat_duration','frame_delta')):
            print('ms',*(f"{k}={int(row[k+'_ns'])/1e6:.6f}" if row.get(k+'_ns')
                         else f'{k}=-' for k in keys))

    # Cabinet time and the wrapping counter are independent of host time.
    def tick(prefix='',suffix=''):
        parts=[row.get(prefix+k+suffix) for k in ('s','ns','c')]
        return '/'.join(parts) if all(parts) else '-'
    if 's0' in row:
        print('cabinet s/ns/count','previous',tick('prev_ctrl_'),
              'pre',tick(suffix='0') if row.get('rc_pre')=='0' else '-',
              'post',tick() if row.get('rc_post')=='0' else '-')


def inspect(directory):
    if not directory.is_dir():
        print(f"缺少 {directory.name} 目录，该侧状态未知。")
        return False
    if not (directory/'summary.txt').is_file():
        print(f"{directory.name} 缺少 summary.txt，该侧状态未知。")
        return False
    with (directory/'summary.txt').open(encoding='utf8') as f:
        summary=dict(line.rstrip().split('=',1) for line in f if '=' in line)
    rows=[]
    if (directory/'frames.csv').exists():
        with (directory/'frames.csv').open(encoding='utf8') as f:
            rows=list(csv.DictReader(f))
    else:
        print("无逐拍记录，只展示摘要。正常跟踪会话须预先设置 JAKA_RECORD=1。")
    good=[r for r in rows if r['committed']=='1']
    source=summary['program']
    live=source in ('execute','track_live')
    expected='complete' if source=='simulation' else 'stopped'
    print(source,summary['axes'],summary['result'],summary.get('reason',''))
    total=int(summary['committed'])
    print('side',summary.get('side','demo'),'committed',total,'duration s',round(total*.008,3))
    print('recorded window',len(good),'committed frames, first slot',summary.get('first_saved_slot',0))
    if good and int(good[0]['slot']) > 0:
        print("逐拍记录已截断，首个保留提交槽之前的轨迹未知。")
    if source not in ('simulation','fixture'):
        print('session peaks, step mm / speed mm/s / force N',
              *(summary.get(k,'-') for k in ('peak_step_mm','peak_feedback_speed_mm_s','peak_external_N')))
    if live:
        print('send attempts / rc 0',summary.get('send_attempts','-'),summary.get('send_rc_zero','-'),
              'servo off / EDG off / logout / postcheck',
              *(summary.get(k,'-') for k in ('servo_off_rc','edg_off_rc','logout_rc','postcheck')))
    elif source in ('simulation','fixture'):
        print('Simulated positions and times, zero physical sends.')
    elif source in ('observe','feedback','track_shadow','edg_probe') and summary.get('send_attempts')=='0':
        print('Preview only. Candidate joint values were not sent.')
    else:
        print('send attempts / rc 0',summary.get('send_attempts','-'),summary.get('send_rc_zero','-'))
    if source not in ('simulation','fixture'):
        _postcheck(summary)
        _receiver(directory/'rx.txt',summary.get('side',directory.name))
    if rows and (rows[-1]['committed']!='1' or summary['result']!=expected):
        _tail(rows[-1],summary.get('reason'))
    if not good:
        return False
    def vec(r,k):
        return tuple(float(r[k+'_'+a]) for a in 'xyz')
    for key in ('force_N','offset_mm','speed_mm_s','measured_mm'):
        v=list(map(lambda r:vec(r,key),good))
        print(f'{key:16s} norm max {max(math.hypot(*a) for a in v):.4f}  '+'  '.join(
            f'{axis}[{min(x):+.4f},{max(x):+.4f}]' for axis,x in zip('XYZ',zip(*v))))
    effort=[r for r in good if r['phase']=='admit']
    if effort:
        print('Largest signed forces by axis. Compare with known load directions.')
        for a in 'xyz':
            peak=max(effort,key=lambda r:abs(float(r['force_N_'+a])))
            print(a, 'slot',peak['slot'],'N',round(float(peak['force_N_'+a]),4),
                  'effective N',round(float(peak['effective_N_'+a]),4))
    for k in ('step_mm','actual_speed_mm_s'):
        print(k,'max',round(max(float(r[k]) for r in good),6))
    print('holding slots after tare',sum(int(r['holding']) for r in good if r['phase']!='baseline'),
          'velocity-limited slots',sum(int(r['velocity_limited']) for r in good))
    times=[int(r['send_ns' if live else 'frame_ns']) for r in good]
    if len(times)>1:
        dt=[(b-a)/1e6 for a,b in zip(times,times[1:])]
        print('send' if live else 'frame','interval ms min/median/max',
              *(round(f(dt),4) for f in (min,median,max)))
    return (summary['result']==expected and total>0 and
            int(good[-1]['slot'])+1==total and int(good[0]['slot'])+len(good)==total)


def inspect_session(root):
    if (root/'summary.txt').is_file():
        return inspect(root)
    sides = ('left', 'right')
    if (root/'track.txt').is_file():
        if __name__ == '__main__':
            sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
        from python.track_evidence import recorded_sides
        try:
            sides = recorded_sides(root)
        except (ValueError, OSError) as error:
            print(error)
            return False
    results = [inspect(root/side) for side in sides]
    return all(results)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('session',type=Path)
    root=parser.parse_args().session
    raise SystemExit(0 if inspect_session(root) else 2)
