"""Offline report checks with synthetic summary and frame files."""
import csv
import io
import sys
from contextlib import redirect_stdout
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest import TestCase, main

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from tools.report import inspect, inspect_session


class Report(TestCase):
    def render(self,program,rows,result='aborted',rx=None,**fields):
        count=sum(r['committed'] for r in rows)
        sends=count if program in ('execute','track_live') else 0
        info=dict(program=program,axes='xyz',result=result,committed=count,
                  send_attempts=sends,send_rc_zero=sends,servo_off_rc=0,edg_off_rc=0,
                  logout_rc=0,postcheck=0)
        info.update(fields)
        with TemporaryDirectory() as tmp:
            root=Path(tmp)
            (root/'summary.txt').write_text(''.join(f'{k}={v}\n' for k,v in info.items()))
            if rx is not None:
                (root/'rx.txt').write_text(rx)
            with (root/'frames.csv').open('w',newline='') as f:
                writer=csv.DictWriter(f,dict.fromkeys(k for r in rows for k in r))
                writer.writeheader()
                writer.writerows(rows)
            stream=io.StringIO()
            with redirect_stdout(stream):
                ok=inspect(root)
            return ok,stream.getvalue()

    def test_missing_side_and_missing_summary(self):
        with TemporaryDirectory() as tmp, redirect_stdout(io.StringIO()) as out:
            root = Path(tmp)
            (root/"left").mkdir()
            self.assertFalse(inspect_session(root))
            self.assertIn("left 缺少 summary.txt", out.getvalue())
            self.assertIn("缺少 right 目录", out.getvalue())

    def test_session_requires_declared_sides(self):
        from unittest.mock import patch
        with TemporaryDirectory() as tmp, redirect_stdout(io.StringIO()):
            root = Path(tmp)
            (root/'right').mkdir()
            (root/'right/summary.txt').write_text(
                "side=right\nselection=right\nprogram=track_live\nconfig_sha256=test\nactive_committed=7\n")
            ticket = root/'track.txt'
            ticket.write_text("TRACK-4 boot track_live 123456 1 2 right test Y\n0 0 0 0 0 0\nV2 right 4 HOLD 0\n")
            with patch('tools.report.inspect', return_value=True) as read:
                self.assertTrue(inspect_session(root))
                read.assert_called_once_with(root/'right')
                ticket.write_text("TRACK-4 boot track_live 123456 1 2 both test Y\n" + "0 " * 12 + "\nV2 both 4 HOLD 0\n")
                self.assertFalse(inspect_session(root))
                read.assert_called_once()

    def test_pre_read_timeout(self):
        row=dict(slot=0,committed=0,polls=0,repeats=0,rc_send=-99999,due_ns=8000000,
                 read_stage='late_before_read',read_last_result='none',frame_ns=0,
                 read_enter_ns=10001000,read_deadline_ns=10000000,
                 read_end_ns='',read_decision_ns=10003000,read_overrun_ns=3000,
                 s0=0,ns0=0,c0=0,rc_pre=-99999,rc_post=-99999)
        ok,text=self.render('edg_probe',[row],reason='late_read',side='right',
                            rx='drops=-1\n',postcheck_state='skipped',postcheck_detail='interrupted')
        self.assertFalse(ok)
        self.assertIn('late_before_read',text)
        self.assertIn('No read was attempted',text)
        self.assertIn('entered receive after the deadline',text)
        self.assertIn('right UDP socket cumulative drops unavailable',text)
        self.assertIn('exit postcheck skipped detail interrupted',text)
        self.assertIn('read_end=- read_decision=+2.003000',text)
        self.assertIn('read_overrun=0.003000',text)
        self.assertIn('pre - post -',text)

    def test_live_and_legacy(self):
        zero={k+'_'+axis:0 for k in ('force_N','offset_mm','speed_mm_s','measured_mm')
              for axis in 'xyz'}
        rows=[dict(zero,slot=i,committed=1,phase='track',polls=1,repeats=0,
                   rc_send=0,holding=1,velocity_limited=0,step_mm=0,actual_speed_mm_s=0,
                   frame_ns=8000000+8100000*i,send_ns=8300000+8000000*i) for i in range(2)]
        ok,text=self.render('track_live',rows,'stopped')
        self.assertTrue(ok)
        self.assertNotIn('Preview only',text)
        self.assertIn('send attempts / rc 0 2 2',text)
        self.assertIn('send interval ms min/median/max 8.0',text)
        self.assertNotIn('read_stage',text)
        self.assertIn('legacy flag 0, failed or skipped',text)
        self.assertNotIn('UDP socket',text)
        ok,text=self.render('track_shadow',rows[1:],'stopped',committed=2,first_saved_slot=1)
        self.assertTrue(ok)
        self.assertIn("已截断",text)
        self.assertIn("Preview only",text)
        ok,text=self.render('track_live',rows,'aborted',reason='post_position',
                            postcheck_state='failed',postcheck_detail='post_position')
        self.assertFalse(ok)
        self.assertIn('last committed slot 1',text)
        self.assertNotIn('uncommitted slot',text)
        self.assertIn('exit postcheck failed detail post_position',text)

    def test_shadow_repeat(self):
        row=dict(slot=0,committed=0,polls=2,repeats=1,rc_send=-99999,due_ns=16000000,
                 read_stage='late_stat',read_last_result='repeat',read_elapsed_ns=2030000,
                 read_stat_duration_ns=340000,prev_frame_ns=8100000,frame_ns=0,
                 prev_ctrl_s=5,prev_ctrl_ns=0,prev_ctrl_c=0,rc_pre=0,rc_post=0,
                 s0=5,ns0=0,c0=0,s=5,ns=0,c=0)
        ok,text=self.render('track_shadow',[row])
        self.assertFalse(ok)
        self.assertIn('late_stat read_last_result repeat',text)
        self.assertIn('after the SDK state read',text)
        self.assertNotIn('ms left',text)
        self.assertIn('prev_frame=-7.900000 frame=-',text)
        self.assertIn('read_stat_duration=0.340000',text)
        self.assertIn('previous 5/0/0 pre 5/0/0 post 5/0/0',text)

    def test_in_time_repeats_and_receiver_snapshot(self):
        row=dict(slot=0,committed=0,polls=4,repeats=4,crossed=0,rc_send=-99999,
                 read_stage='retry_expired',read_last_result='repeat',frame_ns=0,
                 due_ns=8000000,read_end_ns=9920000,read_deadline_ns=10000000,
                 read_decision_ns=10003000,read_overrun_ns=3000)
        rx=('drops=0\nthread_8=other policy 0 mask 6 set_rc 0 effective 6\n'
            'thread_9=edgcli policy 0 mask 0 1 set_rc 0 effective 4 5 6 7\n'
            'thread_10=edgcli policy 0 mask 5 set_rc -99999 effective 5\n')
        ok,text=self.render('track_shadow',[row],reason='no_fresh_feedback',side='left',rx=rx,
                            postcheck_state='passed',postcheck_detail='none',postcheck=1)
        self.assertFalse(ok)
        self.assertIn('unchanged cabinet stamp 4',text)
        self.assertIn('returned previous frame with 0.080000 ms left',text)
        self.assertIn('read_overrun=0.003000',text)
        self.assertIn('cannot establish network delay or packet loss',text)
        self.assertIn('left UDP socket cumulative drops 0',text)
        self.assertIn('edgcli thread_9 initial CPUs 0 1 effective CPUs 4 5 6 7 set_rc 0',text)
        self.assertIn('edgcli thread_10 initial CPUs 5 effective CPUs 5',text)
        self.assertNotIn('thread_8',text)
        self.assertIn('exit postcheck passed detail none',text)

    def test_pair_timeout_after_fresh_read(self):
        row=dict(slot=0,committed=0,polls=1,repeats=0,rc_send=-99999,
                 read_stage='fresh',read_last_result='new',frame_ns=8100000)
        ok,text=self.render('track_live',[row],reason='track_pair_late',postcheck=1)
        self.assertFalse(ok)
        self.assertIn('Local tracking exchange exceeded its deadline',text)
        self.assertNotIn('Retry window expired',text)
        self.assertIn('exit postcheck passed (legacy flag)',text)

    def test_legacy_observer_with_crossed_reads(self):
        row=dict(slot=0,committed=0,polls=3,repeats=0,crossed=3,rc_send=-99999)
        ok,text=self.render('observe',[row],reason='no_fresh_feedback',rx='drops=6\n',side='right')
        self.assertFalse(ok)
        self.assertIn('changes during read 3',text)
        self.assertNotIn('returned previous frame',text)
        self.assertIn('right UDP socket cumulative drops 6',text)

    def test_late_before_retry_after_crossed_read(self):
        row=dict(slot=0,committed=0,polls=1,repeats=0,crossed=1,rc_send=-99999,
                 read_stage='late_before_retry',read_last_result='crossed',
                 read_end_ns=9990000,read_deadline_ns=10000000,read_decision_ns=10004000)
        ok,text=self.render('execute',[row],reason='late_read')
        self.assertFalse(ok)
        self.assertIn('returned inconsistent stamps with 0.010000 ms left',text)
        self.assertNotIn('No read was attempted',text)


if __name__=='__main__':
    main()
