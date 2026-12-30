#pragma once
#include "controller.hpp"
#include <filesystem>
#include <fstream>
#include <iomanip>

namespace force_edg {
template<class Rows> void write_rows(const std::filesystem::path& dir, const Rows& rows,Slot first=0,[[maybe_unused]] int mask=3) {
    using namespace std;
    // Only native Sample has receive diagnostics. Preserve the simulator schema.
    auto stage=[](const auto& s)->decltype(s.readStage){return s.readStage;};
    constexpr bool timed=is_invocable_v<decltype(stage),decltype(rows.front().s)>;
    ofstream f;f.exceptions(ios::badbit|ios::failbit);
    f.open(dir/"frames.csv");
    f<<"slot,phase,due_ns,frame_ns,calc_start_ns,calc_end_ns,send_ns,done_ns,rc_pre,rc_stat,rc_post,rc_send,"
       "polls,repeats,crossed,s0,ns0,c0,s,ns,c,committed";
    for(auto key:{"q_rad","dq_rad_s","wrench","q_cmd_rad"})for(int k=1;k<=6;++k)f<<','<<key<<k;
    for(auto key:{"force_N","effective_N","offset_mm","speed_mm_s","measured_mm"})
        for(char k:{'x','y','z'})f<<','<<key<<'_'<<k;
    f<<",actual_speed_mm_s,step_mm,holding,velocity_limited,time_capped";
    if constexpr(timed)
        f<<",read_enter_ns,read_ready_ns,read_begin_ns,read_last_begin_ns,read_stat_begin_ns,read_stat_end_ns"
           ",read_end_ns,read_decision_ns,read_deadline_ns,read_overrun_ns,read_enter_delay_ns,read_start_delay_ns"
           ",read_elapsed_ns,read_last_duration_ns,read_stat_duration_ns,prev_frame_ns,frame_delta_ns"
           ",prev_ctrl_s,prev_ctrl_ns,prev_ctrl_c,read_last_result,read_stage";
#ifdef TRACKING
    if constexpr(timed)
        f<<",sync_ready_ns,sync_peer_ns,sync_return_ns,send_skew_ns"
           ",peer_frame_ns,peer_ctrl_s,peer_ctrl_ns,peer_ctrl_c,self_minus_peer_read_ns"
           ",first_seen_ns,peer_first_seen_ns,pre_reads,pre_missed,feedback_gap_kind"
           ",checked_frames,feedback_reused"
           ",steady_count,settle_mask,send_attempted,send_returned,send_ok,paired_committed"
           ",candidate_state,candidate_reason,pause_id,segment_id,restrictions,can_resume,human_required"
           ",candidate_scale,requested_scale,candidate_progress,zone_age_ms,target_age_ms,supervisor_age_ms";
    f<<",follow_age_ms";
    f<<",follow_valid,follow_slot,follow_mm,relative_mm,follow_deg,follow_joint"
       ",follow_error_mm_x,follow_error_mm_y,follow_error_mm_z";
    for(int j=1;j<=6;++j)f<<",joint_error_deg"<<j;
    f<<",follow_hard,follow_reason"
       ",consistency_max_deg,consistency_joint";
    for(auto key:{"position_delta_deg","integrated_deg","consistency_deg"})
        for(int j=1;j<=6;++j)f<<','<<key<<j;
    f<<",consistency_valid,cmd_accel_mm_s2,cmd_jerk_mm_s3,joint_step_deg,joint_rate_deg_s,joint_accel_deg_s2,along_mm,cross_mm,tangent_valid"
       ",position_rate_mm_s,feedback_valid,candidate_valid,cmd_yaw_deg,measured_yaw_deg";
#endif
    f<<'\n'<<setprecision(17);
    [[maybe_unused]] NS previous=0;
    Slot i=first;
    for(auto& row:rows) {
        const auto& s=row.s;const auto& m=row.m;
#ifdef TRACKING
#ifdef ENABLE_SERVO_OUTPUT
        constexpr auto phase="track";
#else
        constexpr auto phase="shadow";
#endif
#elif defined(EDG_PROBE)
        constexpr auto phase="feedback";
#else
        constexpr auto phase="admit";
#endif
        f<<i<<','<<(m.warming||i<lead?"baseline":phase)<<','
         <<s.due<<','<<s.frame<<','<<s.genStart<<','<<s.genEnd<<','<<s.send<<','<<s.done
         <<','<<s.pre<<','<<s.stat<<','<<s.post<<','<<s.rc<<','<<s.polls<<','<<s.repeats<<','<<s.crossed;
        for(auto tick:{s.a,s.b})for(auto n:tick)f<<','<<n;
        f<<','<<m.committed;
        if(!s.stat) {
            for(auto v:{joints(s.st.jointVal.jVal),joints(s.st.jointVel.jVel),six(s.st.torqSensor)})
                for(double x:v)f<<','<<x;
        } else f<<string(18,',');
        if(m.committed||s.send) {for(double x:s.cmd)f<<','<<x;}
        else f<<string(6,',');
#ifdef TRACKING
        // No plan/feedback computed is different from an actual zero.
        if(m.candidate_valid){
            for(auto v:{m.user_N,m.model.filtered_N,m.model.offset_mm,m.model.speed_mm_s_vec})
                for(double x:v)f<<','<<x;
        }else f<<string(12,',');
        if(m.feedback_valid){
            for(double x:m.measured_mm)f<<','<<x;
            f<<','<<m.measured_speed;
        }else f<<string(4,',');
        if(m.candidate_valid)f<<','<<m.step_mm<<','<<m.model.holding<<','
                             <<m.model.velocity_limited<<','<<m.model.time_capped;
        else f<<string(4,',');
#else
        for(auto v:{m.user_N,m.model.filtered_N,m.model.offset_mm,m.model.speed_mm_s_vec,m.measured_mm})
            for(double x:v)f<<','<<x;
        f<<','<<m.measured_speed<<','<<m.step_mm<<','<<m.model.holding<<','
         <<m.model.velocity_limited<<','<<m.model.time_capped;
#endif
        if constexpr(timed) {
            auto stamp=[&](NS n){f<<',';if(n)f<<n;};
            auto delta_ns=[&](NS end,NS start){f<<',';if(end&&start)f<<end-start;};
            // An incomplete read has no final SDK return time. A pre-read
            // timeout has a decision time but no invented SDK timestamps.
            const bool complete=s.polls && s.end>=s.lastPoll;
            const NS deadline=s.due+maxLate;
            stamp(s.readEnter);stamp(s.readReady);stamp(s.begin);stamp(s.lastPoll);
            stamp(s.lo>=s.lastPoll?s.lo:0);stamp(s.hi>=s.lastPoll?s.hi:0);
            stamp(s.end);stamp(s.readDecision);stamp(deadline);
            f<<',';if(s.readDecision)f<<max<NS>(0,s.readDecision-deadline);
            delta_ns(s.readEnter,s.due);delta_ns(s.begin,s.due);
            delta_ns(s.end,s.begin);delta_ns(complete?s.end:0,s.lastPoll);
            delta_ns(s.hi>=s.lastPoll?s.hi:0,s.lo);
            // The first slot has the enrollment anchor. A truncated ring
            // cannot supply a host timestamp for the preceding discarded row.
            if(s.anchorFrame)previous=s.anchorFrame;
            stamp(previous);delta_ns(s.frame,previous);
            for(auto x:s.prevCtrl){f<<',';if(s.readEnter)f<<x;}
            const char* result=!s.polls?"none":!complete?"incomplete":
                (s.pre||s.stat||s.post)?"error":s.a!=s.b?"crossed":s.b==s.prevCtrl?"repeat":"new";
#ifdef TRACKING
            if(!s.polls&&s.frame>0&&s.firstSeen>0)result=s.reused?"cached":"snapshot";
#endif
            f<<','<<result<<','<<stage(s);
            if(m.committed && s.frame)previous=s.frame;
#ifdef TRACKING
            stamp(s.syncReady);stamp(s.syncPeer);stamp(s.syncReturn);
            f<<',';if(s.skewNs>=0)f<<s.skewNs;
            stamp(s.pairedHost);
            for(auto x:s.pairedCtrl){f<<',';if(s.pairedHost)f<<x;}
            delta_ns(s.frame,s.pairedHost);
            stamp(s.firstSeen);stamp(s.pairedFirstSeen);
            f<<','<<s.preReads<<','<<s.preMissed<<','<<s.feedbackGapKind;
            f<<','<<s.checkedFrames<<','<<s.reused;
            f<<',';if(s.steady_count>=0)f<<s.steady_count;
            f<<',';if(s.steady_count>=0)f<<s.steady_mask;
            f<<','<<(s.send>0)<<','<<(s.done>0)<<',';if(s.done)f<<(s.rc==0);
            f<<',';if(mask==3)f<<s.paired_commit;
            const auto& d=s.motion;
            f<<','<<d.state<<','<<d.reason;
            if(d.state[0]){
                f<<','<<d.pause<<','<<d.segment<<','<<d.restrictions<<','<<d.can_resume<<','<<d.human_required
                 <<','<<d.scale<<','<<d.requested<<','<<d.progress;
            }else f<<",,,,,,,,";
            for(auto age:{d.zone_age_ms,d.target_age_ms,d.supervisor_age_ms}){
                f<<',';if(age>=0)f<<age;
            }
#endif
        }
#ifdef TRACKING
        // Missing feedback or an incomplete window is unknown, never zero error.
        auto metric=[&](bool valid,auto value){f<<',';if(valid)f<<value;};
        metric(m.follow_valid,m.follow_age_ms);
        f<<','<<m.follow_valid;
        metric(m.follow_valid,m.follow_slot);
        metric(m.follow_valid,m.follow_mm);
        metric(m.follow_valid,m.relative_mm);
        metric(m.follow_valid,m.follow_deg);
        metric(m.follow_valid,m.follow_joint);
        for(auto x:m.follow_error_mm)metric(m.follow_valid,x);
        for(auto x:m.joint_error_deg)metric(m.follow_valid,x);
        metric(m.follow_valid,m.follow_hard);
        metric(m.follow_valid,m.follow_reason);
        metric(m.consistency_valid,m.consistency_max_deg);
        metric(m.consistency_valid,m.consistency_joint);
        for(const auto* values:{&m.position_delta_deg,&m.integrated_deg,&m.consistency_deg})
            for(auto x:*values)metric(m.consistency_valid,x);
        f<<','<<m.consistency_valid;
        for(double x:{m.accel_mm_s2,m.jerk_mm_s3,m.joint_step_deg,m.joint_rate_deg_s,m.joint_accel_deg_s2})
            metric(m.candidate_valid,x);
        metric(m.tangent_valid,m.along_mm);
        metric(m.tangent_valid,m.cross_mm);
        f<<','<<m.tangent_valid;
        metric(m.position_rate_valid,m.position_rate_mm_s);
        f<<','<<m.feedback_valid<<','<<m.candidate_valid;
        metric(m.candidate_valid,m.cmd_yaw_rad/rad);
        metric(m.feedback_valid,m.measured_yaw_rad/rad);
#endif
        f<<'\n';
        ++i;
    }
    f.close();
}

} // namespace force_edg
