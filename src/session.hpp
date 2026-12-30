#pragma once
#include "site.hpp"
#include "bridge.hpp"
#include "log.hpp"
#ifdef TRACKING
#include "reference_report.hpp"
#endif

namespace site {
inline Side arm_side(int j){return j?Side::Right:Side::Left;}
struct Session {
    const Args& args;
    // Keep each validated heartbeat and latched stop across authorization and fork.
    Bridge supervisor[2]{{args.fd[0]},{args.fd[1]}};
    fs::path base,dir;
    Q reviewed[2]{},zero[2]{};
    NS valid_from=0,real=0;
    explicit Session(const Args& in):args(in),base(fs::path("data")/in.id),
        dir(mode==Mode::Preview?base:base/"run"){}
    string boot()const {
        string b;ifstream f("/proc/sys/kernel/random/boot_id");
        verify(bool(f>>b)&&b.size()==36,"boot_id");return b;
    }
    // Only the start authorization expires. Never a running-session timer.
    void valid()const {
        if(mode==Mode::Preview)return;
        const NS n=mono(),w=wall();
        verify(valid_from>0&&n>=valid_from&&n-valid_from<expiry&&
               real>0&&w>=real&&w-real<expiry,"review_expired");
    }
#ifdef FEEDBACK_ONLY
    void open() {
        verify(fs::space("data").available>64ULL*1024*1024,"disk_space");
        verify(fs::create_directory(dir),"observation_exists");
        for(int j=0;j<2;++j)if(args.uses(j))
            verify(fs::create_directory(dir/names[j]),"arm_directory");
    }
#endif
};

#ifdef TRACKING
// Created once under the station lock before either worker can log in.
// A crash leaves the owner in place, even if the process lock is gone.
inline string owner_id(const Session& t) {
    return t.args.id+" "+binaryName+" "+trackcfg::digest+" "+t.args.selection;
}
inline void claim_tracking(const Session& t) {
    const auto identity=owner_id(t)+"\n";
    const int base=::open(t.base.parent_path().c_str(),O_RDONLY|O_DIRECTORY|O_NOFOLLOW|O_CLOEXEC);
    verify(base>=0,"owner_directory");
    const int fd=::openat(base,".track-owner",O_CREAT|O_EXCL|O_WRONLY|O_CLOEXEC|O_NOFOLLOW,0600);
    bool ok=fd>=0&&::write(fd,identity.data(),identity.size())==ssize_t(identity.size())&&::fsync(fd)==0;
    if(fd>=0&&::close(fd))ok=false;
    if(ok)ok=::fsync(base)==0;
    ::close(base);
    verify(ok,"owner_unconfirmed");
}
// The local control socket is independent of terminal, disk and telemetry.
// An absent or short receipt cannot release the persistent claim.
inline void receipt(const Session& t,int id,const string& status) {
    verify(t.args.uses(id),"inactive_receipt");
    const string msg="RELEASE-2 "+owner_id(t)+" "+names[id]+" "+status;
    const auto& app=t.supervisor[id];
    app.reply_sent=::send(app.fd,msg.data(),msg.size(),MSG_DONTWAIT)==ssize_t(msg.size());
}
#endif

// A bounded flight recorder. No disk operations or container growth at 125 Hz.
struct Row {Sample s{};Metrics m{};};
class Recorder {
    static constexpr Slot capacity=limits::record_slots;
    vector<Row> ring_{size_t(capacity)};
    Slot count_=0;
public:
    FaultValue fault{};
    Slot attempted=0,returned_ok=0,committed=0,holds=0;
    double peak_step=0,peak_speed=0,peak_force=0;
#ifdef TRACKING
    const char* stage="enrollment";
    Slot active_committed=0;
    const int mask;
    int first_failure_side=-1;
    bool guard_trip=false;
    const trackcfg::Limits speed;
    explicit Recorder(const trackcfg::Limits& limits,int active=3):mask(active),speed(limits){}
    force_edg::SpeedWarnings warnings{};
    Slot firstLegMs=-1,brakeMs=-1;
    double peakAlong=0,peakCross=0,peakPair=-1,brakeMeasured=-1,brakeCmd=-1;
    double peakAccel=0,peakJerk=0,peakJointStep=0,peakJointRate=0,peakJointAccel=0,peakCmd=0;
    double peakFollow=0,peakDisagreement=0,peakMeasured=0;
    V lastMeasured{};
    Slot peakMeasuredSlot=-1;
    NS peakSkew=0,peakReadSkew=0;
    Slot missingFrames=0,reusedSlots=0,combinedSlots=0;
    // Task accuracy is a reported outcome. Release and hard guards are independent.
    struct Quality {
        const char* name="not_applicable";
        double peak=-1,goal=-1;
        const char* state()const{return peak<0?"unavailable":peak<=goal?"within":"outside";}
    } quality;
    unsigned settleMask=0;
    Slot peakFollowSlot=-1,peakSkewSlot=-1;
    const Row* newest()const {return count_?&ring_[(count_-1)%capacity]:nullptr;}
    // Run only when writing the report, before save() rotates the ring.
    // Geometric proximity cannot establish cabinet acknowledgement or execution.
    void nearest_after_stop(ostream& f,Side side,const Q& actual)const{
        if(!committed || attempted!=committed || returned_ok!=committed)return;
        const auto xyz=arm_fk::measure(actual,side).xyz_mm;
        Slot behind=-1;
        double best=0;
        for(Slot n=0;n<=trackcfg::follow_window && n<committed;++n){
            const Slot slot=committed-1-n;
            if(slot<oldest() || slot>=count_)break;
            const auto& row=ring_[slot%capacity];
            if(!row.m.committed || !row.m.candidate_valid)break;
            const double mm=length(sub(xyz,arm_fk::measure(row.s.cmd,side).xyz_mm));
            if(behind<0 || mm<best){best=mm;behind=n;}
        }
        if(behind>=0)f<<"post_nearest_slot="<<committed-1-behind<<"\npost_nearest_back="<<behind
                      <<"\npost_nearest_mm="<<best<<'\n';
    }
    void observe() {
        const auto* row=newest();
        if(!row)return;
        const auto& m=row->m;
        if(m.follow_valid && m.follow_mm>peakFollow) {peakFollow=m.follow_mm;peakFollowSlot=count_-1;}
        if(row->s.pairedHost&&row->s.frame)
            peakReadSkew=max(peakReadSkew,abs(row->s.frame-row->s.pairedHost));
        if(m.consistency_valid)peakDisagreement=max(peakDisagreement,m.consistency_max_deg);
        if(row->s.skewNs>peakSkew){peakSkew=row->s.skewNs;peakSkewSlot=count_-1;}
    }
    void diagnostics(ostream& f)const {
        f<<"config_sha256="<<trackcfg::digest<<"\nfault_stage="<<stage
         <<"\nactive_committed="<<active_committed<<"\nfirst_failure_side="<<first_failure_side
         <<"\nfirst_layer_stop="<<(guard_trip||fault.metric!=nullptr)
         <<"\nlast_control_slot="<<count_-1
         <<"\nrecord_capacity="<<capacity<<"\nrecord_total="<<count_
         <<"\nrecord_retained="<<count_-oldest()
         <<"\nrecord_coverage="<<(!count_?"empty":oldest()?"tail":"full")
         <<"\nschema_version="<<trackcfg::schema_version<<"\nspeed_mm_s="<<speed.plan<<"\npeak_cmd_mm_s="<<peakCmd
         <<"\npeak_accel_mm_s2="<<peakAccel<<"\npeak_jerk_mm_s3="<<peakJerk
         <<"\npeak_joint_step_deg="<<peakJointStep<<"\npeak_joint_rate_deg_s="<<peakJointRate
         <<"\npeak_joint_accel_deg_s2="<<peakJointAccel
         <<"\npeak_abs_along_mm="<<peakAlong<<"\npeak_cross_mm="<<peakCross
         <<"\nfirst_leg_ms="<<firstLegMs
         <<"\ngoal_time_ms="<<trackcfg::goal_time_ms
         <<"\nmax_brake_ms="<<brakeMs<<"\nmax_brake_measured_mm="<<brakeMeasured<<"\nmax_brake_cmd_mm="<<brakeCmd
         <<"\nfollow_limit_mm="<<trackcfg::follow_mm<<"\nfollow_limit_deg="<<trackcfg::follow_deg
         <<"\nplan_limit_mm_s="<<speed.plan<<"\ncommand_limit_mm_s="<<speed.output
         <<"\nfeedback_speed_policy=warn_only\nfeedback_warn_mm_s="<<speed.feedback
         <<"\njoint_command_deg_s="<<speed.joint_rate<<"\njoint_warn_deg_s="<<speed.joint_warn
         <<"\nfeedback_timeout_ms="<<trackcfg::feedback_timeout_ms
         <<"\ntcp_speed_warnings="<<warnings.tcp<<"\njoint_speed_warnings="<<warnings.joint
         <<"\nfirst_speed_warning_slot="<<warnings.first<<"\npeak_jointvel_tcp_mm_s="<<warnings.peak_tcp
         <<"\npeak_jointvel_deg_s="<<warnings.peak_joint
         <<"\nmissing_frames="<<missingFrames<<"\nreused_slots="<<reusedSlots<<"\ncombined_slots="<<combinedSlots
         <<"\nquality="<<quality.name<<"\nquality_peak_mm="<<quality.peak<<"\nquality_goal_mm="<<quality.goal
         <<"\nquality_state="<<quality.state()
         <<"\npeak_follow_mm="<<peakFollow<<"\npeak_follow_slot="<<peakFollowSlot
         <<"\npeak_disagree_deg="<<peakDisagreement
         <<"\nsettle_mask="<<settleMask<<'\n';
        if(mask==3)f<<"paired_committed="<<active_committed
                    <<"\npeak_pair_error_mm="<<peakPair
                    <<"\nskew_limit_ms="<<trackcfg::skew_us/1000.
                    <<"\npeak_read_skew_ms="<<peakReadSkew/double(ms)
                    <<"\npeak_skew_ms="<<peakSkew/double(ms)<<"\npeak_skew_slot="<<peakSkewSlot<<'\n';
        if(committed)f<<"peak_measured_mm="<<peakMeasured<<"\npeak_measured_slot="<<peakMeasuredSlot
                      <<"\nlast_measured_x_mm="<<lastMeasured[0]<<"\nlast_measured_y_mm="<<lastMeasured[1]
                      <<"\nlast_measured_z_mm="<<lastMeasured[2]<<'\n';
        if(const auto* row=newest()){
            const auto& m=row->m;
            const auto& s=row->s;
            // A coherent SDK snapshot can still fail the consecutive-frame
            // check. Compare clocks only with their own preceding sample.
            if(!m.committed && s.frame>0 && !s.pre && !s.stat && !s.post && s.a==s.b){
                const auto& prev=s.prevCtrl;
                if(prev[0] && s.b[0] && prev[1]<1000000000 && s.b[1]<1000000000 &&
                   prev[2]<256 && s.b[2]<256){
                    const double dt=(double(s.b[0])-double(prev[0]))*1000.+
                                    (NS(s.b[1])-NS(prev[1]))/double(ms);
                    f<<"ctrl_prev_seq="<<prev[2]<<"\nctrl_seq="<<s.b[2]
                     <<"\nctrl_advance="<<(s.b[2]+256-prev[2])%256<<"\nctrl_dt_ms="<<dt<<'\n';
                }
                const NS prior=count_>1?ring_[(count_-2)%capacity].s.frame:s.anchorFrame;
                if(prior>0)f<<"host_dt_ms="<<(s.frame-prior)/double(ms)<<'\n';
            }
            if(!m.committed && m.feedback_valid){
                double peak=0;
                for(double rate:s.st.jointVel.jVel)peak=max(peak,abs(rate)/rad);
                f<<"rejected_speed_mm_s="<<m.measured_speed<<"\nrejected_peak_dq_deg_s="<<peak
                 <<"\nrejected_z_mm="<<m.measured_mm[2]<<'\n';
            }
            if(!m.committed && m.position_rate_valid)
                f<<"rejected_position_rate_mm_s="<<m.position_rate_mm_s<<'\n';
            if(s.skewNs>=0)f<<"send_skew_ms="<<s.skewNs/double(ms)<<'\n';
            if(mask==3&&s.syncReturn&&s.syncReady)f<<"sync_wait_ms="<<(s.syncReturn-s.syncReady)/double(ms)<<'\n';
            if(m.follow_valid)f<<"follow_mm="<<m.follow_mm<<"\nfollow_deg="<<m.follow_deg
                <<"\nmatch_slot="<<m.follow_slot<<"\nfollow_reason="<<m.follow_reason
                <<"\nfollow_joint="<<m.follow_joint<<"\nfollow_age_ms="<<m.follow_age_ms<<'\n';
            if(m.tangent_valid)f<<"along_mm="<<m.along_mm<<"\ncross_mm="<<m.cross_mm<<'\n';
            if(m.consistency_valid)f<<"disagree_deg="<<m.consistency_max_deg
                <<"\ndisagree_joint="<<m.consistency_joint<<'\n';
        }
    }
#endif
    Row& next(){
        auto& row=ring_[count_++%capacity];row={};return row;
    }
    void accept(const Metrics& m) {
        ++committed;if(committed>lead && m.model.holding)++holds;
#ifdef TRACKING
        peakCmd=max(peakCmd,length(m.model.speed_mm_s_vec));
        peakAccel=max(peakAccel,m.accel_mm_s2);peakJerk=max(peakJerk,m.jerk_mm_s3);
        peakJointStep=max(peakJointStep,m.joint_step_deg);peakJointRate=max(peakJointRate,m.joint_rate_deg_s);
        peakJointAccel=max(peakJointAccel,m.joint_accel_deg_s2);
        if(m.tangent_valid){peakAlong=max(peakAlong,abs(m.along_mm));peakCross=max(peakCross,m.cross_mm);}
        lastMeasured=m.measured_mm;
        const double xyz=length(lastMeasured);
        if(peakMeasuredSlot<0||xyz>peakMeasured){peakMeasured=xyz;peakMeasuredSlot=committed-1;}
#endif
        peak_step=max(peak_step,m.step_mm);
        peak_speed=max(peak_speed,m.measured_speed);
        peak_force=max(peak_force,length(m.user_N));
    }
    const Sample* rejected()const {
        if(!count_)return nullptr;
        const auto& r=ring_[(count_-1)%capacity];
        return r.m.committed?nullptr:&r.s;
    }
    Slot oldest()const{return std::max<Slot>(0,count_-capacity);}
    Slot total()const{return count_;}
    void save(const fs::path& dir) {
        if(count_>capacity)std::rotate(ring_.begin(),ring_.begin()+count_%capacity,ring_.end());
        else ring_.resize(static_cast<size_t>(count_));
#ifdef TRACKING
        write_rows(dir,ring_,oldest(),mask);
#else
        write_rows(dir,ring_,oldest());
#endif
    }
};

struct Postcheck {
    bool attempted=false,passed=false;
    FaultValue fault{};
    string detail="none";
    const char* state()const{return passed?"passed":attempted?"failed":"skipped";}
#ifdef TRACKING
    Q target{},actual{};
    bool hasTarget=false,hasActual=false;
    // Reuse the single validated status read. Compute diagnostic deltas only
    // when writing the report, so a failed joint check retains its own cause.
    void diagnostics(ostream& f,Side side)const{
        if(hasActual){f<<"post_actual_rad=";for(double x:actual)f<<x<<' ';f<<'\n';}
        if(!hasTarget||!hasActual)return;
        f<<"post_target_rad=";for(double x:target)f<<x<<' ';f<<'\n';
        const auto d=sub(arm_fk::measure(actual,side).xyz_mm,arm_fk::measure(target,side).xyz_mm);
        double peak=0;
        int joint=1;
        for(int i=0;i<6;++i){
            const double error=abs(actual[i]-target[i])/rad;
            if(error>peak){peak=error;joint=i+1;}
        }
        f<<"post_error_mm="<<length(d)<<"\npost_max_deg="<<peak<<"\npost_worst_joint="<<joint
         <<"\npost_dx_mm="<<d[0]<<"\npost_dy_mm="<<d[1]<<"\npost_dz_mm="<<d[2]<<'\n';
    }
#endif
};

// Call only after releasing owned servo and EDG sessions. A postcheck is
// evidence about shutdown, never a reason to accept a failed trajectory.
inline Postcheck inspect_after_release(Arm& a,const Recorder& log,const Q& last,bool normal) {
    Postcheck result;
    auto skip=[&](const char* why){result.detail=why;return result;};
    if(!a.login)return skip("not_logged_in");
    if(a.uncertain||a.servo||a.edg)return skip("release_uncertain");
    if(a.off_edg!=0)return skip("no_edg_release");
#ifdef ENABLE_SERVO_OUTPUT
    if(a.off_servo!=0)return skip("no_servo_release");
#endif
    if(!a.ref.qualified)return skip("no_reference");
    if(interrupted||(!normal&&stop_signal))return skip("interrupted");
    try {
        sleepTo(mono()+limits::post_wait_ms*ms);
        if(interrupted||(!normal&&stop_signal))return skip("interrupted");
        result.attempted=true;
        const auto state=a.setup(); // status, servo off, queue idle, frames and payload (reads only)
        const auto q=vec(state.joint_position);
#ifdef TRACKING
        result.actual=q;result.hasActual=true;
#endif
        const bool output=mode==Mode::Track || mode==Mode::Servo;
        if(output)verify(log.attempted==log.returned_ok&&log.returned_ok==log.committed,
                          "post_send_uncertain");
        const Q& expected=output&&log.committed?last:a.ref.reads[1].actual;
#ifdef TRACKING
        result.target=expected;result.hasTarget=true;
#endif
        verify(closeQ(q,expected,limits::post_deg)&&length(LocalIK(expected,a.side).displacement(q))<=limits::post_mm,
               "post_position");
        tcp_limits::Envelope(a.ref.locked(),a.ref.reads[1].actual).check_feedback(q,{});
        result.passed=true;
    }catch(const LimitError& e){result.detail=e.what();result.fault=e.value;}
    catch(const exception& e){result.detail=e.what();}
    catch(...){result.detail="postcheck_error";}
    return result;
}

inline void fault_fields(ostream& out,const FaultValue& v){
    if(!v.metric)return;
    out<<"fault_metric="<<v.metric<<"\nfault_actual="<<v.actual<<"\nfault_op="<<v.op<<"\nfault_limit="<<v.limit<<'\n';
    if(v.joint)out<<"fault_joint="<<v.joint<<'\n';
}

#ifdef TRACKING
// Send once, after release and logout, before any diagnostic storage. The
// parent retains the verified cause even if the whole data volume fails.
inline void return_status(const Session& t,int id,const Arm& a,const Recorder& log,
                          const Postcheck& audit,const string& reason){
    ostringstream out;
    out<<setprecision(17)<<a.off_servo<<' '<<a.off_edg<<' '<<a.out<<' '<<a.uncertain<<' '<<audit.state()
       <<"\nreason="<<reason<<"\nfault_stage="<<log.stage
       <<"\nfirst_layer_stop="<<(log.guard_trip||log.fault.metric!=nullptr)
       <<"\nfirst_failure_side="<<log.first_failure_side
       <<"\ncommitted="<<log.committed<<"\nactive_committed="<<log.active_committed
       <<"\nlast_control_slot="<<log.total()-1<<"\n";
    fault_fields(out,log.fault);
    receipt(t,id,out.str());
}
#endif

// Only called after SDK release, postcheck and logout. The summary is always
// required.
inline bool record(const Session& t,int id,const Arm& a,const Bridge& app,Recorder& log,
                   const Q& base,const string& reason,const Postcheck& audit,bool success) {
#ifdef TRACKING
    verify(t.args.uses(id)&&a.id==id&&log.mask==t.args.mask,"summary_selection");
#endif
    const auto dir=t.dir/names[id];
    if(!log.fault.metric&&reason==audit.detail)log.fault=audit.fault;
    const auto* failure=log.rejected();
    try {
        ofstream f;f.exceptions(ios::badbit|ios::failbit);f.open(dir/"summary.tmp");
        f<<setprecision(17)<<"result="<<(success?"stopped":"aborted")<<"\nreason="<<reason
         <<"\nprogram="<<binaryName<<"\nside="<<names[id]<<"\nselection="<<t.args.selection
         <<"\naxes="<<t.args.label<<"\nprofile="<<t.args.profile<<"\ncommitted="<<log.committed
         <<"\nsend_attempts="<<log.attempted<<"\nsend_rc_zero="<<log.returned_ok
         <<"\nfirst_saved_slot="<<log.oldest()<<"\ntelemetry_dropped="<<app.dropped
         <<"\npeak_step_mm="<<log.peak_step<<"\npeak_feedback_speed_mm_s="<<log.peak_speed
         <<"\npeak_external_N="<<log.peak_force<<"\nholding_frames="<<log.holds
         <<"\nservo_off_rc="<<a.off_servo<<"\nedg_off_rc="<<a.off_edg<<"\nlogout_rc="<<a.out
         <<"\nuncertain="<<a.uncertain<<"\npostcheck="<<audit.passed<<"\ninterrupted="<<int(interrupted)
         <<"\npostcheck_state="<<audit.state()<<"\npostcheck_detail="<<audit.detail
#ifdef TRACKING
         <<"\nfailed_feedback_gap_kind="<<(failure?failure->feedbackGapKind:"none")
#endif
         <<"\nfailed_read_stage="<<(failure?failure->readStage:"none")
         <<"\nfailed_polls="<<(failure?failure->polls:0)<<"\nfailed_repeats="<<(failure?failure->repeats:0)
         <<"\nreference_valid="<<a.ref.qualified<<"\nreference_rad=";
        for(double x:a.ref.reads[1].joint)f<<x<<' ';
        f<<"\nactual_rad=";for(double x:a.ref.reads[1].actual)f<<x<<' ';
        f<<"\nreference_wrench=";for(double x:base)f<<x<<' ';
        f<<'\n';
        fault_fields(f,log.fault);
#ifdef FEEDBACK_ONLY
        if(!a.frame_detail.empty())f<<"frame_detail="<<a.frame_detail<<'\n';
#endif
#ifdef TRACKING
        if(a.ref.qualified || reason=="reference_actual_mismatch" || reason=="reference_tcp_mismatch")
            test1224::report_reference(f,a.ref);
        log.diagnostics(f);
        audit.diagnostics(f,a.side);
        if(mode==Mode::Track && audit.hasTarget && audit.hasActual)
            log.nearest_after_stop(f,a.side,audit.actual);
#endif
        f.close();
        if(::rename((dir/"summary.tmp").c_str(),(dir/"summary.txt").c_str())!=0)
            throw ios_base::failure("summary_publish");
    }catch(const ios_base::failure&){
#ifndef TRACKING
        // Last resort when Python cannot read the primary record.
        ostringstream line;
        line<<(log.fault.metric?"!!! [SAFETY_STOP] ":"[ERROR] ")<<names[id]<<" summary_unavailable reason="<<reason
            <<" servo_off_rc="<<a.off_servo<<" edg_off_rc="<<a.off_edg
            <<" logout_rc="<<a.out<<" postcheck="<<audit.state();
        const auto& v=log.fault;
        if(v.metric)line<<setprecision(17)<<' '<<v.metric<<'='<<v.actual<<' '<<v.op<<' '<<v.limit;
        if(v.joint)line<<" joint="<<v.joint;
        cerr<<line.str()+"\n";
#endif
        return false;
    }
#ifndef TRACKING
    log.save(dir);
#endif
    return true;
}
} // namespace site
