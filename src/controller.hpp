#pragma once
#include "reference.hpp"
#include "kinematics.hpp"
#include "track_values.hpp"
#include "track_limits.hpp"
#include <optional>
namespace force_edg {
enum class Axes { Hold, Z, XYZ };
enum class Mode { Preview, Servo, Track, Shadow };
#if defined(TRACKING) || defined(FEEDBACK_ONLY)
namespace control_limits=trackcfg;
#else
// Legacy admittance builds do not inherit changes to tracking.ini.
namespace control_limits {
constexpr int baseline_slots=125,min_cadence_us=7600,max_cadence_us=10000;
constexpr double preload_n=2.,preload_nm=.35,channel_n=.8,channel_nm=.20;
constexpr double zero_n=.6,zero_nm=.15,cut_n=15.,cut_nm=2.5;
constexpr double feedback_rpy_rad=.003;
constexpr double stationary_deg=.020,stationary_mm=.20,still_rad_s=.001,baseline_speed=1.;
}
#endif
constexpr int lead=control_limits::baseline_slots;
constexpr double model_speed=3.;
constexpr double legacy_joint_speed_deg_s=3.,legacy_joint_step_deg=.016;
constexpr double cut_N=control_limits::cut_n,cut_Nm=control_limits::cut_nm;
inline V force_of(const Q& w){return {w[0],w[1],w[2]};}
inline V torque_of(const Q& w){return {w[3],w[4],w[5]};}
inline Q delta(Q a,const Q& b) {for(int j=0;j<6;++j)a[j]-=b[j];return a;}
inline void check_load(const Q& w, double f,double t,const char* reason) {
    at_most(xyz::checked_norm(force_of(w)),f,"force_N",reason);
    at_most(xyz::checked_norm(torque_of(w)),t,"torque_Nm",reason);
}
template<class T> Q six(const T& t){return {t.fx,t.fy,t.fz,t.tx,t.ty,t.tz};}
inline Q joints(const double* p){Q q{};std::copy_n(p,6,q.begin());return q;}

class Baseline {
    std::array<Q,lead> warm_{};
    Q zero_{};
    int count_=0;
public:
    bool ready()const{return count_==lead;}
    // 每个新样本都检查，包括本拍内没有入选的中间帧。
    void check(const Q& w,const Q& rpc)const {
        check_load(w,control_limits::preload_n,control_limits::preload_nm,"preload");
        check_load(delta(w,rpc),control_limits::channel_n,control_limits::channel_nm,"force_channel_disagree");
    }
    // 每个正式控制周期最多采纳一个已检查的新样本，复用帧不计数。
    void collect(const Q& w) {
        verify(!ready(),"baseline_index");
        warm_[count_++]=w;
        if(!ready())return;
        for(int j=0;j<6;++j) {
            std::array<double,lead> values{};
            for(int k=0;k<lead;++k)values[k]=warm_[k][j];
            std::nth_element(values.begin(),values.begin()+lead/2,values.end());
            zero_[j]=values[lead/2];
        }
        for(const auto& x:warm_)check_load(delta(x,zero_),control_limits::zero_n,control_limits::zero_nm,"unstable_reference");
    }
    const Q& value()const{return zero_;}
};

using Slot = std::int64_t;
// Diagnostic only. Count each distinct EDG sample once, even if it is
// superseded before dispatch. No interpolation, debounce or changes to dq.
struct SpeedWarnings {
    Slot tcp=0,joint=0,first=-1;
    double peak_tcp=0,peak_joint=0;
    void observe(Slot slot,double speed,const Q& dq,const trackcfg::Limits& limits) {
        double rate=0;
        for(double x:dq)rate=std::max(rate,std::abs(x));
        peak_tcp=std::max(peak_tcp,speed);
        peak_joint=std::max(peak_joint,rate/rad);
        if(speed>limits.feedback)++tcp;
        if(rate>limits.joint_warn*rad)++joint;
        if(first<0 && (tcp||joint))first=slot;
    }
};
// Accumulate rejection bits for this dispatch only. Counting belongs to the
// coordinator, never to an individual poll of the SDK cache.
struct SettleEvidence {
    enum : unsigned { changed=1, joint_error=2, tcp_error=4, tcp_rate=8, joint_rate=16, warming=32 };
    static unsigned assess(const Q& cmd,const Q& q,const Q& dq,const V& error,double speed){
        unsigned bits=0;
        if(!closeQ(q,cmd,trackcfg::settle_deg))bits|=joint_error;
        if(!(xyz::checked_norm(error)<=trackcfg::settle_mm))bits|=tcp_error;
        if(!(speed>=0 && speed<=trackcfg::settle_speed))bits|=tcp_rate;
        for(double d:dq)if(!near(d,0,trackcfg::settle_rad_s))bits|=joint_rate;
        return bits;
    }
};
struct Metrics {
    V user_N{},measured_mm{};
    unsigned settle_mask=0;
    // measured_speed is SDK jointVel projected to the TCP, not a second
    // encoder. The position difference is diagnostic only, never a substitute.
    bool feedback_valid=false,position_rate_valid=false,candidate_valid=false;
    double position_rate_mm_s=0;
    double measured_speed=0,step_mm=0;
    double cmd_yaw_rad=0,measured_yaw_rad=0;
    double accel_mm_s2=0,jerk_mm_s3=0,joint_accel_deg_s2=0,joint_step_deg=0,joint_rate_deg_s=0;
    bool tangent_valid=false;
    double along_mm=0,cross_mm=0;
    xyz::Reading model{};
    bool committed=false,reused=false,warming=false;
    // follow_slot is the row of the locally submitted command, not an
    // acknowledgement of execution by a cabinet.
    bool follow_valid=false,follow_hard=false;
    Slot follow_slot=-1;
    double follow_age_ms=0;
    V follow_error_mm{};
    Q joint_error_deg{};
    double follow_mm=0,relative_mm=0,follow_deg=0;
    int follow_joint=0;
    const char* follow_reason="none";
    // Diagnostic only. Position change minus integrated EDG velocity.
    bool consistency_valid=false;
    Q position_delta_deg{},integrated_deg{},consistency_deg{};
    double consistency_max_deg=0;
    int consistency_joint=0;
};

// 预检和实时发令共用。一臂一个对象，只按 EDG 固定周期校验目标序列。
// 关节步长由每秒角速度乘周期得到，关节反馈预警、实际发令时间独立处理。
class PlanDynamics {
    V velocity_{},acceleration_{};
    Q joint_rate_{};
public:
    // The model's nominal 8 ms derivative is necessary but not sufficient.
    // Bound the packet against the earliest possible dispatch, before ready.
    static void interval(const Q& last,const Q& cmd,NS elapsed,const trackcfg::Limits& limits){
        verify(elapsed>0,"send_clock");
        const auto dt=std::min(period,elapsed);
        for(int j=0;j<6;++j)
            at_most(std::abs(cmd[j]-last[j])/rad*1.e9/dt,limits.joint_rate,
                    "joint_speed_deg_s","joint_cadence",j+1);
    }
    void check(const V& step_mm,const Q& last,const Q& cmd,const trackcfg::Limits& limits,Metrics& out) {
        constexpr double hz=1.e9/period;
        tcp_limits::step(step_mm,period,limits.output);
        const V v=scaled(step_mm,hz);
        out.model.speed_mm_s_vec=v;
        const V a=scaled(sub(v,velocity_),hz);
        out.accel_mm_s2=length(a);
        out.jerk_mm_s3=length(sub(a,acceleration_))*hz;
        at_most(length(v),limits.plan+1.e-7,"speed_mm_s","planned_speed");
        at_most(out.accel_mm_s2,trackcfg::accel_mm_s2+1.e-6,"accel_mm_s2","planned_acceleration");
        at_most(out.jerk_mm_s3,trackcfg::jerk_mm_s3+1.e-5,"jerk_mm_s3","planned_jerk");
        Q rate{};
        out.joint_rate_deg_s=out.joint_accel_deg_s2=0;
        for(int j=0;j<6;++j){
            rate[j]=(cmd[j]-last[j])/rad*hz;
            at_most(std::abs(rate[j]),limits.joint_rate,"joint_speed_deg_s","planned_joint_speed",j+1);
            out.joint_rate_deg_s=std::max(out.joint_rate_deg_s,std::abs(rate[j]));
            out.joint_accel_deg_s2=std::max(out.joint_accel_deg_s2,std::abs(rate[j]-joint_rate_[j])*hz);
        }
        out.joint_step_deg=out.joint_rate_deg_s/hz;
        at_most(out.joint_accel_deg_s2,trackcfg::joint_accel_deg_s2,"joint_accel_deg_s2","planned_joint_acceleration");
        velocity_=v;acceleration_=a;joint_rate_=rate;
    }
};
struct Tuning {
    double mass=41,damping=1640,deadband=2,speed=model_speed;
    void validate()const {
        verify(mass>=41&&mass<=100 && damping>=1640&&damping<=4000 &&
               deadband>=2&&deadband<=6 && speed>=.1&&speed<=model_speed,"invalid_tuning");
    }
};
static_assert(trackcfg::follow_window>0 && trackcfg::follow_window<lead);
template<class T> struct Ring {
    // Keep legacy servo history even when the tracking window is smaller.
    static constexpr Slot capacity=std::max<Slot>(8,trackcfg::follow_window)+2;
    std::array<T,capacity> data{};
    T& operator[](Slot i){return data[static_cast<std::size_t>(i%capacity)];}
    const T& operator[](Slot i)const{return data[static_cast<std::size_t>(i%capacity)];}
};
struct History {
    const Side side;
    Ring<Q> q{};
    Ring<V> displacement{};
    Ring<double> yaw{};
    Ring<NS> sent{};
    bool branch(const Q& v)const{return branch_ok(v,side);}

};
struct NoBarrier {void operator()()const{}};

// Only contiguous validated feedback is admitted. Trapezoids use the cabinet
// clock, so host scheduling jitter does not become apparent encoder drift.
struct FeedbackWindow {
    struct Reading {Q q,dq;Tick stamp;V mm;};
    Ring<Reading> samples{};
    void add(Slot i,const Q& q,const Q& dq,const Tick& stamp,Metrics& out) {
        samples[i]={q,dq,stamp,out.measured_mm};
        if(i>0) {
            const auto& last=samples[i-1];
            const NS dt=NS(stamp[0]-last.stamp[0])*1000000000LL+NS(stamp[1])-NS(last.stamp[1]);
            if(dt>0){
                out.position_rate_mm_s=length(sub(out.measured_mm,last.mm))*1e9/dt;
                out.position_rate_valid=true;
            }
        }
        const Slot start=i-trackcfg::follow_window;
        if(start<0)return;
        Q integral{};
        for(Slot k=start;k<i;++k) {
            const auto& a=samples[k];
            const auto& b=samples[k+1];
            const NS dt=NS(b.stamp[0]-a.stamp[0])*1000000000LL+
                        NS(b.stamp[1])-NS(a.stamp[1]);
            for(int j=0;j<6;++j)integral[j]+=.5e-9*dt*(a.dq[j]+b.dq[j]);
        }
        for(int j=0;j<6;++j) {
            out.position_delta_deg[j]=(q[j]-samples[start].q[j])/rad;
            out.integrated_deg[j]=integral[j]/rad;
            out.consistency_deg[j]=out.position_delta_deg[j]-out.integrated_deg[j];
            if(!j||std::abs(out.consistency_deg[j])>out.consistency_max_deg) {
                out.consistency_max_deg=std::abs(out.consistency_deg[j]);
                out.consistency_joint=j+1;
            }
        }
        out.consistency_valid=true;
    }
};

// One object per session. Every failed check, SDK error or exception latches
// this instance. Preview and Shadow commit virtual commands only. No catch-up.
class Controller {
    const Side side_;
    const Reference ref_;
    const Q locked_,actual_,rpc_;
    const Pose measured_start_;
    const V locked_start_;
    const Axes axes_;
    const Mode mode_;
    ClockCheck clock_;
    LocalIK ik_;
    tcp_limits::SendGate gate_;
    Baseline base_;
    std::optional<xyz::Mass> admittance_;
    const double frozen_n_;
    History path_;
    FeedbackWindow feedback_window_;
    SpeedWarnings speed_warnings_;
    const trackcfg::Limits limits_;
    PlanDynamics dynamics_;
    Slot issued_=0;
    int unchanged_=0;
    NS last_sent_=0,first_due_=0;
    // Feedback and commands have different sequence numbers. The latest
    // inspected sample supersedes previous ones only after all checks pass.
    struct Snapshot {
        Q q{},dq{},w{};
        Metrics metrics{};
        bool pending=false;
    } latest_;
    Slot received_=0;
    NS confirmed_=0;
    Q last_wrench_{};
    V target_mm_{},accepted_mm_{};
    double target_yaw_=0;
    bool target_ready_=false;
    bool failed_=false;

    bool tracking()const{return mode_==Mode::Track || mode_==Mode::Shadow;}

    void follow(const Q& q,const V& from_lock,const V& rpy,Metrics& out) {
        // Prefer the nearest TCP among commands satisfying all six joint limits.
        // If none qualify, retain the nearest TCP for the rejected-row report.
        bool any_joint=false,any_tcp=false,any_orientation=false;
        Slot best=issued_;
        double yaw=0;
        bool orientation=false;
        for(Slot k=issued_;k>=issued_-trackcfg::follow_window;--k) {
            // Compare position, joints and tool rotation against the same submitted sample.
            if(k==issued_ || path_.yaw[k]!=yaw) {
                yaw=path_.yaw[k];
                orientation=orientation_matches(rpy,LocalIK::yawed(measured_start_.rpy,yaw),
                                                trackcfg::feedback_rpy_rad);
            }
            any_orientation|=orientation;
            const bool joint=orientation && closeQ(q,path_.q[k],trackcfg::follow_deg);
            const V error=sub(from_lock,path_.displacement[k]);
            const double mm=length(error);
            if(k==issued_||(joint&&!any_joint)||(joint==any_joint&&mm<out.follow_mm)) {
                best=k;
                out.follow_mm=mm;
                out.follow_error_mm=error;
            }
            any_joint|=joint;
            any_tcp|=mm<=trackcfg::follow_mm;
        }
        out.follow_valid=true;
        out.follow_slot=best-1;
        out.follow_age_ms=(path_.sent[issued_]-path_.sent[best])/double(ms);
        // Signed residual along the matched segment. Never project a hold.
        const auto dir=sub(path_.displacement[best],path_.displacement[best-1]);
        if(length(dir)>1e-9){
            const auto unit=scaled(dir,1./length(dir));
            out.tangent_valid=true;
            for(int j=0;j<3;++j)out.along_mm+=unit[j]*out.follow_error_mm[j];
            out.cross_mm=length(sub(out.follow_error_mm,scaled(unit,out.along_mm)));
        }
        out.relative_mm=length(sub(out.measured_mm,path_.displacement[best]));
        for(int j=0;j<6;++j) {
            const double d=(q[j]-path_.q[best][j])/rad;
            out.joint_error_deg[j]=d;
            if(!j||std::abs(d)>out.follow_deg) {
                out.follow_joint=j+1;
                out.follow_deg=std::abs(d);
            }
        }
        verify(any_orientation,"feedback_pose");
        if(!any_joint||out.follow_mm>trackcfg::follow_mm) {
            out.follow_hard=true;
            out.follow_reason=any_joint?(any_tcp?"hard_no_common_slot":"hard_tcp"):
                                        (any_tcp?"hard_joint":"hard_joint_tcp");
            throw std::runtime_error("following_error");
        }
    }

    void feedback(const Q& q,const Q& dq,const Pose& p,Metrics& out) {
        const auto sdk_v=tcp_limits::fk(q,dq).v;
        out.measured_mm=sub(p.xyz_mm,measured_start_.xyz_mm);
        out.measured_yaw_rad=std::remainder(p.rpy[2]-measured_start_.rpy[2],360*rad);
        out.measured_speed=length(sdk_v);
        out.feedback_valid=true;
        if(tracking()){
            verify(std::isfinite(out.measured_speed),"tcp_nonfinite");
            const bool virtual_target=mode_==Mode::Shadow;
            const auto wanted=virtual_target?locked_start_:add(locked_start_,path_.displacement[issued_]);
            out.settle_mask=SettleEvidence::assess(virtual_target?locked_:last_target(),q,dq,
                                                    sub(p.xyz_mm,wanted),out.measured_speed);
            speed_warnings_.observe(issued_,out.measured_speed,dq,limits_);
            feedback_window_.add(received_++,q,dq,clock_.key,out);
        } else tcp_limits::velocity(sdk_v);
        if(mode_==Mode::Track && base_.ready())return follow(q,sub(p.xyz_mm,locked_start_),p.rpy,out);
        verify(orientation_matches(p.rpy,measured_start_.rpy,control_limits::feedback_rpy_rad),
               "feedback_pose");
        if(!tracking())for(double v:dq)verify(near(v,0,legacy_joint_speed_deg_s*rad),"joint_speed");
        if(!base_.ready() || mode_==Mode::Preview || mode_==Mode::Shadow ||
           (mode_==Mode::Servo && axes_==Axes::Hold)) {
            for(int j=0;j<6;++j)
                at_most(std::abs(q[j]-actual_[j]),control_limits::stationary_deg*rad,"joint_error_rad","stationary_drift",j+1);
            at_most(length(out.measured_mm),control_limits::stationary_mm,"travel_mm","stationary_drift");
            if(!base_.ready()) {
                for(int j=0;j<6;++j)at_most(std::abs(dq[j]),control_limits::still_rad_s,"joint_speed_rad_s","baseline_moving",j+1);
                at_most(out.measured_speed,control_limits::baseline_speed,"speed_mm_s","baseline_tcp_speed");
            }
            return;
        }
        // Legacy admittance retains the original displacement and limits.
        for(Slot k=issued_;k>=std::max<Slot>(0,issued_-8);--k)
            if(closeQ(q,path_.q[k],.10) &&
               length(sub(out.measured_mm,path_.displacement[k]))<=.25)return;
        throw std::runtime_error("following_error");
    }

    void check_wrench(const V& rpy,const Q& w,Metrics& out) {
        check_load(w,cut_N,cut_Nm,"raw_wrench_limit");
        if(!base_.ready())return base_.check(w,rpc_);
        const Q d=delta(w,base_.value());
        check_load(d,cut_N,cut_Nm,"external_wrench_limit");
        out.user_N=user_force(force_of(d),rpy);
        unchanged_=(w==last_wrench_ && length(out.user_N)>frozen_n_)?unchanged_+1:0;
        const int slots=tracking()?trackcfg::frozen_slots:32;
        if(unchanged_>=slots)throw LimitError("unchanged_loaded_wrench",{"repeated_slots",double(unchanged_),double(slots),"ge"});
        last_wrench_=w;
    }
    void inspect(const Tick& key,NS host,const Q& q,const Q& dq,const Q& w,Metrics& out) {
        out={};
        const auto advance=(key[2]+256-clock_.key[2])%256;
        if(tracking()){
            verify(clock_.accept(key,host,true),"duplicate_frame");
            // Do not integrate across an unseen interval or count missing samples.
            if(advance>1)received_=0;
        }else verify(clock_.adjacent(key,host),"duplicate_frame");
        const auto p=forward(q,side_);
        feedback(q,dq,p,out);
        check_wrench(p.rpy,w,out);
    }
    Q propose(const Q& w,NS time,Metrics& out) {
        if(!base_.ready()) {
            out.warming=true;
            if(!out.reused)base_.collect(w);
            if(admittance_ && base_.ready())out.model=admittance_->measure(time,{});
            return locked_;
        }
        if(tracking()) {
            // 位置跟踪只接收规划目标。腕力不参与计算。
            out.model.offset_mm=target_mm_;
            out.model.holding=target_mm_==accepted_mm_ && target_yaw_==path_.yaw[issued_];
        } else {
            V drive=out.user_N;
            if(axes_==Axes::Z)drive[0]=drive[1]=0;
            if(axes_==Axes::Hold)drive={};
            out.model=admittance_->measure(time,drive);
        }
        // The previous accepted packet is the hold setpoint, even with servo lag.
        if(out.model.holding)return path_.q[issued_];
        return ik_.target(out.model.offset_mm,path_.q[issued_],target_yaw_);
    }

    void cadence(NS due,NS t)const {
        if(t<due)throw LimitError("missed_slot",{"slot_offset_ns",double(t-due),0,"lt"});
        at_most(t-due,maxLate,"slot_offset_ns","missed_slot");
        if(!last_sent_)return;
        constexpr auto minimum=control_limits::min_cadence_us*1000LL;
        const auto interval=t-last_sent_;
        if(interval<minimum)throw LimitError("cadence",{"interval_ns",double(interval),minimum,"lt"});
        at_most(interval,control_limits::max_cadence_us*1000LL,"interval_ns","cadence");
    }
public:
    Controller(const Reference& ref,const Q& rpc,ClockCheck anchor,Axes axes,Mode mode,
               Side side,const trackcfg::Limits& limits,Tuning tuning={})
      : side_(side),ref_(ref),locked_(ref.locked()),actual_(ref.reads[1].actual),rpc_(rpc),
        measured_start_(forward(actual_,side_)),locked_start_(forward(locked_,side_).xyz_mm),
        axes_(axes),mode_(mode),clock_(anchor),
        ik_(locked_,side),gate_(locked_,actual_),
        frozen_n_(tracking()?trackcfg::frozen_n:tuning.deadband),path_{side},limits_(limits) {
        confirmed_=anchor.host;
        if(!tracking()){
            tuning.validate();
            admittance_.emplace(tuning.speed,tuning.mass,tuning.damping,tuning.deadband);
        }
        check_load(rpc_,control_limits::preload_n,control_limits::preload_nm,"rpc_preload");
        verify(anchor.seen>=3 && anchor.host>0,"clock_anchor");
        verify(axes==Axes::Z || axes==Axes::XYZ || axes==Axes::Hold,"axes");
        verify(mode==Mode::Servo || mode==Mode::Preview || tracking(),"mode");
        path_.q[0]=locked_;
    }
    Slot issued()const{return issued_;}
    const SpeedWarnings& speed_warnings()const{return speed_warnings_;}
    bool baseline_ready()const{return base_.ready();}
    // One call per distinct EDG source key, including intermediate frames.
    // No IK, target advance or transport is permitted here. A rejection
    // latches even if the following sample would have been nominal.
    void observe(const Tick& key,NS host,const Q& q,const Q& dq,const Q& w,Metrics& out){
        verify(!failed_,"session_latched");failed_=true;
        verify(tracking()&&host>confirmed_,"feedback_time");
        const bool gap=(key[2]+256-clock_.key[2])%256!=1;
        inspect(key,host,q,dq,w,out);
        if(gap)out.settle_mask|=SettleEvidence::warming;
        if(latest_.pending)out.settle_mask|=latest_.metrics.settle_mask;
        latest_={q,dq,w,out,true};
        failed_=false;
    }
    NS first_seen()const{return clock_.host;}
    V measured_tcp()const{return add(measured_start_.xyz_mm,snapshot().measured_mm);}
    const Metrics& snapshot()const{
        verify(latest_.metrics.feedback_valid&&!failed_,"no_checked_feedback");
        return latest_.metrics;
    }
    bool faulted()const{return failed_;}
    NS last_sent()const{return last_sent_;}
    NS earliest_send(NS due)const{
        return last_sent_?std::max<NS>(due,last_sent_+control_limits::min_cadence_us*1000LL):due;
    }
    Tick last_key()const{return clock_.key;}
    const Q& last_target()const{return path_.q[issued_];}
    double last_yaw()const{return path_.yaw[issued_];}
    const Q& baseline()const{return base_.value();}

    // Supply one displacement from the locked TCP per cycle, including holds.
    void track(const V& offset_mm,double yaw_rad=0) {
        verify(!failed_,"session_latched");failed_=true;
        verify(tracking(),"track_mode");
        verify(!target_ready_,"duplicate_track_target");
        tcp_limits::finite(offset_mm);
        verify(std::isfinite(yaw_rad)&&std::abs(yaw_rad)<=trackcfg::wrist_yaw_deg*rad,"wrist_yaw");
        verify(baseline_ready() || (offset_mm==V{} && yaw_rad==0),"track_baseline");
        target_mm_=offset_mm;
        target_yaw_=yaw_rad;
        target_ready_=true;
        failed_=false;
    }

    // Frame has the fields of the archived driver's Sample. Joint is the exact
    // SDK JointValue on hardware. now() must be monotonic, send(packet) synchronous.
    template<class Joint,class Frame,class Now,class Send,class Barrier=NoBarrier>
    void cycle(Frame& s, Metrics& out, Now now,Send send,Barrier ready={}) {
        verify(!failed_,"session_latched"); failed_=true;
        const Slot i=issued_;
        out={};
        if(tracking()) {
            verify(target_ready_,"missing_track_target");
            target_ready_=false;
        }
        if(!i) {
            verify(s.due>=confirmed_ && s.due-confirmed_<=16*ms,"first_slot_anchor");
            first_due_=s.due;
        }
        verify(s.due>0 && s.due==first_due_+i*period,"slot_schedule");
        verify(!s.pre&&!s.stat&&!s.post&&s.a==s.b,"incoherent_feedback");
        const NS ahead=tracking()&&latest_.metrics.feedback_valid?trackcfg::prepare_us*1000LL:0;
        verify(s.frame>confirmed_&&s.frame-confirmed_<=16*ms&&
               s.frame>=s.due-ahead && s.frame<=s.due+maxLate,"feedback_time");
        const Q q=joints(s.st.jointVal.jVal),dq=joints(s.st.jointVel.jVel),w=six(s.st.torqSensor);
        if(latest_.metrics.feedback_valid && s.b==clock_.key){
            verify(s.frame>=clock_.host&&q==latest_.q&&dq==latest_.dq&&w==latest_.w,
                   "snapshot_changed");
            clock_.recent(s.frame);
            out=latest_.metrics;
            out.reused=!latest_.pending;
        }else{
            // Direct simulator, historical and legacy paths without a sampler.
            inspect(s.b,s.frame,q,dq,w,out);
            latest_={};
        }
        latest_.pending=false;
        confirmed_=s.frame;
        s.cmd=propose(w,s.frame,out);
        const auto& last=path_.q[i];
        out.cmd_yaw_rad=target_yaw_;
        const auto displacement=ik_.checked_displacement(s.cmd,out.model.offset_mm,target_yaw_);
        out.step_mm=length(sub(displacement,path_.displacement[i]));
        out.candidate_valid=true;
        if(tracking())dynamics_.check(sub(target_mm_,accepted_mm_),last,s.cmd,limits_,out);
        else verify(closeQ(last,s.cmd,legacy_joint_step_deg),"joint_step");
        Joint packet{};
        std::copy(s.cmd.begin(),s.cmd.end(),packet.jVal);
        const NS inspected=now();
        if(!i)ref_.checkFirst(s.cmd,q,inspected);
        // Compute before the tick. Bound step/rate for the earliest legal
        // launch, then check the actual clock again after the paired release.
        verify(inspected>=s.frame,"send_clock");
        const NS earliest=ahead?std::max(inspected,earliest_send(s.due)):inspected;
        cadence(s.due,earliest);
        gate_.begin(i,path_,s,packet,last,displacement,clock_,earliest,tracking()?limits_.output:tcp_limits::speed_mm_s);
        if(tracking()&&i)PlanDynamics::interval(last,s.cmd,earliest-last_sent_,limits_);
        ready(); // after both candidates pass validation, before either call
        const NS t=now();
        cadence(s.due,t);
        verify(t>=earliest,"send_clock");
        if(tracking())clock_.recent(t);
        if(mode_==Mode::Servo || mode_==Mode::Track) {
            s.send=t;
            s.rc=send(static_cast<const Joint&>(packet));
            s.done=now();
            gate_.finish(s.rc,t,s.done,joints(packet.jVal));
            verify(s.done<s.due+period,"send_overrun");
        } else {
            gate_.finish(0,t,t,s.cmd);  // local transaction, no SDK call
        }
        // No candidate is visible to the follow window before this local
        // transaction succeeds. Common progress still requires the peer ACK.
        path_.q[i+1]=s.cmd;
        path_.yaw[i+1]=target_yaw_;
        path_.displacement[i+1]=displacement;
        if(tracking())accepted_mm_=target_mm_;
        if(mode_==Mode::Track)path_.sent[i+1]=t;
        last_sent_=t; ++issued_;
        out.committed=true;failed_=false;
    }
};
} // namespace force_edg
