#pragma once
#include "controller.hpp"
#include "startup.hpp"
#include "timing.hpp"
#ifdef TRACKING
#include "feedback_sampler.hpp"
#endif
#include <JAKAZuRobot.h>
#include <arpa/inet.h>
#include <chrono>
#include <csignal>
#include <cerrno>
#include <cstring>
#include <cstdlib>
#include <filesystem>
#include <fcntl.h>
#include <fstream>
#include <iomanip>
#include <ifaddrs.h>
#include <iostream>
#include <sstream>
#include <sys/file.h>
#include <sys/stat.h>
#include <thread>
#include <unistd.h>
#include <vector>

namespace site {
using namespace force_edg;
using namespace std;
namespace fs=std::filesystem;
constexpr char client[]="192.168.71.51";
constexpr char root[]="/home/admin/jaka_demo_202701";
constexpr char sdkPath[]=SDK_FULL;
constexpr const char* names[]={"left","right"};
constexpr const char* ips[]={"192.168.71.37","192.168.71.36"};
constexpr const char* macs[]={"08:da:33:a0:00:54","08:da:33:a0:00:53"};
constexpr int ports[]={10011,10010};
#if defined(EDG_PROBE) && !defined(FEEDBACK_ONLY)
#error "EDG timing probe requires the feedback-only build"
#endif
#if defined(FEEDBACK_ONLY) && (defined(ENABLE_SERVO_OUTPUT) || defined(TRACKING))
#error "feedback-only builds cannot enable servo output or trajectory tracking"
#endif
#if defined(TRACKING) && defined(ENABLE_SERVO_OUTPUT)
constexpr char binaryName[]="track_live";
constexpr int edg_mode=0;
constexpr Mode mode=Mode::Track;
#elif defined(TRACKING)
constexpr char binaryName[]="track_shadow";
constexpr int edg_mode=1;
constexpr Mode mode=Mode::Shadow;
#elif defined(FEEDBACK_ONLY)
#ifdef EDG_PROBE
constexpr char binaryName[]="edg_probe";
constexpr Slot feedback_slots=4000; // 32 s of stationary observation, no trajectory
#else
constexpr char binaryName[]="feedback";
constexpr Slot feedback_slots=375; // 125 stationary baseline + 250 observation frames
#endif
constexpr int edg_mode=1;
constexpr Mode mode=Mode::Preview;
#else
#error "select TRACKING or FEEDBACK_ONLY"
#endif
#include "field_host.inc"
namespace limits = trackcfg;

inline JointValue joint(const Q& q) {
    JointValue j{};copy(q.begin(),q.end(),j.jVal);return j;
}
inline V pos(const CartesianPose& p){return {p.tran.x,p.tran.y,p.tran.z};}
inline V rpy(const CartesianPose& p){return {p.rpy.rx,p.rpy.ry,p.rpy.rz};}
// Reject missing setup values before the norm. A three-argument hypot can
// return zero on this target when a non-leading NaN is surrounded by zeros.
inline bool setup_within(const V& delta,double limit) {
    for(double value:delta)if(!std::isfinite(value))return false;
    return length(delta)<=limit;
}
#ifdef TRACKING
inline bool frame_matches(const CartesianPose& p,V position,V attitude) {
    return setup_within(sub(pos(p),position),limits::frame_mm) &&
           orientation_matches(rpy(p),attitude,limits::frame_rad);
}
#else
inline bool frame_matches(V delta_mm,V delta_rad) {
    return setup_within(delta_mm,limits::frame_mm)&&setup_within(delta_rad,limits::frame_rad);
}
#endif
inline void check_payload(const PayLoad& p) {
    verify(near(p.mass,2,limits::payload_kg_tol)&&setup_within({p.centroid.x,p.centroid.y,p.centroid.z-50},limits::centroid_mm),
           "payload");
}
inline void check_start(const Q& q,Side side) {
#ifdef FEEDBACK_ONLY
    static_assert(mode==Mode::Preview && edg_mode==1, "feedback must not enable motion");
#endif
    (void)force_edg::forward(q,side);
}

// A known straight path needs agreement along its actual axis. Live hand and
// arbitrary external curves keep the full neighbourhood qualification.
struct Probe {
    bool known=false,reverse=false;
    V displacement{};
};
struct Arm {
    const Side side;
    const int id; // index into local site tables; robot_id stays 0 on both SDK sessions
    JAKAZuRobot r;
    bool login=false,edg=false,servo=false;
    bool uncertain=false,mode_warned=false;
    int off_servo=missing,off_edg=missing,out=missing;
    ClockCheck clock;
    Startup startup;
    Reference ref{};
    Q rpc{};
    struct InitRow{bool after;NS host;int pre,stat,post;Tick a,b;Q q,v;NS begin;};
    vector<InitRow> initTrace;
    explicit Arm(Side arm):side(arm),id(arm==Side::Left?0:1){initTrace.reserve(4096);}
    Arm(const Arm&)=delete;
    Arm& operator=(const Arm&)=delete;
    #include "field_arm.inc"
#ifdef TRACKING
    static constexpr double user_y_mm=arm_fk::half_spacing_mm;
    void check_frames(const CartesianPose& u,const CartesianPose& t)const {
        verify(frame_matches(u,{0,user_y_mm,0},id?V{}:V{180*rad,180*rad,0}) &&
               frame_matches(t,{0,0,180},{0,0,(id?135:45)*rad}),"frame_setup");
    }
#else
    #include "field_frames.inc"
#endif

    RobotStatus setup() {
        auto state=inspect();
        int drive=-1,warning=-1,sensor=-1,fusion=-1,point=-1;
        ok(r.get_tool_drive_state(&drive,&warning),"tool_drive");
        ok(r.get_torque_sensor_mode(&sensor),"sensor_mode");
        ok(r.get_torque_ref_point(&point),"wrench_reference");
        ok(r.get_fusion_drive_sensitivity_level(&fusion),"fusion");
        verify(!drive&&!warning&&sensor==1&&!fusion&&!point,"wrong_ft_mode");
        CartesianPose u{},t{};
        ok(r.get_user_frame_data(1,&u),"user");
        ok(r.get_tool_data(id?1:2,&t),"tool");
        check_frames(u,t);
        PayLoad robot{},sensor_load{};
        ok(r.get_payload(&robot),"payload");
        ok(r.get_torq_sensor_tool_payload(&sensor_load),"ft_payload");
        check_payload(robot);check_payload(sensor_load);
        int sim=-1;
        const int rc=r.get_sim_enable(&sim,0);
        if(rc!=2){
            require_zero(rc,"mode_rc","controller_mode_unknown");
            require_zero(sim,"simulation_flag","simulation_or_mode_error");
        }else if(!mode_warned){
            mode_warned=true;
            cerr<<string("[WARNING] ")+names[id]+" SDK mode unavailable (2). Verify REAL mode at the cabinet.\n";
        }
        const auto q=vec(state.joint_position);
        const auto* p=state.cartesiantran_position;
        auto local=force_edg::forward(q,side);
        verify(orientation_matches(local.rpy,{p[3],p[4],p[5]},limits::home_rad),"tool_orientation");
        return state;
    }

    void read_position(PositionRead& reading) {
        const auto state=setup();
        JointValue actual{},current{};
        for(double& x:actual.jVal)x=NAN;
        for(double& x:current.jVal)x=NAN;
        reading.actualLo=mono();
        reading.rcActual=r.get_actual_joint_position(&actual);
        reading.actualHi=mono();
        ok(reading.rcActual,"actual");
        reading.jointLo=mono();
        reading.rcJoint=r.get_joint_position(&current);
        reading.jointHi=mono();
        ok(reading.rcJoint,"joint");
        reading.actual=vec(actual.jVal);
        reading.joint=vec(current.jVal);
        reading.validate();check_start(reading.joint,side);
#ifdef TRACKING
        check_start(reading.actual,side);
#endif
        verify(closeQ(reading.actual,vec(state.joint_position),limits::status_deg),"status_mismatch");
        TorqSensorData f{};f.status=f.errorCode=-1;
        ok(r.get_torque_sensor_data(3,&f),"type3");
        verify(f.status==1&&!f.errorCode,"type3_status");
        rpc=six(f.data);
        check_load(rpc,limits::preload_n,limits::preload_nm,"rpc_preload");
        check_load(delta(rpc,vec(state.torq_sensor_monitor_data.realTorque)),limits::channel_n,limits::channel_nm,
                   "status_type3_mismatch");
    }

    // All manufacturer kinematics run BEFORE EDG, never in the servo loop.
    template<class Guard=NoBarrier>
    void cross_check(Axes axes,Probe probe={},Guard guard={}) {
        const auto& origin=ref.locked();
        LocalIK ik(origin,side);
        JointValue first=joint(origin);
        CartesianPose home{},actual{};
        ok(r.kine_forward(&first,&home),"base_fk");
        ok(r.get_tcp_position(&actual),"tcp");
        verify(length(sub(pos(home),pos(actual)))<=limits::home_mm &&
               orientation_matches(rpy(home),rpy(actual),limits::home_rad) &&
               orientation_matches(rpy(home),force_edg::forward(origin,side).rpy,limits::home_rad),"start_tcp");
        auto verify_target=[&](V d){
            guard();check();ref.fresh(mono());
            const auto local=ik.target(d,origin);
            JointValue guess=joint(local),vendor{};
            CartesianPose goal=home,predicted{};
            goal.tran.x+=d[0];goal.tran.y+=d[1];goal.tran.z+=d[2];
            verify(!r.kine_inverse(&first,&goal,&vendor),"sdk_ik");
            verify(closeQ(local,vec(vendor.jVal),limits::probe_deg),"sdk_branch");
            for(auto j:{guess,vendor}) {
                check();
                verify(!r.kine_forward(&j,&predicted),"sdk_fk");
                verify(length(sub(pos(predicted),pos(goal)))<=limits::probe_tol_mm &&
                       orientation_matches(rpy(predicted),rpy(goal),limits::probe_tol_rad),"sdk_local_disagree");
            }
        };
        if(probe.known){
            verify_target(probe.displacement);
            if(probe.reverse)verify_target(scaled(probe.displacement,-1.));
            return;
        }
        for(int x=-1;x<=1;++x)for(int y=-1;y<=1;++y)for(int z=-1;z<=1;++z) {
            if((!x&&!y&&!z)||(axes!=Axes::XYZ&&(x||y)))continue;
            const V v{double(x),double(y),double(z)};
            verify_target(scaled(v,limits::probe_mm/length(v)));
        }
    }

    template<class Guard=NoBarrier>
    void prepare(const Q* reviewed,Axes axes,Probe probe={},Guard guard={}) {
#ifdef TRACKING
        ref.qualified=false;
        verify(reviewed && axes==Axes::XYZ,"tracking_review_required");
        check_start(*reviewed,side);
#endif
        read_position(ref.reads[0]);
        const NS next=mono()+limits::reference_interval_ms*ms;
#ifdef TRACKING
        // The second reference must keep its original separation. Poll for
        // a control stop without treating an old heartbeat as a new one.
        for(NS now=mono();now+period<next;now=mono()){
            guard();
            sleepTo(now+period);
        }
#endif
        sleepTo(next);
        guard();
        read_position(ref.reads[1]);
        ref.qualify(mono(),reviewed);
        guard();
        cross_check(axes,probe,guard);ref.fresh(mono());
    }

    void checkStartupSample(const Sample& s)const {
        ref.fresh(mono());
        ref.checkEdg(vec(s.st.jointVal.jVal));
        for(double v:s.st.jointVel.jVel)verify(near(v,0,limits::still_rad_s),"moving_at_start");
        const auto w=six(s.st.torqSensor);
        check_load(w,limits::preload_n,limits::preload_nm,"startup_preload");
        check_load(delta(w,rpc),limits::channel_n,limits::channel_nm,"startup_ft_mismatch");
    }
    template<class Guard=NoBarrier>
    void start(Guard guard={}) {
        check();ref.fresh(mono());
#ifdef ENABLE_SERVO_OUTPUT
        require_zero(r.servo_move_use_none_filter(0),"filter_rc","none_filter");
#endif
        guard();check();ref.fresh(mono());
        uncertain=true;
        const int rc=r.edg_init(TRUE,client,ports[id],edg_mode);
        edg=rc==0;uncertain=!edg;ok(rc,"edg_init");
    }
#ifdef ENABLE_SERVO_OUTPUT
    template<class Guard=NoBarrier>
    void enter(Guard guard={}) {
        BOOL in_use=-1;
        ok(r.is_in_servomove(&in_use,0),"before_servo");
        verify(edg&&!in_use,"occupied");
        guard();ref.fresh(mono());clock.fresh(mono());check();
        uncertain=true;
        const int rc=r.servo_move_enable(TRUE,TRUE,0);
        servo=rc==0;uncertain=!servo;
        verify(servo,"servo_enable_failed");
        in_use=-1;
        verify(!r.is_in_servomove(&in_use,0)&&in_use==1,"servo_not_confirmed");
    }
#endif
    template<class F> void release(bool& owned,int& code,F call)noexcept {
        if(!owned)return;
        owned=false;
        try{code=call();}catch(...){code=missing;}
        if(code)uncertain=true;
    }
    void stop()noexcept {
#ifdef ENABLE_SERVO_OUTPUT
        release(servo,off_servo,[&]{return r.servo_move_enable(FALSE,TRUE,0);});
#endif
        release(edg,off_edg,[&]{return r.edg_init(FALSE,client,ports[id],edg_mode);});
    }
    void logout()noexcept{release(login,out,[&]{return r.login_out();});}
    ~Arm(){stop();logout();}
};
#include "qualify.inc"

// One SDK owner per arm. Tracking snapshots and legacy polling are separate.
#ifdef TRACKING
void receive(Arm& a,Sample& s,Controller& control,tracking::FeedbackSampler& sampler,Metrics& observed) {
#ifndef ENABLE_SERVO_OUTPUT
    static_assert(mode==Mode::Shadow && edg_mode==1);
#endif
    s.readEnter=mono();
    s.prevCtrl=control.last_key();
    if(!control.issued())s.anchorFrame=a.clock.host;
    s.readStage="pre_capture";
    sampler.collect(s,[]{check();return mono();},[](NS t){sleepTo(t);},[&](NS begin){
        Tick x{},y{};EDGState state{};
        const int pre=a.r.edg_stat_details(x.data());
        const int stat=a.r.edg_get_stat(&state,0);
        const int post=a.r.edg_stat_details(y.data());
        try{
            sampler.record(s,begin,mono(),x,y,pre,stat,post,state,control,observed);
        }catch(...){
            s.st=state;s.a=x;s.b=y;
            throw;
        }
    });
    verify(control.last_key()==s.b&&s.firstSeen==control.first_seen(),"no_checked_feedback");
}
#else
void receive(Arm& a,Sample& s,Controller& control) {
    const NS limit=s.due+maxLate;
    const NS start=std::max<NS>(s.due,control.last_sent()+limits::min_cadence_us*1000LL);
    s.readEnter=mono();
    s.readReady=start;
    s.prevCtrl=control.last_key();
    if(!control.issued())s.anchorFrame=a.clock.host;
    s.readStage="wait_slot";
#ifdef __linux__
    for(NS wake=start-7200000;wake<start;wake+=900000)
        if(wake>s.readEnter && wake>mono())sleepTo(wake);
#endif
    if(s.readEnter<start)sleepTo(start);
    s.begin=mono();
    do {
        check();s.readDecision=mono();
        if(s.readDecision>limit){
            s.readStage=s.polls?"late_before_retry":"late_before_read";
            throw runtime_error("late_read");
        }
        s.lastPoll=s.readDecision;
        s.readDecision=0;
        ++s.polls;
        s.readStage="pre";
        s.pre=a.r.edg_stat_details(s.a.data());
        s.readStage="stat";
        s.lo=mono();s.stat=a.r.edg_get_stat(&s.st,0);s.hi=mono();
        s.readStage="post";
        s.post=a.r.edg_stat_details(s.b.data());s.end=mono();
        s.readDecision=s.end;
        if(s.pre||s.stat||s.post){
            s.readStage=s.pre?"rc_pre":s.stat?"rc_stat":"rc_post";
            throw runtime_error("read_rc");
        }
        if(s.end>limit){
            s.readStage=s.lo>limit?"late_pre":s.hi>limit?"late_stat":"late_post";
            throw runtime_error("late_read");
        }
        if(s.a!=s.b)++s.crossed;
        else if(s.b==s.prevCtrl)++s.repeats;
        if(s.a==s.b&&s.b!=s.prevCtrl){s.frame=s.end;s.readStage="fresh";return;}
        s.readStage="retry_wait";
        if(mono()+100000<limit)sleepTo(mono()+80000);
    }while((s.readDecision=mono())<=limit);
    s.readStage="retry_expired";
    throw runtime_error("no_fresh_feedback");
}
#endif
} // namespace site
