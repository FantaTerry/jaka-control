#include "fixture.hpp"
#include "survey.hpp"
#include <iostream>

using namespace sim;

namespace {
template<class F> void rejects(Rig& r, const char* reason, F action) {
    const auto slot=r.control.issued();
    try { action(); }
    catch(const std::exception& e) {
        if(std::string(e.what())!=reason)throw;
        verify(r.control.faulted() && r.control.issued()==slot,"fault_not_latched");
        return;
    }
    throw std::runtime_error(std::string("missing rejection: ")+reason);
}

void warm(Rig& r) {
    for(int i=0;i<lead;++i) {
        r.control.track({});
        r.tick();
        verify(r.metrics.committed && r.metrics.model.holding,"baseline");
    }
}

void motion(Side side, Q q) {
    Rig track(Axes::XYZ,Mode::Track,q,{},side);
    Rig shadow(Axes::XYZ,Mode::Shadow,q,{},side);
    warm(track);warm(shadow);
    verify(track.sent.size()==lead && shadow.sent.empty(),"baseline_packet_count");
    for(const auto& cmd:track.sent)verify(cmd==q,"baseline_command");
    // The mock arm follows with eight slots of lag. Shadow has stationary feedback.
    // Apply a transverse force above the admittance deadband for the entire path.
    auto advance=[&](int i) {
        const V goal{0,0,i*.002};
        for(auto* r:{&track,&shadow}) {
            r->control.track(goal);
            auto s=r->sample({5,0,0});
            bool ready=false;
            r->run(s,[&]{ready=true;});
            verify(ready && r->metrics.committed && r->metrics.model.offset_mm==goal,"target");
            verify(length(r->metrics.user_N)>4.9,"unmonitored_force");
            verify(length(sub(LocalIK(q,side).displacement(s.cmd),goal))<=1.1e-7,"wrong_ik");
        }
        verify(track.control.last_target()==shadow.control.last_target(),"shadow_diverged");
        verify(shadow.sent.empty() && shadow.metrics.measured_mm==V{},"shadow_output");
        verify(!shadow.metrics.follow_valid,"shadow_following");
        verify(track.metrics.follow_valid && track.metrics.follow_mm<1e-7,"feedback_alignment");
        if(i==15)verify(track.metrics.follow_slot==track.control.issued()-9,"acknowledged_slot");
    };
    for(int i=1;i<=200;++i)advance(i);
    verify(track.metrics.measured_mm[2]>.3 && !track.metrics.model.holding,"no_motion");
    const Q stopped=track.sent.back();
    for(int i=0;i<12;++i) {
        advance(200);
        verify(track.sent.back()==stopped && track.metrics.model.holding &&
               track.metrics.model.speed_mm_s_vec==V{},"pause_drift");
    }
    verify(track.metrics.measured_speed==0,"not_settled");
    advance(199);
    verify(near(track.metrics.model.speed_mm_s_vec[2],-.25,1e-12),"resume_velocity");
    for(int i=198;i>=0;--i)advance(i);
    for(int i=0;i<10;++i)advance(0);
    verify(length(track.metrics.measured_mm)<=1.1e-7,"return_error");
}

void moving_feedback_gap() {
    Rig r(Axes::XYZ,Mode::Track);
    warm(r);
    // Retain the simulator's eight-slot lag, leaving space in its send log.
    while(r.sent.size()>8)r.sent.pop_front();
    constexpr int lost=ClockCheck::timeout>=3*period?2:1;
    constexpr int resume=11+lost;
    Frame previous{};
    NS first=0;
    double held=0;
    for(int i=1;i<=resume+1;++i){
        const Slot slot=r.control.issued();
        const auto count=r.sent.size();
        const auto prior=r.control.last_target();
        auto s=r.sample();
        const bool reuse=i>=11&&i<resume;
        if(reuse){
            // The simulated plant keeps moving. Only the feedback is missing.
            s.a=s.b=previous.b;
            s.st=previous.st;
        }else{
            first=i==resume?s.due-ms:s.frame;
            r.control.observe(s.b,first,joints(s.st.jointVal.jVal),joints(s.st.jointVel.jVel),
                              six(s.st.torqSensor),r.metrics);
            previous=s;
        }
        const V target{0,0,.002*i};
        r.control.track(target);
        r.run(s);
        verify(r.control.issued()==slot+1&&r.sent.size()==count+1&&r.metrics.committed&&
               r.sent.back()!=prior&&r.metrics.model.offset_mm==target&&!r.metrics.model.holding,
               "moving_gap_dispatch");
        verify(r.metrics.reused==reuse&&r.control.first_seen()==first&&r.control.last_key()==s.b,
               "moving_gap_renewed");
        if(i==10)held=r.metrics.measured_mm[2];
        if(reuse)verify(held>0&&r.metrics.measured_mm[2]==held,"moving_gap_feedback_changed");
        if(i==resume)verify(r.metrics.measured_mm[2]>held&&!r.metrics.position_rate_valid&&
                            !r.metrics.consistency_valid,"moving_gap_recovery");
        if(i==resume+1)verify(r.metrics.position_rate_valid,"moving_gap_rate_not_restored");
    }
}

void independent_deadlines() {
    // Same 10.036211 ms cabinet interval, on either side of the HOST deadline.
    for(NS late:{maxLate,maxLate+1}){
        Rig r(Axes::XYZ,Mode::Track);
        auto s=r.sample();
        s.b[1]+=2036211;s.a=s.b;
        r.control.track({});
        NS now=s.frame;
        int calls=0;
        auto dispatch=[&]{
            r.control.cycle<Joint>(s,r.metrics,[&]{return now;},
                [&](const Joint&){++calls;now+=25000;return 0;},
                [&]{now=s.due+late;});
        };
        if(late==maxLate)dispatch();
        else rejects(r,"missed_slot",dispatch);
        verify(calls==(late==maxLate?1:0),"send_deadline_coupled_to_cabinet");
    }
    // 上一拍调用耗时 7.8 ms。位移符合名义周期，但剩余 0.2 ms 不足以发出下一包。
    Rig r(Axes::XYZ,Mode::Track);
    warm(r);
    r.latency=7800000;
    r.control.track({});r.tick();
    r.control.track({0,0,.002});
    rejects(r,"tcp_step_or_rate",[&]{r.tick();});
    verify(r.sent.size()==lead+1,"late_completion_budget");
}

void command_and_warning_limits(){
    using trackcfg::Limits;
    const double max=trackcfg::plan_speed_mm_s, infinity=std::numeric_limits<double>::infinity();
    for(double bad:{0.,-1.,std::nextafter(max,infinity),infinity,std::numeric_limits<double>::quiet_NaN()}){
        try{(void)Limits(bad);throw std::runtime_error("invalid request accepted");}
        catch(const std::runtime_error& e){if(std::string(e.what())!="invalid_speed_mm_s")throw;}
    }
    const Limits slow(max/4),fast(max);
    verify(slow.output==fast.output && slow.feedback==fast.feedback &&
           slow.joint_rate==fast.joint_rate && slow.joint_warn==fast.joint_warn,"protection_changed_with_request");
    for(NS interval:{period,NS(trackcfg::min_cadence_us)*1000}){
        Q step{};
        step[3]=fast.joint_rate*rad*(interval/1.e9)*.9999;
        PlanDynamics::interval({},step,interval,fast);
        try{
            PlanDynamics::interval({},step,interval-10000,fast);
            throw std::runtime_error("actual rate was not checked");
        }catch(const LimitError& e){
            verify(std::string(e.what())=="joint_cadence"&&e.value.joint==4,"wrong_rate_reason");
        }
        const double edge=fast.output*interval/1.e9;
        tcp_limits::step({edge,0,0},interval,slow.output);
        try{
            tcp_limits::step({std::nextafter(edge,infinity),0,0},interval,fast.output);
            throw std::runtime_error("command hard limit missing");
        }catch(const std::runtime_error& e){if(std::string(e.what())!="tcp_step_or_rate")throw;}
    }
    SpeedWarnings measured;
    measured.observe(0,slow.feedback,{},slow);
    measured.observe(1,std::nextafter(fast.feedback,infinity),{},fast);
    verify(measured.tcp==1 && measured.first==1,"feedback_threshold");

    for(double speed:{.25*trackcfg::plan_speed_mm_s,trackcfg::plan_speed_mm_s}){
        const trackcfg::Limits lim(speed);
        PlanDynamics check;
        Metrics m{};
        Q q{};
        constexpr double dt=period*1.e-9;
        // 逐步接近发令极限，最后一拍只越关节速度限，保持加速度有效。
        for(int j=1;j<=24;++j){
            const auto last=q;
            q[5]+=lim.joint_rate*j/25.*dt*rad;
            check.check({},last,q,lim,m);
            verify(near(m.joint_step_deg,m.joint_rate_deg_s*dt,1e-12),"derived_step");
        }
        auto next=q;
        next[5]+=lim.joint_rate*1.01*dt*rad;
        try{check.check({},q,next,lim,m);throw std::runtime_error("command_limit_missing");}
        catch(const std::runtime_error& e){if(std::string(e.what())!="planned_joint_speed")throw;}
        SpeedWarnings warnings;
        Q feedback{};
        feedback[5]=lim.joint_warn*rad;
        warnings.observe(0,0,feedback,lim);
        feedback[5]*=1.01;
        warnings.observe(1,0,feedback,lim);
        verify(warnings.first==1&&warnings.joint==1,"independent_warning_limit");
    }
}

void feedback_evidence() {
    Rig r(Axes::XYZ,Mode::Track);
    // J6 rotates about the tool axis. Match a constant rate exactly even
    // across a controller second boundary and the initial 8-bit counter wrap.
    constexpr double rate=.0005;
    for(int i=0;i<=trackcfg::follow_window;++i) {
        auto s=r.sample();
        if(!i)s.a=s.b={1,999000000,254};
        s.st.jointVal.jVal[5]+=rate*(i*.008+(i?.001:0));
        s.st.jointVel.jVel[5]=rate;
        r.control.track({});r.run(s);
        verify(r.metrics.consistency_valid==(i==trackcfg::follow_window),"incomplete_window");
        verify(!r.metrics.follow_valid,"baseline_following");
    }
    verify(r.metrics.consistency_max_deg<1e-10 && r.metrics.integrated_deg[5]>0,"rate_integral");
    auto missing=r.sample();
    missing.a=missing.b=stamp(r.control.issued()+1);
    r.control.track({});
    r.run(missing);
    verify(r.metrics.committed && !r.metrics.consistency_valid && !r.metrics.position_rate_valid,
           "gap_must_not_fabricate_rates");
    auto broken=r.sample();
    broken.a=broken.b=stamp(r.control.issued()+2);
    broken.b[2]+=5;broken.a=broken.b;
    r.control.track({});
    rejects(r,"timestamp_or_count_gap",[&]{r.run(broken);});

    Rig speed(Axes::XYZ,Mode::Track);
    warm(speed);
    auto spike=speed.sample();
    spike.st.jointVel.jVel[0]=.2;
    speed.control.track({});
    speed.run(spike);
    const auto& m=speed.metrics;
    verify(m.feedback_valid && m.measured_speed>trackcfg::tcp_limit_mm_s && m.position_rate_valid &&
           m.position_rate_mm_s==0 && m.candidate_valid && m.committed &&
           speed.sent.size()==lead+1 && speed.sent.back()==contact,"warning_changed_command");
    const auto& counted=speed.control.speed_warnings();
    verify(counted.tcp==1&&counted.joint==1&&counted.first==lead,"speed_warnings");
    auto second=speed.sample();
    second.st.jointVel.jVel[5]=.2; // tool axis, only the angular rate exceeds its threshold
    speed.control.track({});
    speed.run(second);
    verify(counted.tcp==1&&counted.joint==2&&speed.sent.back()==contact,"joint_warning");
    auto bad=speed.sample();
    bad.st.jointVel.jVel[0]=NAN;
    speed.control.track({});
    rejects(speed,"tcp_bad_joint_rate",[&]{speed.run(bad);});
    verify(counted.joint==2,"nonfinite_is_not_a_warning");
}

void follow_quality() {
    const LocalIK ik(contact,Side::Left);
    // Reviewed actual is 0.02 mm in front of the locked hold command.
    const auto start=ik.target({0,0,.02},contact);
    Rig r(Axes::XYZ,Mode::Track,contact,delta(contact,start));
    r.frozen=true;
    warm(r);
    auto sample=[&](double z) {
        auto s=r.sample();
        const auto q=ik.target({0,0,z},contact);
        std::copy(q.begin(),q.end(),s.st.jointVal.jVal);
        r.control.track({});r.run(s);
    };
    sample(.19);
    const auto& m=r.metrics;
    verify(m.committed && m.follow_slot==lead-1 &&
           near(m.follow_mm,.19,2e-7) && near(m.relative_mm,.17,2e-7),"warn_same_origin");
    verify(m.consistency_valid && m.consistency_max_deg>0 && m.consistency_joint>=1,"rate_mismatch");
    sample(trackcfg::follow_mm-.001);
    verify(m.committed && !m.follow_hard,"inside_tcp_limit");
    const auto count=r.sent.size();
    constexpr double outside=trackcfg::follow_mm+.001;
    rejects(r,"following_error",[&]{sample(outside);});
    verify(r.sent.size()==count && !m.committed && m.follow_hard && m.follow_valid &&
           std::string(m.follow_reason)=="hard_tcp" && m.follow_joint>=1 &&
           near(m.follow_error_mm[2],outside,2e-7) && near(m.relative_mm,outside-.02,2e-7),"hard_same_origin");

    Rig wrist(Axes::XYZ,Mode::Track);
    warm(wrist);
    auto s=wrist.sample();
    s.st.jointVal.jVal[5]+=.49*rad;
    wrist.control.track({});wrist.run(s);
    verify(wrist.metrics.committed && !wrist.metrics.follow_hard,"inside_wrist_limit");
    // A small initial bias separates joint error from measured tool rotation.
    Rig biased(Axes::XYZ,Mode::Track,contact,{0,0,0,0,0,-.02*rad});
    biased.frozen=true;
    warm(biased);
    s=biased.sample();
    s.st.jointVal.jVal[5]=contact[5]+.501*rad;
    biased.control.track({});
    rejects(biased,"following_error",[&]{biased.run(s);});
    verify(biased.metrics.follow_hard && biased.metrics.follow_joint==6 &&
           std::string(biased.metrics.follow_reason)=="hard_joint" &&
           near(biased.metrics.follow_deg,.501,1e-9),"joint_only_rejection");
}

void frozen_sensor() {
    // 位置跟踪不构造旧导纳模型，错误的导纳参数也不能改变独立的腕力判断。
    Rig r(Axes::XYZ,Mode::Track,contact,{},Side::Left,Tuning{0,0,6,0});
    warm(r);
    auto repeat=[&]{
        auto s=r.sample();
        s.st.torqSensor={4,0,0,0,0,0};
        r.control.track({});r.run(s);
    };
    for(int i=0;i<trackcfg::frozen_slots;++i)repeat();
    rejects(r,"unchanged_loaded_wrench",repeat);
    // No calibrated torque-freeze criterion exists in this profile. Document
    // this blind spot without inventing an implicit N-to-Nm conversion.
    Rig torque(Axes::XYZ,Mode::Track);
    warm(torque);
    auto apply=[&](double value){
        auto s=torque.sample();
        s.st.torqSensor={0,0,0,value,0,0};
        torque.control.track({});torque.run(s);
    };
    for(int i=0;i<=trackcfg::frozen_slots;++i)apply(cut_Nm/2);
    verify(!torque.control.faulted(),"implicit_torque_freeze");
    rejects(torque,"raw_wrench_limit",[&]{apply(cut_Nm+.01);});
    // Isolate a de-biased torque limit even though the raw reading is legal.
    Rig shifted(Axes::XYZ,Mode::Track);
    auto offset=[&](double value){
        auto s=shifted.sample();
        s.st.torqSensor={0,0,0,value,0,0};
        shifted.control.track({});shifted.run(s);
    };
    for(int i=0;i<lead;++i)offset(-.1);
    rejects(shifted,"external_wrench_limit",[&]{offset(cut_Nm-.05);});
    std::cout<<"PASS raw and de-biased torque limits. Torque-only freeze detection unavailable.\n";
}

void faults() {
    Rig missing_target(Axes::XYZ,Mode::Track);
    missing_target.control.track({});missing_target.tick();
    rejects(missing_target,"missing_track_target",[&]{missing_target.tick();});
    rejects(missing_target,"session_latched",[&]{missing_target.control.track({});});
    Rig duplicate(Axes::XYZ,Mode::Shadow);
    duplicate.control.track({});
    rejects(duplicate,"duplicate_track_target",[&]{duplicate.control.track({});});
    Rig early(Axes::XYZ,Mode::Track);
    rejects(early,"track_baseline",[&]{early.control.track({0,0,.001});});
    Rig invalid(Axes::XYZ,Mode::Track);
    rejects(invalid,"tcp_nonfinite",[&]{invalid.control.track({NAN,0,0});});
    Rig legacy;
    rejects(legacy,"track_mode",[&]{legacy.control.track({});});
    Rig peer(Axes::XYZ,Mode::Track);
    peer.control.track({});auto s=peer.sample();
    rejects(peer,"peer_not_ready",[&]{peer.run(s,[]{throw std::runtime_error("peer_not_ready");});});
    verify(peer.sent.empty(),"sent_before_ready");
    Rig unconfirmed(Axes::XYZ,Mode::Track);
    unconfirmed.rc=-1;unconfirmed.control.track({});
    rejects(unconfirmed,"tcp_unconfirmed",[&]{unconfirmed.tick();});
    Rig force(Axes::XYZ,Mode::Track);
    Rig baseline(Axes::XYZ,Mode::Track);
    rejects(baseline,"preload",[&]{
        baseline.control.observe(stamp(0),origin_ns+period,contact,{},Q{3},baseline.metrics);
    });
    warm(force);force.control.track({});
    rejects(force,"raw_wrench_limit",[&]{force.tick({16,0,0});});
    Rig jump(Axes::XYZ,Mode::Shadow);
    warm(jump);jump.control.track({0,0,.041});
    rejects(jump,"tcp_step_or_rate",[&]{jump.tick();});
    for(auto [step,why]:{std::pair{.003,"planned_jerk"},std::pair{.02,"planned_acceleration"},
                         std::pair{.034,"planned_speed"}}){
        Rig bad(Axes::XYZ,Mode::Track);
        warm(bad);bad.control.track({0,0,step});
        rejects(bad,why,[&]{bad.tick();});
        verify(bad.sent.size()==lead,"unexpected_output");
    }
    Rig drift(Axes::XYZ,Mode::Shadow);
    warm(drift);drift.control.track({});
    auto moved=drift.sample();moved.st.jointVal.jVal[0]+=.2*rad;
    rejects(drift,"stationary_drift",[&]{drift.run(moved);});
    Rig frozen(Axes::XYZ,Mode::Track);
    warm(frozen);frozen.frozen=true;
    const int bound=int(std::ceil(trackcfg::follow_mm/.002))+trackcfg::follow_window+2;
    for(int i=1;i<=bound && !frozen.control.faulted();++i) {
        frozen.control.track({0,0,i*.002});
        try { frozen.tick(); }
        catch(const std::exception& e) {
            if(std::string(e.what())!="following_error")throw;
        }
    }
    verify(frozen.control.faulted(),"lost_tracking");
}
} // namespace

int main() {
    try {
        Rig first(Axes::XYZ,Mode::Track,contact,{.001*rad,0,0,0,0,0});
        first.control.track({});first.tick();
        verify(first.sent.front()==contact && first.sent.front()!=first.start,"first_reference");
        motion(Side::Left,contact);
        Q right=rightDegrees.front();
        for(double& q:right)q*=rad;
        motion(Side::Right,right);
        moving_feedback_gap();
        independent_deadlines();
        command_and_warning_limits();
        feedback_evidence();
        follow_quality();
        frozen_sensor();
        faults();
        std::cout<<"PASS trajectory controller and no-send shadow, both arms, hold/resume, faults\n";
    } catch(const std::exception& e) {std::cerr<<"FAIL "<<e.what()<<'\n';return 1;}
}
