// Offline contract only. Compile with -Itests/stub, without any vendor library.
#if !defined(CONTRACT_TEST) || !defined(TRACKING)
#error "track_site requires a tracking build with the offline SDK stub"
#endif
#include "survey.hpp"
#include "site.hpp"
#include "track_phase.hpp"

using namespace site;
namespace {
template<class F> void rejects(const char* reason,F operation) {
    try { operation(); }
    catch(const runtime_error& e) {
        if(string(e.what())!=reason)throw;
        return;
    }
    throw runtime_error(string("missing rejection: ")+reason);
}

void phase_checks(){
    using tracking::Phase;
    constexpr NS t=800*ms;
    const Tick old{1,996000000,255},fresh{2,4000000,0};
    vector<Arm::InitRow> trace{
        {true,t+10000,0,0,0,old,old,{},{},t},
        {true,t+100000,0,0,0,fresh,fresh,{},{},t+90000}};
    Phase e;
    e.estimate(trace,true);
    verify(e.edge==t+50000&&e.width==100000,"warm_bracket");
    e.estimate(trace,false);verify(!e.edge,"wrong_servo_phase");
    trace.back().b=old;
    e.estimate(trace,true);verify(!e.edge,"torn_edge");
    trace.back().b=fresh;trace.back().host=t+2100000;
    e.estimate(trace,true);verify(!e.edge,"wide_edge");
    // Test both orderings, coincident edges, wrap-around and the tie.
    for(int i=0;i<8;++i)for(int j=0;j<8;++j){
        Phase a,b;a.edge=t+i*ms;b.edge=t+j*ms;
        const NS start=t+period+ms;
        const NS x=a.choose(start,b.edge,true),y=b.choose(start,a.edge,true);
        verify(x==y&&x>=start&&x<start+period&&a.used&&b.used,"common_schedule");
        for(NS edge:{a.edge,b.edge}){
            const NS offset=(x-edge)%period;
            verify(min(offset,period-offset)>=2*ms,"near_transition");
        }
        verify(a.choose(start,0,true)==start&&!a.used,"missing_edge");
        verify(a.choose(start,b.edge,false)==start&&!a.used,"disabled_phase");
        verify(a.choose(start,t-2*period,true)==start&&!a.used,"stale_edge");
    }
    for(int i=0;i<8;++i){
        Phase local;
        local.edge=t+i*ms;
        const NS start=t+period+ms;
        const NS x=local.choose_local(start,true);
        verify(local.used&&x>=start&&x<start+period&&(x-local.edge)%period==period/2,
               "local_phase");
        ostringstream report;
        local.describe(report);
        verify(!local.other&&report.str().find("phase_peer_edge_ns")==string::npos,
               "invented_peer_edge");
        verify(local.choose_local(start,false)==start&&!local.used,"local_phase_disabled");
        local.edge=t-2*period;
        verify(local.choose_local(start,true)==start&&!local.used,"stale_local_edge");
    }
    const NS due=t+period;
    rejects("feedback_pair_stamp",[&]{tracking::Mark{due,due+ms,fresh}.check(due+period);});
    rejects("feedback_pair_stamp",[&]{tracking::Mark{due,due+maxLate+1,fresh}.check(due);});
}

void reference_checks(Side side) {
    Q q=(side==Side::Left?leftDegrees:rightDegrees).front();
    q[0]+=5.; // Outside the historical start window.
    for(double& x:q)x*=rad;
    check_start(q,side);
    Q invalid=q;invalid[4]=0;
    rejects("J5_exclusion",[&]{check_start(invalid,side);});
    invalid=q;invalid[2]*=-1;
    rejects("arm_branch",[&]{check_start(invalid,side);});
    invalid=q;invalid[0]=6.27;
    rejects("joint_travel",[&]{check_start(invalid,side);});

    Q reviewed=q;reviewed[5]+=.012325*rad;
    Reference ref{};
    ref.reads[0]={ms,2*ms,3*ms,4*ms,0,0,reviewed,q};
    ref.reads[1]={304*ms,305*ms,306*ms,307*ms,0,0,reviewed,q};
    constexpr NS now=308*ms;
    auto qualify=[&]{ref.qualify(now,&reviewed);};
    qualify();
    verify(ref.locked()==q && ref.locked()!=reviewed,"wrong_lock");
    ref.checkFirst(q,reviewed,now);
    rejects("first_six_axis_target_mismatch",[&]{ref.checkFirst(reviewed,reviewed,now);});
    tcp_limits::SendGate gate(q,reviewed);
    ref.reads[0].joint[5]+=.49*rad;
    qualify();
    verify(ref.locked()==q,"must_use_latest_target");
    ref.reads[0].joint[5]=q[5]+.51*rad;
    rejects("reference_changed",qualify);
    verify(!ref.qualified,"stale_lock");
    ref.reads[0].joint=q;
    ref.reads[0].actual[5]=q[5]+.501*rad;
    rejects("reference_actual_mismatch",qualify);
    ref.reads[0].actual=ref.reads[1].actual=q;
    reviewed[5]=q[5]+.501*rad;
    rejects("reference_changed_since_review",qualify);
    reviewed=q;
    LocalIK ik(q,side);
    const Q inside=ik.target({0,0,.999},q),outside=ik.target({0,0,1.001},q);
    reviewed=inside;
    qualify();
    ref.checkFirst(q,inside,now);
    rejects("EDG_tcp_mismatch",[&]{ref.checkFirst(q,outside,now);});
    reviewed=outside;
    rejects("tcp_changed_since_review",qualify);
}

void site_checks(Side side) {
    Arm a(side);
    const bool right=side==Side::Right;
    rejects("tracking_review_required",[&]{a.prepare(nullptr,Axes::XYZ);});
    const double pi=180*rad;
    // Two equivalent Euler encodings for the same physical user frame.
    CartesianPose user{{0,111.5,0},right?Rpy{pi,pi,pi}:Rpy{0,0,pi}};
    CartesianPose tool{{0,0,180},{0,0,(right?135:45)*rad+2*pi}};
    a.check_frames(user,tool);
    user.tran.x=.6;user.tran.z=.6;
    tool.rpy.rz+=.49*rad;
    a.check_frames(user,tool);
    tool.rpy.rz+=.02*rad;
    rejects("frame_setup",[&]{a.check_frames(user,tool);});
    tool.rpy.rz=(right?135:45)*rad;
    user.tran.x=.9;
    rejects("frame_setup",[&]{a.check_frames(user,tool);});
    user.tran.x=0;user.tran.y=95;
    rejects("frame_setup",[&]{a.check_frames(user,tool);});
    check_payload({2.0009,{.6,.6,50}});
    rejects("payload",[]{check_payload({2.0011,{0,0,50}});});
    rejects("payload",[]{check_payload({2,{.8,.8,50}});});

    a.r.status.current_tool_id=right?1:2;
    a.inspect();
    a.r.status.protective_stop=1;
    rejects("power_state_or_frame",[&]{a.inspect();});
    a.r.status.protective_stop=0;
    a.r.status.emergency_stop=1;
    rejects("power_state_or_frame",[&]{a.inspect();});
    a.r.status.emergency_stop=0;
    a.r.status.on_soft_limit=1;
    rejects("power_state_or_frame",[&]{a.inspect();});
    a.r.status.on_soft_limit=0;
    a.r.post_fixture=true;
    a.r.sim_rc=-19;
    rejects("controller_mode_unknown",[&]{a.setup();});
    a.r.sim_rc=0;
    for(int invalid:{-1,1}){
        a.r.sim_mode=invalid;
        rejects("simulation_or_mode_error",[&]{a.setup();});
    }
    a.r.sim_mode=0;
#ifdef ENABLE_SERVO_OUTPUT
    a.r.filter_rc=-3;
    a.ref.qualified=true;
    a.ref.reads[1].jointLo=a.ref.reads[1].jointHi=mono();
    rejects("none_filter",[&]{a.start();});
    verify(!a.edg&&!a.servo&&a.r.mode==-1,"filter_failed_before_edg");
#endif
    // A cancellation during the last input read must still veto the write.
    a.ref.qualified=true;
    a.ref.reads[1].jointLo=a.ref.reads[1].jointHi=mono();
    a.r.filter_rc=0;
    auto cancel=[] { throw runtime_error("cancelled_before_start"); };
    rejects("cancelled_before_start",[&]{a.start(cancel);});
    verify(!a.edg&&!a.servo&&a.r.mode==-1,"edg_after_cancel");
#ifdef ENABLE_SERVO_OUTPUT
    a.edg=true;
    rejects("cancelled_before_start",[&]{a.enter(cancel);});
    verify(!a.servo&&!a.r.enabled,"servo_after_cancel");
    a.edg=false;
#endif
    a.r.enabled=true;
    rejects("occupied",[&]{a.inspect();});
    a.login=a.edg=true;
#ifdef ENABLE_SERVO_OUTPUT
    static_assert(mode==Mode::Track && edg_mode==0);
    verify(string(binaryName)=="track_live","live_identity");
    a.servo=true;
    a.r.off_rc=-7;
#else
    static_assert(mode==Mode::Shadow && edg_mode==1);
    verify(string(binaryName)=="track_shadow","shadow_identity");
#endif
    a.stop();a.logout();a.stop();a.logout();
#ifdef ENABLE_SERVO_OUTPUT
    verify(a.r.order==vector<int>{1,2,3} && a.off_servo==-7 && a.uncertain,"servo_release");
#else
    verify(a.r.order==vector<int>{2,3} && a.off_servo==missing && !a.uncertain,"shadow_release");
#endif
    verify(a.r.mode==edg_mode && a.off_edg==0 && a.out==0,"cleanup");
}
} // namespace

int main() {
    try {
        phase_checks();
        for(auto side:{Side::Left,Side::Right}) {
            reference_checks(side);
            site_checks(side);
        }
        cout<<"PASS offline "<<binaryName<<" reference, geometry, interlocks, cleanup\n";
    } catch(const exception& e){cerr<<"FAIL "<<e.what()<<'\n';return 1;}
}
