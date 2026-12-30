// Offline only. Exercise the real receive, hold controller and post-release
// checks with a virtual clock and the in-tree SDK double (no login possible).
#if !defined(CONTRACT_TEST) || !defined(TRACKING)
#error "offline tracking contract only"
#endif
#include "survey.hpp"
#include "stub/JAKAZuRobot.h"
#include "fixture.hpp"
#include "timing.hpp"
namespace site {
NS virtual_now=sim::origin_ns;
NS test_now(){virtual_now+=1000;return virtual_now;}
void test_sleep(NS t){
    virtual_now=max(t,virtual_now);
}
}
#define mono test_now
#define sleepTo test_sleep
#include "session.hpp"
#undef sleepTo
#undef mono

namespace {
using namespace site;
constexpr bool live=mode==Mode::Track;
constexpr double shift_deg=trackcfg::post_deg+.01;
enum class End {normal,stale,release_failed,not_still,interrupted_stop,send_uncertain,post_position};

double number(const string& text,const string& key){
    const string name="\n"+key+"=";
    const auto i=text.find(name);
    verify(i!=string::npos,"missing_summary_field");
    return stod(text.substr(i+name.size()));
}

void rejection_diagnostics(){
    Recorder log{trackcfg::Limits(trackcfg::plan_speed_mm_s)};
    auto& prev=log.next();
    prev.s.frame=sim::origin_ns;prev.m.committed=true;
    prev.m.measured_speed=2.;prev.m.measured_mm[2]=3.;
    log.accept(prev.m);
    auto& row=log.next();auto& s=row.s;auto& m=row.m;
    s.pre=s.stat=s.post=0;s.frame=prev.s.frame+period;
    s.prevCtrl={1,992000000,255};s.a=s.b={2,8000000,1};
    ostringstream gap;log.diagnostics(gap);
    const auto text=gap.str();
    verify(number(text,"ctrl_prev_seq")==255 && number(text,"ctrl_seq")==1 &&
           number(text,"ctrl_advance")==2 && number(text,"ctrl_dt_ms")==16 &&
           number(text,"host_dt_ms")==8 && text.find("rejected_")==string::npos,
           "counter_gap_or_fabricated_measurement");
    m.feedback_valid=true;m.measured_speed=31.5;m.measured_mm[2]=-8.75;
    s.st.jointVel.jVel[3]=-2.25*rad;
    m.position_rate_valid=true;m.position_rate_mm_s=23.75;
    m.tangent_valid=m.follow_valid=true;m.along_mm=-.125;m.cross_mm=.0625;m.follow_joint=4;
    ostringstream failed;log.diagnostics(failed);
    const auto data=failed.str();
    verify(number(data,"rejected_speed_mm_s")==31.5 && number(data,"rejected_peak_dq_deg_s")==2.25 &&
           number(data,"rejected_position_rate_mm_s")==23.75 && number(data,"rejected_z_mm")==-8.75 &&
           number(data,"along_mm")==-.125 && number(data,"cross_mm")==.0625 &&
           number(data,"follow_joint")==4 && log.peak_speed==2. && log.lastMeasured[2]==3.,
           "rejected_vs_committed");
    // Three accepted targets, then one uncommitted candidate. A historical
    // position match must not change the postcheck or count the candidate.
    Recorder history{trackcfg::Limits(trackcfg::plan_speed_mm_s)};
    Q q=leftDegrees.front();
    for(auto& x:q)x*=rad;
    for(int i=0;i<4;++i){
        auto& r=history.next();
        r.s.cmd=q;r.m.candidate_valid=true;
        if(i==3)break;
        r.s.cmd[0]+=.001*i;r.m.committed=true;
        ++history.attempted;++history.returned_ok;history.accept(r.m);
    }
    ostringstream match;match<<'\n';
    history.nearest_after_stop(match,Side::Left,q);
    verify(number(match.str(),"post_nearest_slot")==0 && number(match.str(),"post_nearest_back")==2 &&
           number(match.str(),"post_nearest_mm")==0,"nearest_stop_target");
    ++history.attempted;
    ostringstream uncertain;
    history.nearest_after_stop(uncertain,Side::Left,q);
    verify(uncertain.str().empty(),"uncertain_stop_match");
}

void hold(Side side,End ending){
    const bool normal=ending==End::normal;
    const int count=normal?375:166;
    const bool right=side==Side::Right;
    Q q=right?rightDegrees.front():leftDegrees.front();
    for(auto& x:q)x*=rad;
    virtual_now=sim::origin_ns;
    Arm a(side);
    a.ref=sim::reference(q,q);
    a.clock={sim::stamp(-1),sim::origin_ns,3};
    a.login=a.edg=true;
    a.servo=a.r.enabled=live;
    a.r.status.current_tool_id=right?1:2;
    a.r.post_fixture=true;
    copy(q.begin(),q.end(),a.r.status.joint_position);
    const auto attitude=forward(q,side).rpy;
    copy(attitude.begin(),attitude.end(),a.r.status.cartesiantran_position+3);
    a.r.feedback.jointVal=joint(q);
    Controller c(a.ref,{},a.clock,Axes::XYZ,mode,side,trackcfg::Limits(trackcfg::plan_speed_mm_s));
    tracking::FeedbackSampler sampler;
    sampler.start(a.clock);
    Recorder log{trackcfg::Limits(trackcfg::plan_speed_mm_s)};
    string primary;
    for(int i=0;i<count+int(!normal);++i){
        auto& row=log.next();auto& s=row.s;
        s.due=sim::origin_ns+(i+1)*period;
        // At the default 32 ms timeout a frozen key permits three reuse
        // slots. Fail on slot 166 without changing any of the release tests.
        if(normal||i<=count-4)a.r.stamp=sim::stamp(i);
        sampler.slot=i;
        try{receive(a,s,c,sampler,row.m);}
        catch(const LimitError& e){primary=e.what();log.fault=e.value;break;}
        c.track({});
        c.cycle<JointValue>(s,row.m,test_now,[&](const JointValue& target){
            verify(live && vec(target.jVal)==q,"non_hold_or_shadow_send");
            ++log.attempted;++log.returned_ok;return 0;
        },[&]{test_sleep(c.earliest_send(s.due));});
        log.accept(row.m);
    }
    verify(log.committed==count && log.attempted==(live?count:0) && log.returned_ok==log.attempted,
           "hold_counts");
    if(normal)verify(primary.empty() && !log.rejected(),"hold_not_complete");
    else{
        const auto* s=log.rejected();
        verify(log.fault.metric && string(log.fault.metric)=="feedback_age_ms" &&
               log.fault.limit==trackcfg::feedback_timeout_ms && log.fault.actual>=log.fault.limit &&
               string(log.fault.op)=="ge","missing_feedback_age");
        verify(primary=="feedback_timeout" && s && !s->send && !s->done && s->rc==missing &&
               s->polls==0 && sampler.reused==3 && s->readDecision-sampler.latest.host>=ClockCheck::timeout &&
               string(s->readStage)=="pre_capture","wrong_rejection");
    }
    if(ending==End::release_failed)a.r.off_rc=-7;
    if(ending==End::not_still)a.r.status.robot_monitor_data.jointMonitorData[0].instVel=.1;
    if(ending==End::post_position){
        a.r.status.joint_position[0]+=shift_deg*rad;
        const auto changed=forward(vec(a.r.status.joint_position),side).rpy;
        copy(changed.begin(),changed.end(),a.r.status.cartesiantran_position+3);
    }
    if(ending==End::interrupted_stop)stop_signal=1;
    if(ending==End::send_uncertain)++log.attempted;
    a.stop();
    const auto audit=inspect_after_release(a,log,c.last_target(),normal);
    a.logout();stop_signal=0;
    verify(a.r.order==(live?vector<int>{1,2,3}:vector<int>{2,3}),"release_order");
    const bool skip=ending==End::release_failed||ending==End::interrupted_stop;
    verify(a.r.status_reads==int(!skip) && audit.attempted==!skip,"postcheck_not_bounded");
    ostringstream report;report<<setprecision(17);audit.diagnostics(report,side);
    const auto data=report.str();
    if(skip||ending==End::not_still)verify(data.empty(),"invented_post_data");
    if(ending==End::send_uncertain)verify(data.find("post_actual_rad=")==0 &&
        data.find("post_target_rad=")==string::npos && data.find("post_error_mm=")==string::npos,
        "uncertain_target");
    if(skip)verify(string(audit.state())=="skipped" &&
                   audit.detail==(ending==End::release_failed?"release_uncertain":"interrupted"),"skip");
    else if(ending==End::not_still||ending==End::send_uncertain)
        verify(string(audit.state())=="failed" &&
               audit.detail==(ending==End::not_still?"not_still":"post_send_uncertain"),"failed_post");
    else if(ending==End::post_position){
        const auto actual=vec(a.r.status.joint_position);
        const auto d=LocalIK(q,side).displacement(actual);
        verify(!audit.passed && audit.detail=="post_position" && audit.target==q && audit.actual==actual &&
               near(number(data,"post_max_deg"),shift_deg,1e-10) && number(data,"post_worst_joint")==1 &&
               near(number(data,"post_error_mm"),length(d),1e-10) &&
               near(number(data,"post_dx_mm"),d[0],1e-10) && near(number(data,"post_dy_mm"),d[1],1e-10) &&
               near(number(data,"post_dz_mm"),d[2],1e-10),"missing_stop_error");
    }else verify(audit.passed && string(audit.state())=="passed" &&
                 number(data,"post_error_mm")==0 && number(data,"post_max_deg")==0,"postcheck");
    ostringstream finalRow;log.diagnostics(finalRow);
    verify(finalRow.str().find("ctrl_advance=")==string::npos &&
           finalRow.str().find("rejected_")==string::npos,"invalid_reject_summary");
    if(!normal)verify(primary=="feedback_timeout","cause_changed");
}
}
int main(){
    try{
        static_assert(period==8000000 && maxLate==2000000);
        rejection_diagnostics();
        {
            Recorder log{trackcfg::Limits(trackcfg::plan_speed_mm_s)};
            for(int i=0;i<trackcfg::record_slots+2;++i){
                auto& m=log.next().m;
                m.measured_mm={0,0,i==1?100.:.01};
                log.accept(m);
            }
            log.next(); // rejected sample has no measured position
            log.observe();
            verify(log.peakMeasured==100. && log.peakMeasuredSlot==1 &&
                   log.lastMeasured[2]==.01 && log.oldest()==3,"full_run_displacement");
        }
        for(auto side:{Side::Left,Side::Right}){
            hold(side,End::normal);
            hold(side,End::stale);
            hold(side,End::post_position);
        }
        hold(Side::Left,End::not_still);
        hold(Side::Right,End::interrupted_stop);
        if(live){
            hold(Side::Left,End::release_failed);
            hold(Side::Right,End::send_uncertain);
        }
        cout<<"PASS "<<binaryName<<" simulated HOLD 375, stale at 166, release and readback\n";
    }catch(const exception& e){cerr<<"FAIL "<<e.what()<<'\n';return 1;}
}
