// Actual receive and controller guards, scripted EDG cache. No network or SDK.
#if !defined(CONTRACT_TEST) || !defined(TRACKING)
#error "use only with tests/stub"
#endif
#include "stub/JAKAZuRobot.h"
#include "timing.hpp"
#include "fixture.hpp"
#include <iostream>
namespace site {
NS nowNs=0,edge1=0,edge2=0,stallAt=0,wakeAt=0;
Tick before{},mid{},after{};
JAKAZuRobot* mock=nullptr;
double midSpeed=0,midForce=0;
NS sim_time(){
    nowNs+=100;
    mock->stamp=nowNs<edge1?before:(nowNs<edge2?mid:after);
    mock->feedback.jointVel.jVel[0]=mock->stamp==mid?midSpeed:0;
    mock->feedback.torqSensor.fx=mock->stamp==mid?midForce:0;
    mock->feedback.torqSensor.tx=.0001*double(mock->stamp[2]%5);
    return nowNs;
}
void sim_sleep(NS t){nowNs=max(t==stallAt?wakeAt:t,nowNs);}
}
#define mono sim_time
#define sleepTo sim_sleep
#include "site.hpp"
#undef sleepTo
#undef mono
#include "track_phase.hpp"
#include "track_plan.hpp"
namespace {
using namespace site;
template<class F> void rejects(const string& reason,F op){
    try{op();}catch(const runtime_error& e){if(e.what()==reason)return;throw;}
    throw runtime_error("accepted "+reason);
}
struct Worker {
    Arm arm{Side::Left};
    sim::Rig rig{Axes::Hold,mode};
    tracking::FeedbackSampler sampler{13};
    Sample s{};
    Slot next=0;
    double speed=0,force=0;
    Worker(){arm.clock={sim::stamp(-1),sim::origin_ns,3};sampler.start(arm.clock);}
    void read(NS offset,NS offset2=period,NS start=175409,Slot advance=2,NS delay=0){
        const Slot i=rig.control.issued();
        s={};s.due=sim::origin_ns+(i+1)*period;
        sampler.slot=i;
        mock=&arm.r;
        mock->feedback.jointVal=joint(sim::contact);
        midSpeed=speed;midForce=force;
        before=rig.control.last_key();
        mid=sim::stamp(next);after=sim::stamp(next+advance-1);
        nowNs=s.due-period+start;
        edge1=s.due+offset;edge2=s.due+offset2;
        // Simulate losing the CPU after one good read, before all later polls.
        stallAt=delay?s.due-period+2*sampler.step-sampler.leadTime:0;
        wakeAt=s.due+delay;
        receive(arm,s,rig.control,sampler,rig.metrics);
        if(s.b==after)next+=advance;
        else if(s.b==mid)++next;
    }
    void commit(){
        tracking::Mark mark{s.due,s.frame,s.b};
        mark.firstSeen=s.firstSeen;
        mark.pair(mark);
        auto stale=mark;
        stale.firstSeen=mark.host-trackcfg::feedback_timeout_ms*ms;
        rejects("feedback_timeout",[&]{mark.pair(stale);});
        ++stale.firstSeen;mark.pair(stale);
        auto& c=rig.control;
        c.track({});
        NS t=s.frame+25000;
        int n=0;
        c.cycle<JointValue>(s,rig.metrics,[&]{return t;},[&](const JointValue&){++n;t+=20000;return 0;},
                           [&]{t=max(t,c.earliest_send(s.due)+25000);});
        verify(c.last_sent()>=s.due&&c.last_sent()<=s.due+maxLate,"send_window");
        verify(rig.metrics.committed&&n==(mode==Mode::Track?1:0),"dispatch_count");
    }
};
void exercise(){
    Worker good;
    constexpr NS stride=tracking::FeedbackSampler::step;
    constexpr NS leadTime=tracking::FeedbackSampler::leadTime;
    constexpr NS firstPoll=-period+stride-leadTime;
    constexpr int expected=period/stride;
    for(int i=0;i<600;++i){
        good.read(firstPoll);
        const auto& s=good.s;
        verify(s.preReads==expected&&!s.preMissed&&!s.polls&&s.checkedFrames==1&&
              s.readReady==s.due-leadTime&&s.frame>=s.readReady&&s.frame<s.due&&
              s.firstSeen<s.due&&s.firstSeen==good.sampler.latest.host&&
              s.firstSeen==good.sampler.history[(good.sampler.total-expected)%13].end,
              "first_seen_replaced");
        good.commit();
    }
    verify(good.sampler.total==600*expected&&good.sampler.distinct==600&&
           good.sampler.dropped()==good.sampler.total-13,"history_wrap");
    // The final call straddled an update. Only the preceding sample is valid.
    Worker fallback;
    auto& f=fallback.s;
    f.due=sim::origin_ns+period;
    nowNs=sim::origin_ns;
    auto& feedback=fallback.arm.r.feedback;
    feedback.jointVal=joint(sim::contact);
    fallback.sampler.collect(f,[]{return nowNs;},sim_sleep,[&](NS begin){
        const bool last=begin==f.readReady;
        nowNs+=100;
        fallback.sampler.record(f,begin,nowNs,sim::stamp(0),sim::stamp(last?1:0),
                                0,0,0,feedback,fallback.rig.control,fallback.rig.metrics);
    });
    verify(f.preReads==expected&&f.checkedFrames==1&&!f.reused&&
           fallback.s.firstSeen<fallback.s.due&&fallback.s.b==sim::stamp(0)&&
           fallback.sampler.torn==1,"torn_overwrote_snapshot");
    fallback.commit();
    Worker slow;
    slow.read(firstPoll);slow.commit();
    const NS firstGood=slow.s.firstSeen;
    slow.read(150000);
    verify(!slow.s.polls&&slow.s.reused&&slow.s.firstSeen==firstGood&&
           !slow.s.checkedFrames&&slow.s.frame<slow.s.due,"waited_for_update");
    slow.commit();
    Worker early;
    early.read(firstPoll);
    early.rig.control.track({});
    rejects("missed_slot",[&]{
        early.rig.control.cycle<JointValue>(early.s,early.rig.metrics,[&]{return early.s.frame;},
                                            [](const JointValue&)->int{throw runtime_error("early_send");});
    });
    verify(!early.rig.control.issued(),"committed_before_tick");
    Worker delayed;
    delayed.read(firstPoll);delayed.commit();
    delayed.read(-leadTime,period,period-1000);
    verify(delayed.s.preMissed==expected&&!delayed.s.preReads&&delayed.s.reused,"catchup");
    delayed.commit();
    // PAIR #497 and #495 timing scenarios only. No reconstruction of either
    // missing command or assertion that the actual peer would have been ready.
    Worker inTime;
    inTime.read(firstPoll);inTime.commit();
    inTime.read(firstPoll,period,0,2,1550000);
    verify(inTime.s.preReads==1&&inTime.s.preMissed==expected-1&&!inTime.s.polls&&
           inTime.s.frame>=inTime.s.due+1550000&&inTime.s.firstSeen<inTime.s.due&&
           inTime.s.checkedFrames==1,"late_snapshot");
    inTime.commit();
    Worker missed;
    missed.read(firstPoll);missed.commit();
    rejects("snapshot_deadline",[&]{missed.read(firstPoll,period,0,2,3950140);});
    verify(missed.s.checkedFrames==1&&missed.s.preReads==1&&!missed.s.polls&&
           !missed.s.frame&&missed.rig.control.issued()==1,"late_accepted");
    constexpr NS timeout=trackcfg::feedback_timeout_ms*ms;
    for(Slot advance:{2,3}){
        if((advance-1)*period>=timeout)continue;
        Worker gap;
        gap.read(-leadTime);gap.commit();
        const NS first=gap.s.firstSeen;
        if(advance*period<timeout){
            for(Slot j=1;j<advance;++j){
                gap.read(3*ms);
                verify(gap.s.reused&&string(gap.s.readStage)=="cached"&&
                       gap.s.firstSeen==first&&gap.sampler.latest.host==first&&
                       gap.s.b==sim::stamp(0)&&!gap.s.checkedFrames,"reused_renewed");
                gap.commit();
                verify(gap.rig.metrics.reused,"repeat_was_counted");
            }
        }
        gap.read(-leadTime,-leadTime,175409,advance);
        verify(string(gap.s.feedbackGapKind)=="source_gap"&&!gap.s.reused&&
               gap.s.checkedFrames==1&&gap.s.b==sim::stamp(advance)&&
               gap.sampler.distinct==2&&gap.sampler.lost==advance-1&&gap.s.firstSeen>first,"false_skip");
        gap.commit();
    }
    Worker expired;
    expired.read(firstPoll);
    expired.commit();
    const NS first=expired.s.firstSeen;
    rejects("feedback_timeout",[&]{
        for(NS i=1;i<=timeout/period+1;++i){
            expired.read(3*ms);
            verify(expired.s.reused&&expired.s.firstSeen==first&&!expired.s.checkedFrames,
                   "duplicate_guard");
            expired.commit();
        }
    });
    verify(expired.sampler.latest.host==first&&expired.s.due+maxLate-first>=timeout,
           "premature_timeout");
    // PAIR 1798526973595676896, right 438. A long cabinet interval
    // followed by a short one must not change the host send deadline.
    const Tick a140{1798526696,180193554,140},a141{1798526696,190229765,141};
    constexpr NS seen140=17732564767804LL,seen141=17732574767387LL;
    ClockCheck pairClock{a140,seen140,3};
    verify(pairClock.accept(a141,seen141,true),"pair_438_rejected");
    verify(pairClock.accept({a141[0],a140[1]+2*period,142},seen140+2*period,true),"short_gap");
    ClockCheck stale{a140,seen140,3};
    rejects("feedback_timeout",[&]{stale.accept(a141,seen140+timeout,true);});
    for(Tick bad:{Tick{a140[0],a140[1]-1,141},Tick{a140[0],a140[1],141},
                 Tick{a140[0],a140[1]+period,142},Tick{a140[0],a140[1]+period*2,141},
                 Tick{a140[0],a140[1]+period/2,141},Tick{a140[0],a140[1]+period+period/2,141},
                 Tick{a140[0],a140[1]+timeout+1,141},Tick{a141[0],a141[1],140}}){
        rejects("timestamp_or_count_gap",[&]{stale.accept(bad,seen141,true);});
    }
    for(unsigned long dt:{period/2+1,period+period/2-1}){
        ClockCheck good_clock{a140,seen140,3};
        verify(good_clock.accept({a140[0],a140[1]+dt,141},seen141,true),"time_counter_edge");
    }
    Startup warm;
    ClockCheck anchor;
    for(unsigned i=0;i<12;++i){
        const auto offset=static_cast<unsigned long>(i*period+(i%2?2036211:0));
        verify(warm.accept({a140[0],a140[1]+offset,140+i},seen140+offset,anchor),"warm_jitter");
    }
    verify(warm.ready(anchor),"warm_not_qualified");
    Worker invalid;
    Tick wrong=sim::stamp(1);
    wrong[1]+=timeout+1;
    rejects("timestamp_or_count_gap",[&]{
        invalid.sampler.record(invalid.s,sim::origin_ns,sim::origin_ns+ms,wrong,wrong,
                               0,0,0,invalid.arm.r.feedback,invalid.rig.control,invalid.rig.metrics);
    });
    verify(!invalid.s.checkedFrames&&!invalid.sampler.lost,"invalid_stamp_counted");
    // 254 -> 255 -> 0. Both snapshots must pass their own
    // guards, but the output clock advances only once and uses the latest key.
    Worker between;
    between.read(firstPoll);
    between.commit();
    between.read(firstPoll,-leadTime);
    verify(between.s.checkedFrames==2&&between.sampler.distinct==3&&
           between.s.b==sim::stamp(2)&&between.s.firstSeen<=between.s.frame&&
           between.rig.control.issued()==1,"lost_intermediate_frame");
    between.commit();
    verify(between.rig.control.issued()==2&&between.rig.control.last_key()==sim::stamp(2),
           "wrong_latest_snapshot");
    between.read(firstPoll);
    verify(between.s.checkedFrames==1&&between.s.b==sim::stamp(3),"bad_next_slot");
    between.commit();
    // A speed spike in an intermediate frame cannot establish a stationary baseline.
    Worker cold;
    cold.speed=1.;
    rejects("baseline_moving",[&]{cold.read(firstPoll,-leadTime);});
    Worker surge;
    for(int i=0;i<lead;++i){surge.read(firstPoll);surge.commit();}
    // Put this dispatch exactly one good sample below the settle threshold.
    tracking::Steady gate;
    for(int i=0;i<trackcfg::settle_slots;++i)
        verify(!gate.slot(sim::contact,0,0,false),"early_stationary");
    verify(gate.count==trackcfg::settle_slots-1,"settle_precondition");
    surge.speed=.2;
    surge.read(firstPoll,-leadTime);
    const auto& warnings=surge.rig.control.speed_warnings();
    verify(surge.s.checkedFrames==2&&warnings.tcp==1&&warnings.joint==1&&warnings.first==lead,
           "lost_intermediate_warning");
    const auto& snap=surge.rig.control.snapshot();
    verify(snap.measured_speed==0&&snap.settle_mask&gate.tcp_rate&&snap.settle_mask&gate.joint_rate,
           "intermediate_limit_masked");
    verify(!gate.slot(sim::contact,0,snap.settle_mask,false)&&gate.count==0,"bad_slot_counted");
    surge.commit();
    verify(surge.rig.control.issued()==lead+1&&warnings.tcp==1&&warnings.joint==1,"warning_recounted");
    surge.speed=0;
    surge.read(firstPoll,-leadTime);
    verify(surge.s.checkedFrames==2&&!surge.rig.control.snapshot().settle_mask,"fresh_after_spike");
    verify(!gate.slot(sim::contact,0,surge.rig.control.snapshot().settle_mask,false)&&gate.count==1,
           "double_counted_slot");
    surge.commit();
    surge.read(3*ms);
    verify(surge.s.reused&&!gate.slot(sim::contact,0,0,surge.s.reused)&&gate.count==1,
           "repeat_proved_steady");
    surge.commit();
    for(int i=1;i<trackcfg::settle_slots;++i){
        const bool settled=gate.slot(sim::contact,0,0,false);
        verify(settled==(i+1==trackcfg::settle_slots),"recovery_count");
    }
    verify(!gate.slot(sim::contact,0.001,0,false)&&gate.count==0,"yaw_changed_while_steady");
    std::cout<<"PASS middle frame breaks 24/25, fresh pair counts once, reuse +0, yaw resets\n";
    surge.force=80.;
    rejects("raw_wrench_limit",[&]{surge.read(firstPoll,-leadTime);});
    verify(surge.rig.control.issued()==lead+3&&surge.rig.control.faulted(),"warning_masked_force");
    Worker overload;
    overload.force=80.;
    rejects("raw_wrench_limit",[&]{overload.read(firstPoll,-leadTime);});
    verify(!overload.s.polls&&!overload.s.checkedFrames&&!overload.rig.control.issued()&&
           overload.rig.control.faulted(),"missed_force");
    Worker late;
    rejects("snapshot_deadline",[&]{late.read(-leadTime,period,period+4177532);});
    verify(!late.s.polls&&!late.s.frame,"late_accepted");
    Worker old;
    rejects("no_checked_feedback",[&]{old.read(3*ms);});
    verify(old.sampler.duplicates==expected&&!old.s.frame&&old.sampler.latest.host==sim::origin_ns,"renewed");
    Worker failure;
    failure.arm.r.read_rc=-19;
    rejects("feedback_pre_rc",[&]{failure.read(-leadTime);});
    Worker torn;
    auto& b=torn.sampler;
    b.record(torn.s,sim::origin_ns,sim::origin_ns+ms,sim::stamp(-1),sim::stamp(0),
             0,0,0,torn.arm.r.feedback,torn.rig.control,torn.rig.metrics);
    verify(b.torn==1&&!b.distinct&&!torn.s.checkedFrames&&b.latest.key==sim::stamp(-1),"crossed_published");
    Worker changed;
    changed.read(-leadTime);
    auto& state=changed.arm.r.feedback;
    const Tick key=changed.s.b;
    for(double* field:{&state.jointVal.jVal[0],&state.jointVel.jVel[0],&state.torqSensor.fx}){
        const double saved=*field;
        *field+=.01;
        rejects("snapshot_changed",[&]{
            changed.sampler.record(changed.s,nowNs,nowNs+100,key,key,0,0,0,
                                   state,changed.rig.control,changed.rig.metrics);
        });
        *field=saved;
    }
    verify(changed.s.checkedFrames==1,"repeat_rechecked");
}
}
int main(){exercise();std::cout<<"EDG per-frame guards, latest snapshot, paired age and rejection paths OK\n";}
