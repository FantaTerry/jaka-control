// Dual worker contract. Only in-tree stubs and local socketpairs, no SDK.
#if !defined(CONTRACT_TEST) || !defined(TRACKING) || !defined(ENABLE_SERVO_OUTPUT)
#error "use the offline tracking stub with the send branch compiled"
#endif
#include "stub/JAKAZuRobot.h"
#define main unused_dispatch_main
#include "track_driver.cpp"
#undef main
#include "fixture.hpp"
#include "survey.hpp"

namespace {
using namespace site;
template<class F> void rejects(const string& expected,F f){
    try{f();}catch(const runtime_error& e){if(expected==e.what())return;throw;}
    throw runtime_error("expected "+expected);
}
template<class F> void both(F f){
    exception_ptr failed[2];
    auto worker=[&](int j){
        try{f(j);}catch(...){failed[j]=current_exception();}
    };
    thread left(worker,0);
    worker(1);
    left.join();
    for(auto& error:failed)if(error)rethrow_exception(error);
}
void locked(const tracking::Plan& plan,carry::JointPair q){
    Exchange exchange;
    const NS begin=mono();
    both([&](int j){
        Arm a(arm_side(j));
        for(int k=0;k<2;++k){
            const auto t=begin-(7-4*k)*ms;
            a.ref.reads[k]={t,t+ms,t+2*ms,t+3*ms,0,0,q[j],q[j]};
        }
        a.ref.qualify(begin,&plan.q[j]);
        Coordinator c(plan,-1);
        c.lock(a,exchange,[&]{a.ref.fresh(mono());});
        verify(!a.login&&!a.edg&&!a.servo&&a.r.order.empty(),"unexpected_sdk_call");
        if(j)verify(c.base==tracking::origin(q)&&c.motion.has_value(),"lock_not_used");
    });
    cout<<"PASS both workers locked speed="<<plan.limits.plan<<" elapsed_ms="
        <<(mono()-begin)/double(ms)<<" lock_budget_ms="<<trackcfg::pair_lock_ms<<" SDK=0\n";
}
void anchor_checks(){
    carry::JointPair q{test1224::leftDegrees.front(),test1224::rightDegrees.front()};
    for(auto& a:q)for(double& x:a)x*=rad;
    const auto home=tracking::origin(q);
    auto packet=[&](int end){
        ostringstream wire;
        wire<<setprecision(17)<<"V2 both 4 PAIR 0\n";
        for(auto& arm:q)for(double x:arm)wire<<x<<" ";
        wire<<"\n2";
        for(int t:{0,end}){
            wire<<" "<<t;
            for(auto& arm:home)for(double x:arm)wire<<" "<<x;
        }
        istringstream in(wire.str());
        return tracking::Plan(in);
    };
    auto moved=q;
    moved[0][0]+=.0001;
    const auto slow=packet(1000),short_leg=packet(64);
    locked(slow,moved);
    locked(short_leg,q);
    const auto result=tracking::check_path(slow,moved,3,NoBarrier{});
    verify(carry::separation(result.goal.goal,home)<1.e-9,"absolute_endpoint_moved");
    // Only a small lock shift and still inside the TCP speed bound. The
    // candidate was stationary but the changed segment violates dynamics.
    rejects("planned_jerk",[&]{locked(short_leg,moved);});
    int checked=0;
    rejects("cancelled_before_start",[&]{
        tracking::check_path(slow,moved,3,[&]{if(++checked==4)throw runtime_error("cancelled_before_start");});
    });
    verify(checked==4,"ignored_abort");
    cout<<"PASS changed lock, unchanged absolute HOME, short segment rejected before EDG\n";
}
enum class Case {ok,bad_feedback,right_error,left_unknown,skew};
void dispatch(Case test){
    Exchange exchange;
    struct Result {sim::Frame frame{};bool paired=false,local=false;string failure;};
    Result result[2];
    atomic<int> calls{0};
    const NS limit=mono()+100*ms;
    both([&](int j){
        auto& out=result[j];
        sim::Rig rig(Axes::XYZ,Mode::Track);
        int fd[2];
        verify(!socketpair(AF_UNIX,channel_type,0,fd),"local_socket");
        Bridge bridge{fd[0],mono()};
        Peer peer{-1};
        Sample slot{};
        slot.due=limit-period;
        auto& s=out.frame;
        s=rig.sample();
        if(!j&&test==Case::bad_feedback)s.pre=-1;
        const auto offset=j?trackcfg::skew_us*1000LL+(test==Case::skew):0;
        NS time=s.frame+offset;
        rig.control.track({});
        try{
            rig.control.cycle<sim::Joint>(s,rig.metrics,[&]{return time;},[&](const sim::Joint&){
                ++calls;
                while(calls.load()!=2){verify(mono()<limit,"second_worker_missing");this_thread::yield();}
                if(!j&&test==Case::left_unknown)throw runtime_error("result_unknown");
                time+=25000;
                return j&&test==Case::right_error?-5:0;
            },[&]{exchange.release(j,0,peer,bridge,slot,mono(),limit);});
            out.local=rig.metrics.committed;
            exchange.ack(j,0,rig.control.last_sent(),slot);
            out.paired=true;
        }catch(const runtime_error& e){
            exchange.fail(j);
            out.failure=e.what();
        }
        close(fd[0]);close(fd[1]);
    });
    const auto& l=result[0];
    const auto& r=result[1];
    verify(l.paired==(test==Case::ok)&&r.paired==l.paired,"bad_pair_commit");
    verify(calls.load()==(test==Case::bad_feedback?0:2),"bad_attempt_count");
    if(test==Case::bad_feedback)
        verify(l.failure=="incoherent_feedback"&&exchange.first_failure==0,"first_fault_lost");
    if(test==Case::right_error)
        verify(l.local&&!r.local&&r.frame.done&&r.frame.rc==-5&&exchange.first_failure==1,
               "right_rejection_lost");
    if(test==Case::left_unknown)
        verify(!l.local&&r.local&&l.frame.send&&!l.frame.done&&l.frame.rc==missing&&exchange.first_failure==0,
               "unknown_return_lost");
    if(test==Case::skew)
        verify(l.local&&r.local&&l.failure=="send_skew"&&r.failure==l.failure,"skew_not_rejected");
    cout<<"PASS paired dispatch attempts="<<calls.load()<<" local="<<l.local<<r.local
        <<" paired="<<l.paired<<" failures="<<l.failure<<"/"<<r.failure<<"\n";
}
// The real tracking parser, lock and release path with no opposite arm or FD.
void single(int j){
    int fds[2];
    verify(!socketpair(AF_UNIX,channel_type,0,fds),"single_socket");
    const string side=names[j],other=names[1-j];
    string words[]{"mock",side,"xyz","123456","-1","-1","track4",trackcfg::digest};
    char* argv[8];
    auto args=[&]{
        for(int i=0;i<8;++i)argv[i]=words[i].data();
        return Args(8,argv);
    };
    rejects("not_local_socket",args);
    words[4+j]=to_string(fds[0]);
    words[4+1-j]=to_string(fds[1]);
    rejects("inactive_side",args);
    words[4+1-j]="-1";
    words[7]="changed";rejects("track_profile",args);
    words[7]=trackcfg::digest;
    words[6]="track";rejects("track_profile",args);
    words[6]="track4";
    const Args a=args();
    Session t(a);
    Q q=(j?test1224::rightDegrees:test1224::leftDegrees).front();
    for(auto& x:q)x*=rad;
    auto reviewed=[&](const string& selected,const string& digest,const string& path){
        ostringstream out;
        out<<"TRACK-4 test "<<binaryName<<" 123456 "<<mono()<<" "<<wall()<<" "
           <<selected<<" "<<digest<<" Y\n0 0 0 0 0 0\nV2 "<<path<<" 4 CARRY 0\n"
           <<setprecision(17);
        for(double x:q)out<<x<<" ";
        out<<"\n2 0 0 0 0 1000 0 0 0.1\n";
        istringstream in(out.str());
        return review(t,in,"test");
    };
    rejects("review_invalid",[&]{reviewed(other,trackcfg::digest,side);});
    rejects("review_invalid",[&]{reviewed(side,"changed",side);});
    rejects("plan_selection",[&]{reviewed(side,trackcfg::digest,other);});
    const auto p=reviewed(side,trackcfg::digest,side);
    verify(p.mask==(1<<j)&&p.coordinator(j)&&a.fd[1-j]==-1&&t.reviewed[j]==q,
           "single_plan");
    verify(owner_id(t)=="123456 "+string(binaryName)+" "+trackcfg::digest+" "+side,"owner_binding");
    rejects("inactive_receipt",[&]{receipt(t,1-j,"prelogin");});
    Shared<Exchange> shared(a.mask);
    auto& exchange=*shared;
    Arm arm(arm_side(j));
    arm.ref=sim::reference(q,q);
    Coordinator c(p,-1);
    c.lock(arm,exchange);
    verify(c.motion&&c.base[j]==forward(q,arm.side).xyz_mm&&!arm.login&&!arm.edg&&!arm.servo,
           "single_lock");
    verify(!exchange.origin[0].seq&&!exchange.origin[1].seq,"invented_peer_lock");
    auto& bridge=t.supervisor[j];
    bridge.heartbeat=mono();
    Peer peer{-1};
    Sample sample{};
    const NS now=mono();
    exchange.release(j,0,peer,bridge,sample,now+ms,now+100*ms);
    exchange.ack(j,0,mono(),sample);
    verify(sample.syncReady>=now+ms&&sample.syncReturn>=sample.syncReady&&
           !sample.syncPeer&&!sample.paired_commit&&sample.skewNs==-1&&
           !exchange.ready[j].seq&&!exchange.sent[j].seq,"single_release");
    rejects("inactive_worker",[&]{exchange.ack(1-j,0,mono(),sample);});
    rejects("missed_slot",[&]{exchange.release(j,1,peer,bridge,sample,now,now);});
    const NS cancel[2]{1,mono()};
    verify(send(fds[1],cancel,sizeof cancel,0)==sizeof cancel,"cancel_write");
    bool stopped=false;
    try{exchange.release(j,1,peer,bridge,sample,mono(),mono()+100*ms);}
    catch(const Stopped&){stopped=true;}
    verify(stopped,"single_cancel_ignored");
    rejects("cancelled_before_start",[&]{c.lock(arm,exchange,[&]{bridge.startup();});});
    ::close(fds[0]);::close(fds[1]);
    cout<<"PASS single "<<side<<" selection, digest, lock, local release, deadline and cancel, peer FD=-1 SDK=0\n";
}
void heartbeat(){
    const auto age=Bridge::lease;
    Bridge::check_lease(ms,ms+age-ms);
    Bridge::check_lease(ms,ms+age);
    rejects("python_heartbeat_timeout",[&]{Bridge::check_lease(ms,ms+age+ms);});
    int fd[2];
    verify(!socketpair(AF_UNIX,channel_type,0,fd),"local_socket");
    const NS msg[2]{0,mono()};
    Bridge b{fd[0],msg[1]-age-ms};
    verify(send(fd[1],msg,sizeof(msg),0)==sizeof(msg),"heartbeat_inject");
    rejects("python_heartbeat_timeout",[&]{b.control();});
    verify(b.heartbeat==msg[1]-age-ms,"renewed_after_timeout");
    close(fd[0]);close(fd[1]);
    cout<<"PASS heartbeat 499/500/501 ms and late renewal rejection\n";
}

// Full controllers with the existing eight-packet delayed feedback fixture.
// The clearance interval below is a synthetic input, never a station default.
void delayed_grasp(const tracking::Plan& plan,ostream* csv){
    if(csv)*csv<<setprecision(15)<<"slot,ms,zone,key,state,segment,tau_ms,request,scale,pause,ready,human,mask,left_steady,right_steady,left_goal_z,right_goal_z,left_feedback_z,right_feedback_z,reason,cause,left_commit,right_commit\n";
    using carry::State;
    auto motion=plan.motion(plan.q);
    const auto home=tracking::origin(plan.q);
    const int duration=int(motion.travel_slots()*carry::dt_ms);
    verify(duration==26336||duration==73232,"unknown_grasp_duration");
    const int boundary=duration==26336?9240:24848;
    sim::Rig arms[]={sim::Rig(Axes::XYZ,mode,plan.q[0],{},Side::Left,{},plan.limits),
                     sim::Rig(Axes::XYZ,mode,plan.q[1],{},Side::Right,{},plan.limits)};
    tracking::Steady still[2];
    tracking::SettleWatch watch;
    carry::Inputs in;
    in.zone_clear_ms=160;
    carry::Sample current;
    current.goal=home;
    int stable=0,tick=0;
    double tau=0;
    auto step=[&](string_view zone="ALLOW",string_view key="."){
        in.now=tick*carry::dt_ms;
        ++in.monitor.seq;in.monitor.ms=in.now;in.monitor.action=zone;
        in.monitor.reason=zone=="PAUSE"?"zone_intrusion":"monitor";
        in.monitor.scale=zone=="PAUSE"?0.:zone=="SLOW"?.30:1.;
        in.key=key;
        sim::Frame frames[]{arms[0].sample(),arms[1].sample()};
        carry::TcpPair measured;
        bool settled=stable>=trackcfg::settle_slots;
        for(int j:{0,1}){
            auto& f=frames[j];auto& c=arms[j].control;
            c.observe(f.b,f.frame,joints(f.st.jointVal.jVal),joints(f.st.jointVel.jVel),
                      six(f.st.torqSensor),arms[j].metrics);
            measured[j]=c.measured_tcp();
            const bool ok=still[j].slot(c.last_target(),c.last_yaw(),c.snapshot().settle_mask,false);
            settled=settled&&ok;
        }
        if(tick>=lead){
            const auto previous=current;
            current=motion.step(in,measured,settled);
            const bool same=current.goal==previous.goal&&current.yaw_rad==previous.yaw_rad;
            stable=same?stable+1:0;
            watch.check(current.state,same,current.pair.settled);
            if(current.state==State::Paused)
                verify(settled&&same&&current.pair.settled,"premature_paused");
            const double next=duration*current.progress;
            verify(next>=tau-1.e-7&&next<=tau+carry::dt_ms+1.e-7,"delayed_catchup");
            tau=next;
        }else ++stable;
        for(int j:{0,1}){
            auto& arm=arms[j];
            arm.control.track(sub(current.goal[j],home[j]),current.yaw_rad);
            arm.run(frames[j]);
            verify(arm.metrics.committed&&arm.control.issued()==tick+1,"lost_local_command");
        }
        if(csv)*csv<<tick<<','<<in.now<<','<<zone<<','<<key<<','<<carry::name(current.state)
            <<','<<current.segment_id<<','<<tau<<','<<current.requested<<','<<current.scale
            <<','<<current.pause_id<<','<<current.can_resume<<','<<current.human_required
            <<','<<current.restrictions<<','<<still[0].count<<','<<still[1].count
            <<','<<current.goal[0][2]<<','<<current.goal[1][2]<<','<<measured[0][2]<<','<<measured[1][2]
            <<','<<current.reason<<','<<current.pause_reason<<','<<arms[0].control.issued()
            <<','<<arms[1].control.issued()<<'\n';
        ++tick;
    };
    auto report=[&](const char* event){
        cout<<setprecision(13)<<"DELAY8 "<<event<<" slot="<<tick-1<<" tau="<<tau<<" state="
            <<carry::name(current.state)<<" segment="<<current.segment_id<<" pause="<<current.pause_id
            <<" scale="<<current.scale<<" settled_counts="<<still[0].count<<","<<still[1].count
            <<" resume="<<current.can_resume<<" z="<<current.goal[0][2]<<","<<current.goal[1][2]<<"\n";
    };
    for(int i=0;i<lead+30;++i)step();
    step("ALLOW","S");
    while(tau<boundary-40-1352-.001&&tick<duration/carry::dt_ms)step();
    for(int i=0;i<505;++i)step("SLOW");
    verify(abs(tau-boundary+40)<1.e-6&&current.scale==.30,"delayed_approach");
    report("approach");
    const auto prior=current.goal;
    for(int pass=1;pass<=2;++pass){
        // A valid R may already have entered lift before the second intrusion.
        // Stop in the action actually active at that instant, never rewind.
        const int entered=current.segment_id;
        verify(pass==1?entered==3:entered==4,"delayed_wrong_action");
        for(int k=1;k<=trackcfg::settle_timeout_slots&&current.state!=State::Paused;++k){
            const auto rate=current.scale;
            step("PAUSE");
            if(k==1||k==20)report(k==1?"invasion":"braking_20");
            verify(current.requested==0&&current.scale<=rate&&current.segment_id==entered,"delayed_boundary");
            if(pass==1)verify(current.goal[0][2]==prior[0][2]&&current.goal[1][2]==prior[1][2],"lifted");
        }
        verify(current.pause_id==pass&&current.state==State::Paused,"delayed_not_stopped");
        report("paused");
        const auto held=current.goal;
        for(int k=0;k<=20;++k){
            step("ALLOW",k==0||k==20?"R":".");
            verify(current.state==State::Paused&&current.goal==held&&current.can_resume==(k==20),
                   "delayed_early_resume");
        }
        report("clear");
        for(int k=0;k<10;++k)step("ALLOW",k?".":"R");
        verify(current.state==State::Resuming,"delayed_not_resuming");
        report("resume_10");
    }
    for(int i=0;i<2*duration/carry::dt_ms&&current.state!=State::Done;++i)step();
    verify(current.state==State::Done&&current.progress==1&&current.pair.settled,"delayed_not_complete");
    report("complete");
    cout<<"PASS 8-slot feedback speed="<<plan.limits.plan<<" commits_per_side="<<tick<<" SDK=0\n";
}
}
int main(int argc,char** argv){
    try{
        if((argc==2||argc==3)&&string(argv[1])=="--locked"){
            const tracking::Plan p(cin);
            verify(p.mask==3,"grasp_requires_both");
            locked(p,p.q);
            ofstream trace;
            if(argc==3){
                trace.exceptions(ios::badbit|ios::failbit);
                trace.open(argv[2]);
            }
            delayed_grasp(p,argc==3?&trace:nullptr);
            if(argc==3)trace.close();
        }else{
            verify(argc==1,"arguments");
            anchor_checks();
            heartbeat();
            for(int j:{0,1})single(j);
            for(auto test:{Case::ok,Case::bad_feedback,Case::right_error,Case::left_unknown,Case::skew})
                dispatch(test);
        }
    }catch(const exception& e){cerr<<"FAIL "<<e.what()<<"\n";return 1;}
}
