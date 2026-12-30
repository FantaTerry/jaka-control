#ifndef TRACKING
#error "tracking target only"
#endif
#include "enroll.hpp"
#include "track_wire.hpp"
#include "track_exchange.hpp"
#include "path_check.hpp"
#include <optional>
#include <dlfcn.h>
namespace site {
struct Position {Slot slot; V xyz; bool steady,qualified,reused; tracking::Mark mark; Feedback feedback{};};
struct Decision {
    Slot slot;
    carry::TcpPair offset;
    bool done,quit;
    tracking::Mark right;
    double yaw_rad=0;
    MotionFact motion{};
};
struct Exchange {
    const int mask;
    explicit Exchange(int active=3):mask(active){}
    std::atomic<int> first_failure{-1};
    void fail(int j){
        int empty=-1;
        first_failure.compare_exchange_strong(empty,j);
    }
    Publication<Q> origin[2];
    Publication<Position> left;
    Publication<Decision> right;
    Publication<NS> ready[2],sent[2];
    void release(int j,Slot i,Peer& peer,Bridge& app,Sample& s,NS earliest,NS limit){
        verify(mask&(1<<j),"inactive_worker");
        verify(earliest<=limit,"send_window");
        if(mono()<earliest)sleepTo(earliest);
        const bool stop=app.control();
        peer.connected();
        s.syncReady=mono();
        if(mask==3){
            ready[j].publish(i,stop?0:s.syncReady,limit);
            s.syncPeer=ready[1-j].take(i,limit);
            if(!s.syncPeer)throw Stopped{};
        }
        s.syncReturn=mono();
        if(stop)throw Stopped{};
        peer.connected();
        if(app.control())throw Stopped{};
        verify(first_failure.load()<0,"peer_lost");
        verify(mono()<=limit,mask==3?"peer_timeout":"missed_slot");
    }
    void ack(int j,Slot i,NS stamp,Sample& s){
        verify(mask&(1<<j),"inactive_worker");
        if(mask!=3)return;  // Controller::cycle already committed this local slot.
        const NS limit=s.due+period;
        sent[j].publish(i,stamp,limit);
        s.skewNs=std::abs(stamp-sent[1-j].take(i,limit));
        at_most(s.skewNs,trackcfg::skew_us*1000LL,"send_skew_ns","send_skew");
        s.paired_commit=true;
    }
};
struct Coordinator {
    const tracking::Plan& plan;
    Events events;
    std::optional<carry::TrackMotion> motion;
    carry::TcpPair base{},goal{};
    tracking::Steady steady;
    int stable=0;
    tracking::SettleWatch settle_watch;
    tracking::HandGate hand;
    bool announced=false;
    carry::TcpPair displayed{};
    carry::Sample state{};
    FeedbackPair feedback{};
    // The coordinator owns the active feedback. A shadow target can never
    // be evidence of physical travel or stopping distance.
    NS started=-1,braking=-1;
    Slot firstLegMs=-1,brakeMs=-1;
    double peakPair=-1,peakStream=-1,brakeMeasured=-1,brakeCmd=-1;
    carry::TcpPair stopOrigin{},stopCmd{};
    void monitor(NS stamp,const carry::Sample& out,const carry::TcpPair& measured,bool fresh){
        using carry::State;
        if(mode!=Mode::Track)return;
        if(fresh){
            if(plan.mask==3)peakPair=std::max(peakPair,length(sub(sub(measured[1],measured[0]),sub(goal[1],goal[0]))));
            peakStream=std::max(peakStream,out.stream_error_mm);
        }
        if(started<0&&out.state==State::Running)started=stamp;
        if(started>=0&&firstLegMs<0&&(out.turn_settled||
           (plan.stream()&&out.state==State::Idle&&state.state==State::Running&&out.segment_id==1)))
            firstLegMs=(stamp-started+ms-1)/ms;
        if(out.state==State::Braking&&braking<0){braking=stamp;stopOrigin=measured;stopCmd=goal;}
        if(braking>=0){
            brakeMeasured=std::max(brakeMeasured,carry::separation(stopOrigin,measured));
            brakeCmd=std::max(brakeCmd,carry::separation(stopCmd,out.goal));
            if(out.state==State::Paused||out.state==State::Quit||out.state==State::Done){
                brakeMs=std::max<Slot>(brakeMs,(stamp-braking+ms-1)/ms);
                braking=-1;
            }
        }
    }
    Coordinator(const tracking::Plan& p,int fd):plan(p),events(fd,p.zone,p.hand,p.mask,p.stationary_base){}
    // Snapshot transmission must never precede either arm's decision or ACK.
    void committed(const Metrics&){
        if(announced)events.show(displayed,state,feedback,goal,hand);
    }
    MotionFact candidate()const{
        MotionFact out;
        const auto reason=state.reason.empty()?state.pause_reason:state.reason;
        const string_view label=carry::name(state.state);
        label.copy(out.state,sizeof(out.state)-1);
        if(!reason.empty())reason.copy(out.reason,sizeof(out.reason)-1);
        out.pause=state.pause_id;out.segment=state.segment_id;
        out.restrictions=state.restrictions;
        out.can_resume=state.can_resume;out.human_required=state.human_required;
        out.scale=state.scale;out.requested=state.requested;out.progress=state.progress;
        const auto& in=events.in;
        out.zone_age_ms=in.monitor.age(in.now);
        out.target_age_ms=in.target.age(in.now);
        if(events.observed)out.supervisor_age_ms=events.started+in.now-events.observed;
        return out;
    }
    template<class Guard=NoBarrier>
    void lock(Arm& a,Exchange& exchange,Guard guard={}){
        const NS begin=mono(),end=begin+trackcfg::pair_lock_ms*ms;
        const int j=a.id;
        verify(exchange.mask==plan.mask&&plan.uses(j),"worker_selection");
        carry::JointPair q{};
        q[j]=a.ref.locked();
        if(plan.mask==3){
            exchange.origin[j].publish(0,q[j],end);
            q[1-j]=exchange.origin[1-j].take(0,end,guard);
        }
        // Already under the RT budget, before EDG starts. Check one arm per
        // worker and yield on a blocking wait throughout a long calculation.
        // Both must pass the subsequent -4 rendezvous before either may start.
        NS next=begin+period;
        guard();
        tracking::check_path(plan,q,1<<j,[&]{
            check();
            const NS now=mono();
            at_most(now-begin,end-begin,"locked_path_ns","locked_path_timeout");
            if(now>=next){
                sleepTo(now+ms);
                guard();
                next=mono()+period;
            }
        });
        if(plan.coordinator(j)){base=goal=tracking::origin(q,plan.mask);motion.emplace(plan.motion(q));}
        guard();
        at_most(mono()-begin,end-begin,"locked_path_ns","locked_path_timeout");
    }
    Decision next(Arm& a,Exchange& exchange,Sample& s,const Controller& c){
        verify(exchange.mask==plan.mask&&plan.uses(a.id),"worker_selection");
        const Slot i=c.issued();
        const NS limit=s.due+maxLate;
        tracking::Mark mark{s.due,s.frame,s.b};
        mark.firstSeen=s.firstSeen?s.firstSeen:s.frame;
        mark.check(s.due);
        auto bind=[&](const tracking::Mark& other){
            mark.pair(other);
            s.pairedFirstSeen=other.firstSeen;
            s.pairedHost=other.host;s.pairedCtrl=other.key;
        };
        const auto q=joints(s.st.jointVal.jVal);
        const Q wanted=mode==Mode::Shadow?a.ref.locked():c.last_target();
        // Reusing a bounded-age frame must not prove that an arm has settled.
        verify(s.b==c.last_key(),"incoherent_feedback");
        const auto xyz=c.measured_tcp();
        const auto dq=joints(s.st.jointVel.jVel);
        const bool still=steady.slot(wanted,c.last_yaw(),c.snapshot().settle_mask,s.reused);
        s.steady_count=steady.count;s.steady_mask=steady.mask;
        Position local{i,xyz,still,c.baseline_ready(),s.reused,mark};
        local.feedback={s.frame,s.b,q,dq,six(s.st.torqSensor),
                        local.xyz,local.steady?1:0,mark.firstSeen,c.speed_warnings().tcp,c.speed_warnings().joint};
        if(!plan.coordinator(a.id)){
            exchange.left.publish(i,local,limit);
            auto d=exchange.right.take(i,limit);
            verify(d.slot==i,"command_phase");
            bind(d.right);
            s.motion=d.motion;
            return d;
        }
        bool fresh=!local.reused,qualified=local.qualified;
        bool settled=local.steady&&stable>=trackcfg::settle_slots;
        feedback[a.id]=local.feedback;
        carry::TcpPair measured{};
        measured[a.id]=local.xyz;
        if(plan.mask==3){
            const auto left=exchange.left.take(i,limit);
            verify(left.slot==i,"feedback_phase");
            bind(left.mark);
            feedback[0]=left.feedback;
            measured[0]=left.xyz;
            fresh&=!left.reused;
            qualified&=left.qualified;
            settled&=left.steady;
        }else ClockCheck::check_age(mark.host-mark.firstSeen);
        if(mode==Mode::Shadow)measured=goal;
        Decision d{i,{},false,false,plan.mask==3?mark:tracking::Mark{}};
        const auto prev=goal;
        const double prev_yaw=state.yaw_rad;
        if(announced||(qualified&&fresh)){
            if(!announced){
                verify(settled,"handover_unsettled");
                events.started=mono()/ms;events.message("READY");announced=true;
            }
            auto& in=events.read();
            if(plan.hand)hand.filter(in);
            if(plan.hold()){
                state.state=carry::State::Idle;
                displayed=measured;
                d.quit=in.key=="Q";d.done=d.quit||(i+1>=trackcfg::hold_slots&&fresh);
                if(d.done)verify(settled,"hold_unsettled");
            }else{
                const auto& out=motion->step(in,measured,settled);
                if(plan.hand)hand.commit(out.state);
                const bool draining=plan.stream()&&out.state==carry::State::Running&&!in.target.active;
                monitor(s.frame,out,measured,fresh);
                settle_watch.check((draining||out.turn_waiting)?carry::State::Finishing:out.state,out.goal==prev&&out.yaw_rad==prev_yaw,out.pair.settled);
                goal=out.goal;
                d.quit=out.state==carry::State::Quit;
                d.done=d.quit||out.state==carry::State::Done;
                state=out;
                displayed=mode==Mode::Shadow?goal:measured;
            }
        }
        d.yaw_rad=state.yaw_rad;
        stable=prev==goal&&prev_yaw==d.yaw_rad?std::min(stable+1,trackcfg::settle_slots):0;
        for(int j=0;j<2;++j)if(plan.uses(j))d.offset[j]=sub(goal[j],base[j]);
        s.motion=d.motion=candidate();
        if(plan.mask==3)exchange.right.publish(i,d,limit);
        return d;
    }
};

// Before any SDK object exists, all selected workers must pass placement checks.
void prelogin(const Session& t,int j,Bridge& app,Peer& peer,EdgSchedule& rx){
    try{
        verify(t.args.uses(j)&&((peer.fd>=0)==(t.args.mask==3)),"worker_selection");
        rx.place_worker(j);
        auto guard=[&]{peer.startup(app);t.valid();};
        guard();
        if(t.args.mask==3)peer.sync(-5,mono(),mono()+trackcfg::pair_lock_ms*ms,false,guard);
        guard();
    }catch(const exception& e){
        peer.close_link();
        // Only this branch proves that this worker never reached Arm::connect.
        receipt(t,j,"prelogin");
        ofstream(t.dir/names[j]/"prelogin.txt")<<binaryName<<' '<<names[j]<<' '<<e.what()<<'\n';
        throw;
    }
}

// Reserve for the selected arms, including repeated 2 ms observations.
// Only the optional CSV files are charged here. Never reclaim field archives.
const char* capture_budget(const fs::path& dir,int mask){
    constexpr uintmax_t reserve=64ULL<<20, quota=2ULL<<30;
    const uintmax_t need=(mask==3?2:1)*(trackcfg::record_slots*8192ULL+trackcfg::history_frames*2048ULL);
    if(fs::space(dir).available<reserve+need)return "no_space";
    uintmax_t remaining=quota-need;
    const auto data=dir.parent_path().parent_path();
    for(const auto& session:fs::directory_iterator(data)){
        if(session.path()==dir.parent_path()||!fs::is_directory(session.symlink_status()))continue;
        for(auto side:names){
            const auto arm=session.path()/side;
            if(!fs::is_directory(fs::symlink_status(arm)))continue;
            for(auto file:{"feedback.csv","frames.csv"}){
                const auto path=arm/file;
                if(!fs::is_regular_file(fs::symlink_status(path)))continue;
                const auto bytes=fs::file_size(path);
                if(bytes>remaining)return "quota";
                remaining-=bytes;
            }
        }
    }
    return nullptr;
}

// Neither an incomplete trace nor a disabled recording changes motion results.
// Only a closed, published receipt can attest to complete output.
void save_diagnostics(const fs::path& dir,const EdgSchedule& rx,Recorder& log,
                      const tracking::FeedbackSampler& samples,bool success){
    const char* enabled=getenv("JAKA_RECORD");
    const char* skip=success&&!(enabled&&strcmp(enabled,"1")==0)?"off":nullptr;
    if(!skip){
        try{skip=capture_budget(dir,log.mask);}catch(const exception&){skip="failed";}
    }
    const bool capture=!skip;
    bool incomplete=false;
    auto save=[&](auto write){
        try{write();}catch(const exception&){incomplete=true;}
    };
    save([&]{rx.save(dir);});
    save([&]{samples.save(dir,capture);});
    if(capture)save([&]{log.save(dir);});
    const char* state=incomplete?"failed":skip?skip:!log.total()?"empty":
        (samples.dropped()||log.oldest())?"tail":"full";
    save([&]{
        ofstream out;out.exceptions(ios::badbit|ios::failbit);
        out.open(dir/"evidence.tmp");
        out<<"capture_state="<<state<<"\nfirst_saved_slot="<<log.oldest()
           <<"\nhistory_dropped="<<samples.dropped()<<"\n";
        out.close();
        fs::rename(dir/"evidence.tmp",dir/"evidence.txt");
    });
}

bool run(const Session& t,int j,Bridge& app,Peer& peer,Exchange& exchange,const tracking::Plan& p,int fd) {
    verify(t.args.mask==p.mask&&exchange.mask==p.mask&&p.uses(j),"worker_selection");
    const bool coordinator=p.coordinator(j);
    if(!coordinator)::close(fd);
    Coordinator pair(p,coordinator?fd:-1);
    Recorder log(p.limits,p.mask);
    std::optional<Controller> controller;
    tracking::FeedbackSampler samples;
    EdgSchedule rx;
    prelogin(t,j,app,peer,rx);
    Arm a(arm_side(j));
    Q last{},baseline{};
    bool stopped=false;
    string reason;reason.reserve(256);
    try {
        const NS first=enroll(a,peer,app,t,rx,[&]{
            pair.lock(a,exchange,[&]{peer.startup(app);t.valid();a.ref.fresh(mono());});
        },[]{},Probe{p.hold(),false,{}});
        auto& c=controller.emplace(a.ref,a.rpc,a.clock,t.args.axes,mode,a.side,p.limits,t.args.params[j]);
        samples.start(a.clock);
        last=c.last_target();
        for(;;) {
            const Slot i=c.issued();
            auto& row=log.next();auto& s=row.s;s.due=first+i*period;
            log.stage="read";
            samples.slot=i;
            receive(a,s,c,samples,row.m);
            verify(s.firstSeen>0,"feedback_first_seen");
            log.stage="coordination";
            s.genStart=mono();
            const auto d=pair.next(a,exchange,s,c);
            log.stage="before_send";
            c.track(d.offset[j],d.yaw_rad);
            const NS oldest=p.mask==3?std::min(s.firstSeen,s.pairedFirstSeen):s.firstSeen;
            const NS expires=oldest+ClockCheck::timeout;
            const NS earliest=c.earliest_send(s.due);
            NS limit=s.due+maxLate;
            if(i)limit=std::min<NS>(limit,c.last_sent()+trackcfg::max_cadence_us*1000LL);
            auto check_window=[&]{
                const NS now=mono();
                ClockCheck::check_age(now-oldest);
                at_most(now-s.due,limit-s.due,"slot_offset_ns","missed_slot");
            };
            auto send=[&](const JointValue& packet)->int {
#ifdef ENABLE_SERVO_OUTPUT
                log.stage="send";
                ++log.attempted;
                const int rc=a.r.edg_servo_j(&packet,MoveMode::ABS,1,0);
                if(!rc)++log.returned_ok;
                return rc;
#else
                (void)packet;throw runtime_error("observer_send");
#endif
            };
            c.cycle<JointValue>(s,row.m,[&]{
                // Before the call, both feedback clocks remain vetoes. After
                // it, retain the return stamp even when a signal just arrived.
                if(!s.send){
                    check();
                    if(stop_signal)throw Stopped{};
                    check_window();
                }
                return mono();
            },send,[&]{
                log.stage="synchronizing";
                s.genEnd=mono();
#ifdef ENABLE_SERVO_OUTPUT
                verify(a.servo&&a.edg,"no_servo");
#endif
                ClockCheck::check_age(earliest-oldest);
                check_window();
                exchange.release(j,i,peer,app,s,earliest,std::min(limit,expires-1));
                check_window();
                log.stage="before_send";
            });
            log.accept(row.m);last=c.last_target();baseline=c.baseline();
            log.stage="after_send";
            exchange.ack(j,i,c.last_sent(),s);
            ++log.active_committed;
            log.observe();
            log.stage="status";
            pair.committed(row.m);
            if(d.done){
                stopped=true;reason=d.quit?"operator_quit":"complete";break;
            }
        }
    }catch(const Stopped&){reason="interrupted_stop";}
    catch(const LimitError& e){reason=e.what();log.fault=e.value;log.guard_trip=true;}
    catch(const exception& e){reason=e.what();log.guard_trip=controller&&controller->faulted();}
    catch(...){reason="unknown_error";}
    if(!stopped){exchange.fail(j);peer.close_link();}
    log.first_failure_side=exchange.first_failure.load();
    if(coordinator&&stopped){try{pair.events.message("END");}catch(...){stopped=false;reason="event_link";}}
    a.stop();
    rx.end_control();
    // Tell the local supervisor the cycle has aborted before the 200 ms
    // readback wait. No diagnostic work precedes live servo release.
    if(coordinator&&!stopped)(void)::send(fd,"FAULT",5,MSG_DONTWAIT);
    const auto audit=inspect_after_release(a,log,last,stopped);
    a.logout();
    log.observe(); // includes rejected sample and a post-send skew violation
    if(controller)log.warnings=controller->speed_warnings();
    log.missingFrames=samples.lost;log.reusedSlots=samples.reused;log.combinedSlots=samples.combinedSlots;
    log.peak_speed=std::max(log.peak_speed,samples.peakSpeed);
    log.peak_force=std::max(log.peak_force,samples.peakForce);
    if(samples.peakFollowSlot>=0 && (log.peakFollowSlot<0 || samples.peakFollow>log.peakFollow)){log.peakFollow=samples.peakFollow;log.peakFollowSlot=samples.peakFollowSlot;}
    if(mode==Mode::Track){
        if(p.kind=="PAIR"&&samples.peakFollowSlot>=0)
            log.quality={"pair_path",samples.peakFollow,trackcfg::pair_path_mm};
        if(p.mask==3&&coordinator&&p.kind=="CARRY")log.quality={"carry_relative",pair.peakPair,trackcfg::carry_relative_mm};
        if(coordinator&&p.stream())log.quality={"stream_target",pair.peakStream,trackcfg::stream_target_mm};
    }
    log.firstLegMs=pair.firstLegMs;log.brakeMs=pair.brakeMs;
    log.peakPair=pair.peakPair;log.brakeMeasured=pair.brakeMeasured;log.brakeCmd=pair.brakeCmd;
    log.settleMask=pair.steady.mask;
    app.dropped=pair.events.dropped;
    const bool post=audit.passed;
    if(stopped&&!post)reason=audit.detail;
    if(stopped&&log.committed<=lead)reason="stopped_before_baseline_complete";
    if(stopped&&a.uncertain)reason="release_uncertain";
    if(stopped&&interrupted)reason="interrupted";
    bool success=stopped&&post&&!a.uncertain&&!interrupted&&log.committed>lead&&log.active_committed==log.committed;
    success=success&&a.off_edg==0&&a.out==0&&
        (mode==Mode::Track?(a.off_servo==0&&log.returned_ok==log.committed&&log.attempted==log.committed):
                           (a.off_servo==missing&&!log.attempted&&!log.returned_ok));
    if(success)log.stage="none";
    else if(stopped)log.stage="postcheck";
    return_status(t,j,a,log,audit,reason);
    if(!record(t,j,a,app,log,baseline,reason,audit,success))return false;
    save_diagnostics(t.dir/names[j],rx,log,samples,success);
    return success;
}
tracking::Plan review(Session& t,istream& in,const string& boot_id) {
    string format,boot,binary,id,selection,digest,answer;
    verify(bool(in>>format>>boot>>binary>>id>>t.valid_from>>t.real>>selection>>digest>>answer)&&
           format=="TRACK-4"&&boot==boot_id&&binary==binaryName&&id==t.args.id&&
           selection==t.args.selection&&digest==trackcfg::digest&&answer=="Y","review_invalid");
    t.valid();
    for(int j=0;j<2;++j)if(t.args.uses(j)){
        auto& load=t.zero[j];
        for(auto& x:load)verify(bool(in>>x)&&isfinite(x),"review_force");
        check_load(load,trackcfg::preload_n,trackcfg::preload_nm,"preload");
    }
    tracking::Plan p(in);
    verify(p.mask==t.args.mask,"plan_selection");
    (void)p.motion(p.q);
    for(int j=0;j<2;++j)if(p.uses(j)){
        t.reviewed[j]=p.q[j];check_start(t.reviewed[j],arm_side(j));
    }
    return p;
}
// Hash the exact bytes consumed by review(), once, before SDK creation or
// real-time scheduling. An unavailable system crypto library rejects startup.
string review_digest(const string& bytes){
    void* lib=dlopen("libcrypto.so.3",RTLD_NOW|RTLD_LOCAL);
    verify(lib,"station_sha256_unavailable");
    using Digest=unsigned char*(*)(const unsigned char*,size_t,unsigned char*);
    auto sha256=reinterpret_cast<Digest>(dlsym(lib,"SHA256"));
    unsigned char hash[32]{};
    const bool ok=sha256&&sha256(reinterpret_cast<const unsigned char*>(bytes.data()),bytes.size(),hash);
    dlclose(lib);
    verify(ok,"station_sha256_failed");
    ostringstream out;
    out<<hex<<setfill('0');
    for(unsigned char byte:hash)out<<setw(2)<<unsigned(byte);
    return out.str();
}
tracking::Plan authorize(Session& t,int fd){
    struct stat st{};
    verify(fd>=3&&!fstat(fd,&st)&&S_ISREG(st.st_mode)&&st.st_uid==geteuid()&&st.st_nlink==0&&
           st.st_size>0&&st.st_size<3000000,"review_fd");
    string bytes(size_t(st.st_size),'\0');
    verify(::pread(fd,bytes.data(),bytes.size(),0)==st.st_size,"short_review");
    ::close(fd);
    verify_station_lease(t.args.id,review_digest(bytes));
    istringstream in(bytes);
    auto p=review(t,in,t.boot());
    // Mandatory session evidence only. Optional capture is budgeted after release.
    verify(fs::space("data").available>64ULL*1024*1024,"disk_space");
    // Operator approval took place at the owning foreground client. Reject
    // stale leases and a disconnected or substituted parent before fork.
    for(int j=0;j<2;++j)if(p.uses(j)){
#ifdef __linux__
        ucred peer{};
        socklen_t n=sizeof peer;
        verify(!getsockopt(t.supervisor[j].fd,SOL_SOCKET,SO_PEERCRED,&peer,&n)&&n==sizeof peer&&
               peer.pid==getppid()&&peer.uid==geteuid(),"wrong_supervisor");
#endif
        t.supervisor[j].startup();
    }
    t.valid();check();
    t.dir=t.base;
    verify(!stop_signal&&fs::create_directory(t.dir),"used_session");
    for(int j=0;j<2;++j)if(p.uses(j))verify(fs::create_directory(t.dir/names[j]),"arm_directory");
    ofstream copy;
    copy.exceptions(ios::badbit|ios::failbit);
    copy.open(t.dir/"track.txt");copy<<bytes;copy.close();
    copy.open(t.dir/"tracking.ini");copy<<trackcfg::snapshot;copy.close();
    return p;
}
} // namespace site

int main(int argc,char** argv) {
    using namespace site;
    umask(0077);signals();
    for(int sig:{SIGTSTP,SIGQUIT,SIGTTIN,SIGTTOU})::signal(sig,handler);
    try {
        verify(argc==10,"launch_from_track");
        Args args(8,argv);
#ifndef CONTRACT_TEST
        // No verified station isolation evidence exists for an unselected arm.
        // Refuse before host probing, owner creation or any SDK access.
        verify(args.mask==3,"single_arm_isolation_unverified");
#endif
        const int events=stoi(argv[8]),review=stoi(argv[9]);
        verify(to_string(events)==argv[8]&&to_string(review)==argv[9],"bad_fd");
        local_fd(events);
        verify(events!=args.fd[0]&&events!=args.fd[1],"duplicate_event_link");
        host(args.mask);
        Session t(args);
        const auto p=authorize(t,review);
        Shared<Exchange> shared(args.mask);
        claim_tracking(t);
        const bool ok=launch(args.mask,t.supervisor,[&](int j,Bridge& app,Peer& peer){return run(t,j,app,peer,*shared,p,events);});
        return ok&&!interrupted?0:2;
    }catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
}
