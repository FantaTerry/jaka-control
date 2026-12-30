// Offline contract with the in-tree SDK double. Pass an empty scratch directory.
#if !defined(CONTRACT_TEST) || !defined(TRACKING)
#error "offline tracking contract only"
#endif
#include "stub/JAKAZuRobot.h"
#define main unused_track_driver_main
#include "track_driver.cpp"
#undef main
#include "fixture.hpp"

using namespace site;

#ifdef ENABLE_SERVO_OUTPUT
// Real planner and controller math, two delayed virtual plants. The I/O failure
// is present throughout the replay. There must be no writer on the tick path.
using DecisionTrace=vector<tuple<carry::State,int,int,double,double,double,Q,Q>>;
DecisionTrace replay_logging(const tracking::Plan& plan,Session& session,const fs::path& dir,bool broken){
    if(!broken)verify(fs::create_directory(dir),"scratch_trace");
    session.dir=dir.parent_path();
    sim::Rig left(Axes::XYZ,mode,plan.q[0],{},Side::Left,{},plan.limits);
    sim::Rig right(Axes::XYZ,mode,plan.q[1],{},Side::Right,{},plan.limits);
    for(int i=0;i<lead;++i)for(auto* arm:{&left,&right}){
        arm->control.track({});arm->tick();
    }
    auto motion=plan.motion(plan.q);
    const auto origin=tracking::origin(plan.q);
    carry::Inputs in{};
    in.zone_clear_ms=160; // Test-only clearance window.
    carry::Sample last{};
    tracking::Steady stable[2];
    DecisionTrace trace;
    Recorder log(plan.limits);
    auto step=[&](const char* action="ALLOW",const char* key="."){
        if(action){
            ++in.monitor.seq;in.monitor.ms=in.now;in.monitor.action=action;
            in.monitor.reason=in.monitor.action=="PAUSE"?"zone_intrusion":"monitor";
            in.monitor.scale=in.monitor.action=="ALLOW"?1:in.monitor.action=="SLOW"?.30:0;
        }
        in.key=key;
        sim::Frame sample[]={left.sample(),right.sample()};
        sim::Rig* arms[]={&left,&right};
        bool settled=true;
        carry::TcpPair measured;
        for(int j=0;j<2;++j){
            auto& f=sample[j];auto& c=arms[j]->control;
            const auto q=joints(f.st.jointVal.jVal),dq=joints(f.st.jointVel.jVel);
            c.observe(f.b,f.frame,q,dq,six(f.st.torqSensor),arms[j]->metrics);
            measured[j]=c.measured_tcp();
            settled=stable[j].slot(c.last_target(),c.last_yaw(),c.snapshot().settle_mask,false)&&settled;
        }
        last=motion.step(in,measured,settled);
        for(int j=0;j<2;++j){
            arms[j]->control.track(sub(last.goal[j],origin[j]),last.yaw_rad);
            arms[j]->run(sample[j]);
            verify(arms[j]->metrics.committed&&sample[j].send,"unsent");
        }
        log.next().m=left.metrics;log.accept(left.metrics);
        trace.emplace_back(last.state,last.segment_id,last.pause_id,last.progress,last.requested,last.scale,
                           left.sent.back(),right.sent.back());
        in.now+=carry::dt_ms;
    };
    for(int i=0;i<30;++i)step();
    step("ALLOW","S");
    verify(last.state==carry::State::Running,"not_started");
    const int duration=int(motion.travel_slots()*carry::dt_ms);
    verify(duration==73232,"wrong_plan");
    while(last.progress*duration<23456-.001&&in.now<30000)step();
    for(int i=0;i<505;++i)step("SLOW");
    verify(abs(last.progress*duration-24808)<1e-6&&last.segment_id==3,"approach");
    for(int i=0;i<100;++i)step("PAUSE");
    verify(last.state==carry::State::Paused&&last.segment_id==3,"intrusion");
    for(int i=0;i<=20;++i)step("ALLOW");
    verify(last.can_resume,"not_ready");
    step("ALLOW","R");
    for(int i=0;i<9;++i)step();
    verify(last.state==carry::State::Resuming,"not_resuming");
    for(int i=0;i<100;++i)step(nullptr);
    verify(last.state==carry::State::Paused&&last.pause_id==2&&last.pause_reason=="monitor_loss","zone_lost");
    const auto count=left.control.issued();
    auto f=left.sample();
    log.stage="read";
    try{
        left.control.observe(f.b,f.frame,joints(f.st.jointVal.jVal),{},Q{cut_N+1},log.next().m);
    }catch(const LimitError& e){
        verify(string(e.what())=="raw_wrench_limit","unexpected_stop");log.fault=e.value;
    }
    verify(log.fault.metric&&left.control.faulted()&&left.control.issued()==count&&
           right.control.issued()==count,"missing_rejection");
    Arm a(Side::Left);
    verify(record(session,0,a,session.supervisor[0],log,{},"raw_wrench_limit",{},false)!=broken,"summary_policy");
    return trace;
}
#endif

int main(int argc,char** argv){
    verify(argc==2,"scratch_directory");
    const fs::path root=argv[1];
    verify(fs::is_directory(root)&&fs::is_empty(root),"empty_scratch_required");
    int fd[2];
    verify(!socketpair(AF_UNIX,channel_type,0,fd),"local_pair");
    string values[]{"mock","both","xyz","123456",to_string(fd[0]),to_string(fd[1]),"track4",trackcfg::digest};
    char* params[8];
    for(int i=0;i<8;++i)params[i]=values[i].data();
    Args args(8,params);
    Session session(args);
    session.dir=root;
    session.base=root/"123456";
    claim_tracking(session);
    try{claim_tracking(session);throw runtime_error("owner_reused");}
    catch(const runtime_error& e){verify(string(e.what())=="owner_unconfirmed","claim_replaced");}
    const auto dir=root/"left";
    Arm arm(Side::Left);
    arm.login=arm.edg=true;
    arm.servo=mode==Mode::Track;
    arm.r.status.protective_stop=1;
    try{arm.inspect();throw runtime_error("not_blocked");}
    catch(const LimitError& e){
        verify(string(e.what())=="power_state_or_frame"&&string(e.value.metric)=="protective_stop"&&
               e.value.actual==1&&e.value.limit==0,"lost_cabinet_flag");
    }
    arm.r.status.protective_stop=0;
    try{check_load({0,0,0,-cut_Nm-1,0,0},cut_N,cut_Nm,"raw_wrench_limit");throw runtime_error("missed_torque");}
    catch(const LimitError& e){
        verify(string(e.value.metric)=="torque_Nm"&&e.value.actual==cut_Nm+1&&e.value.limit==cut_Nm,"wrong_torque");
    }
    Recorder log{trackcfg::Limits(trackcfg::plan_speed_mm_s)};
    sim::Rig r(Axes::XYZ,mode);
    tracking::FeedbackSampler samples(8);
    EdgSchedule rx;
    string reason;
    // The force spike occurs between sends. No newer snapshot may overwrite it.
    auto& row=log.next();
    log.stage="read";
    try{
        r.control.observe(sim::stamp(0),sim::origin_ns+period,sim::contact,{},Q{cut_N+1},row.m);
    }catch(const LimitError& e){reason=e.what();log.fault=e.value;}
    verify(reason=="raw_wrench_limit"&&r.control.faulted()&&r.sent.empty(),"missed_stop");
    arm.stop();arm.logout();
    verify(arm.r.order==(mode==Mode::Track?vector<int>{1,2,3}:vector<int>{2,3}),"release_order");
    auto report=[&]{return record(session,0,arm,session.supervisor[0],log,{},reason,{},false);};
    // The missing arm directory causes a real open failure after release.
    return_status(session,0,arm,log,{},reason);
    const bool saved=report();
    char packet[2048]{};
    const auto bytes=recv(fd[1],packet,sizeof packet,MSG_DONTWAIT);
    verify(bytes>0&&bytes<ssize_t(sizeof packet),"release_missing");
    const string fallback(packet,bytes);
    verify(!saved&&fallback.find("RELEASE-2 "+owner_id(session)+" left ")==0&&
           fallback.find("skipped\nreason=raw_wrench_limit")!=string::npos&&
           fallback.find("fault_metric=force_N")!=string::npos&&r.control.faulted(),"missing_fallback");
    verify(fs::create_directory(dir)&&report(),"missing_summary");
    ifstream input(dir/"summary.txt");
    string text((istreambuf_iterator<char>(input)),{});
    auto value=[&](const string& key){
        const auto pos=text.find(key);
        verify(pos!=string::npos,"missing_fault_field");
        return stod(text.substr(pos+key.size()));
    };
    verify(value("schema_version=")==2 && value("\nspeed_mm_s=")==trackcfg::plan_speed_mm_s &&
           value("command_limit_mm_s=")==trackcfg::tcp_limit_mm_s &&
           value("feedback_warn_mm_s=")==trackcfg::feedback_warn_mm_s &&
           text.find("\nlevel=")==string::npos,"speed_summary");
    verify(text.find("fault_metric=force_N\n")!=string::npos&&text.find("fault_op=gt\n")!=string::npos&&
           value("fault_actual=")==cut_N+1&&value("fault_limit=")==cut_N,"wrong_trigger");
    verify(value("record_capacity=")==trackcfg::record_slots&&value("record_retained=")==1&&
           value("record_total=")==1&&value("paired_committed=")==0&&
           value("first_failure_side=")==-1&&value("last_control_slot=")==0,"missing_count");
    auto state=[](const fs::path& folder){
        ifstream f(folder/"evidence.txt");
        string line;getline(f,line);return line;
    };
    unsetenv("JAKA_RECORD");
    save_diagnostics(dir,rx,log,samples,false);
    verify(state(dir)=="capture_state=full","capture_state");
    verify(fs::is_regular_file(dir/"frames.csv")&&fs::is_regular_file(dir/"feedback.csv"),"lost_rejection");
    for(bool capture:{false,true}){
        const auto folder=root/(capture?"requested":"quiet");
        verify(fs::create_directory(folder),"scratch_subdir");
        if(capture)setenv("JAKA_RECORD","1",1);
        Recorder normal{trackcfg::Limits(trackcfg::plan_speed_mm_s)};
        normal.next();
        save_diagnostics(folder,rx,normal,samples,true);
        verify(state(folder)==(capture?"capture_state=full":"capture_state=off"),"capture_request");
        verify(fs::exists(folder/"frames.csv")==capture&&fs::exists(folder/"feedback.csv")==capture&&
               fs::exists(folder/"feedback.txt")&&fs::exists(folder/"rx.txt"),"record_policy");
    }
    for(int j:{0,1}){
        Recorder one{trackcfg::Limits(trackcfg::plan_speed_mm_s),1<<j};
        one.next().m.committed=true;
        one.committed=one.active_committed=1;
        ostringstream report_one;
        one.diagnostics(report_one);
        const auto summary=report_one.str();
        verify(summary.find("active_committed=1\n")!=string::npos&&
               summary.find("paired_committed")==string::npos&&summary.find("skew")==string::npos&&
               summary.find("peak_pair_error")==string::npos,"invented_peer_summary");
        const auto folder=root/("single_"+string(names[j]));
        verify(fs::create_directory(folder),"single_evidence_folder");
        one.save(folder);
        ifstream trace(folder/"frames.csv");
        string header,row_text,key,val;
        getline(trace,header);getline(trace,row_text);
        istringstream keys(header),fields(row_text);
        int checked=0;
        while(getline(keys,key,',')){
            if(!getline(fields,val,','))break;
            if(key.find("peer")!=string::npos||key=="paired_committed"||key=="send_skew_ns"){
                verify(val.empty(),"invented_peer_trace");
                ++checked;
            }
        }
        verify(checked==9,"missing_peer_columns");
    }
    // One failed optional stream cannot prevent storing an independent trace.
    const auto broken=root/"broken";
    verify(fs::create_directories(broken/"feedback.csv"),"scratch_subdir");
    Recorder normal{trackcfg::Limits(trackcfg::plan_speed_mm_s)};
    save_diagnostics(broken,rx,normal,samples,true);
    verify(state(broken)=="capture_state=failed"&&fs::exists(broken/"frames.csv")&&
           r.control.faulted(),"optional_failure");
    // Dual-arm grasp demo at 4 mm/s, one minute of operator hold, baseline and settling.
    const auto long_run=9154+60000/trackcfg::period_ms+lead+trackcfg::settle_timeout_slots;
    constexpr auto reads=period/tracking::FeedbackSampler::step;
    tracking::FeedbackSampler raw;
    Recorder history{trackcfg::Limits(trackcfg::plan_speed_mm_s)};
    for(int i=0;i<long_run;++i){
        history.next().m.committed=true;
        raw.total+=reads;
    }
    verify(history.oldest()==0&&raw.dropped()==0,"short_capture");
    for(int i=long_run;i<trackcfg::record_slots+1;++i)history.next().m.committed=true;
    raw.total=NS(raw.history.size())+1;
    verify(history.oldest()==1&&raw.dropped()==1,"missing_overwrite");
    const auto overflow=root/"overflow";
    verify(fs::create_directory(overflow),"scratch_overflow");
    // Serialize just the shorter feedback ring to check truncation metadata.
    samples.total=9;
    save_diagnostics(overflow,rx,history,samples,true);
    verify(state(overflow)=="capture_state=tail","partial_not_marked");
    ifstream rows(overflow/"frames.csv");
    string line;getline(rows,line);getline(rows,line);
    verify(line.find("1,")==0,"incorrect_first_saved");
    cout<<"PASS recording long_run="<<long_run<<" slots="<<trackcfg::record_slots
        <<" samples="<<raw.history.size()<<" row_bytes="<<sizeof(Row)
        <<" sample_bytes="<<sizeof(tracking::Reading)<<" pair_bytes="
        <<2*(sizeof(Row)*trackcfg::record_slots+sizeof(tracking::Reading)*raw.history.size())<<'\n';
#ifdef ENABLE_SERVO_OUTPUT
    const tracking::Plan plan(cin);
    verify(fs::create_directory(root/"writable"),"scratch_trace_root");
    const auto control=replay_logging(plan,session,root/"writable"/"left",false);
    const auto degraded=replay_logging(plan,session,root/"unavailable"/"left",true);
    verify(control==degraded,"logger_changed_output");
    cout<<"PASS A25 A07/A11/A15 paired ticks="<<control.size()
        <<" identical decisions and 12 joint commands, force rejection before next send\n";
#endif
    ::close(fd[0]);::close(fd[1]);
    cout<<"PASS "<<binaryName<<" latched stop, release, failed logger, summary and optional traces\n";
}
