// Exercise the real receive loop with deterministic monotonic timestamps.
// Build twice with the contract stub: polling (-DFEEDBACK_ONLY) and -DTRACKING (shadow).
#ifndef CONTRACT_TEST
#error "read_timing requires the offline SDK stub"
#endif
#include "stub/JAKAZuRobot.h"
#include "timing.hpp"
#include "fixture.hpp"
#include <map>
namespace site {
vector<NS> times_ns;
size_t cursor=0,change_at=0;
JAKAZuRobot* mock=nullptr;
Tick update{};
NS scripted_mono(){
    verify(cursor<times_ns.size(),"unexpected_clock_read");
    if(cursor==change_at)mock->stamp=update;
    return times_ns[cursor++];
}
void scripted_sleep(NS deadline){
    verify(cursor<times_ns.size() && times_ns[cursor]>=deadline,"early_wakeup");
}
}
#define mono scripted_mono
#define sleepTo scripted_sleep
#include "site.hpp"
#undef sleepTo
#undef mono
#include "log.hpp"

namespace {
using namespace site;
struct Record { Sample s{};Metrics m{}; };
vector<string> split(const string& line){
    istringstream input(line);
    vector<string> fields;string field;
    while(getline(input,field,','))fields.push_back(field);
    if(!line.empty() && line.back()==',')fields.emplace_back();
    return fields;
}

void exercise(const fs::path& directory){
    Arm arm(Side::Left);
    sim::Rig rig(Axes::Hold,mode);
    arm.clock={rig.control.last_key(),sim::origin_ns,3};
    mock=&arm.r;
    mock->feedback.jointVal=joint(sim::contact);
    vector<Record> rows;
#ifndef TRACKING
    auto sample=[&](initializer_list<NS> offsets_us,const string& expected,
                    bool old=false,size_t refresh=100,int rc=0) {
        const auto i=rig.control.issued();
        auto& row=rows.emplace_back();
        auto& s=row.s;
        s.due=sim::origin_ns+(i+1)*period;
        times_ns.clear();cursor=0;change_at=refresh;
        for(auto us:offsets_us)times_ns.push_back(s.due+us*1000);
        update=sim::stamp(i);
        mock->stamp=old?rig.control.last_key():update;
        mock->read_rc=rc;
        string result;
        try { receive(arm,s,rig.control); }
        catch(const runtime_error& e){result=e.what();}
        verify(result==expected && cursor==times_ns.size(),"read_decision");
        if(expected.empty()) {
            rig.control.cycle<JointValue>(s,row.m,[&]{return s.frame+1000;},
                                          [](const JointValue&){return -1;});
        } else verify(!s.frame && !row.m.committed,"rejected_frame");
    };
    sample({-50,0,10,20,30,40},"");
    sample({0,1,10,20,30,40,50,60,140,150,160,170,180},"",true,9);
    // Independent failure cases all use the last accepted clock anchor.
    sample({2001,2002,2003},"late_read");
    sample({0,10,20,2001,2010,2040},"late_read");
    sample({0,10,20,50,2010,2040},"late_read",true);
    sample({0,10,20,30,40,2001},"late_read");
    sample({0,10,20,30,40,1800,1850,1900,2032},"no_fresh_feedback",true);
    sample({0,10,20,30,40,1910,1950,1990,2015},"late_read",true);
    sample({0,10,20,30,40,1910,1950,2010},"no_fresh_feedback",true,3);
    sample({0,10,20,30,40,2010},"read_rc",false,100,-64);
#else
    tracking::FeedbackSampler sampler(16);
    sampler.start(arm.clock);
    // One fresh frame, then two distinct frames within a slot, then a read error.
    for(Slot i=0;i<3;++i){
        auto& row=rows.emplace_back();
        auto& s=row.s;
        s.due=sim::origin_ns+(i+1)*period;
        sampler.slot=i;
        mock->stamp=sim::stamp(i==2?3:i);
        mock->read_rc=i==2?-64:0;
        cursor=0;
        times_ns={s.due-period+1};
        const NS ready=s.due-sampler.leadTime;
        for(NS t=ready-period+sampler.step;t<=ready;t+=sampler.step){
            if(i==1 && t==ready){change_at=times_ns.size();update=sim::stamp(2);}
            times_ns.insert(times_ns.end(),{t,t,t+100});
            if(mock->read_rc)break;
        }
        if(!mock->read_rc)times_ns.push_back(ready+200);
        if(i!=1)change_at=times_ns.size();
        string result;
        try { receive(arm,s,rig.control,sampler,row.m); }
        catch(const runtime_error& e){result=e.what();}
        verify(result==(i==2?"feedback_pre_rc":"") && cursor==times_ns.size(),"snapshot_decision");
        if(i==2){verify(!s.frame && !row.m.committed,"rejected_snapshot");break;}
        rig.control.track({});
        rig.control.cycle<JointValue>(s,row.m,[&]{return s.due;},
                                      [](const JointValue&){return -1;});
    }
    // Supply the peer and following metrics absent from a single shadow arm.
    rows[1].s.pairedHost=rows[1].s.frame-123;
    rows[1].s.pairedCtrl={9,88,77};
    auto& d=rows[1].s.motion;
    std::strcpy(d.state,"PAUSED");std::strcpy(d.reason,"zone_intrusion");
    d.pause=2;d.segment=3;d.restrictions=5;d.human_required=true;
    d.zone_age_ms=80;d.progress=.25;
    rows[1].s.steady_count=25;rows[1].s.paired_commit=true;
    auto& m=rows[1].m;
    m.follow_valid=true;m.follow_age_ms=48;
#endif
    write_rows(directory,rows);

    ifstream csv(directory/"frames.csv");
    string line;getline(csv,line);
    const auto keys=split(line);
    vector<map<string,string>> data;
    while(getline(csv,line)){
        const auto values=split(line);
        verify(keys.size()==values.size(),"csv_width");
        auto& r=data.emplace_back();
        for(size_t i=0;i<keys.size();++i)r.emplace(keys[i],values[i]);
        verify(r.size()==keys.size(),"duplicate_header");
        verify(stoll(r.at("read_deadline_ns"))==stoll(r.at("due_ns"))+2000000,"deadline");
    }
    verify(data.size()==rows.size(),"missing_row");
    auto expect=[&](size_t i,const string& key,const string& expected){
        const auto& actual=data.at(i).at(key);
        if(actual!=expected)throw runtime_error(to_string(i)+" "+key+" got "+actual+" expected "+expected);
    };
    expect(0,"prev_frame_ns",to_string(sim::origin_ns));expect(0,"prev_ctrl_c","253");
    expect(0,"read_stage","fresh");expect(0,"read_overrun_ns","0");
    expect(1,"prev_frame_ns",data[0].at("frame_ns"));expect(1,"prev_ctrl_c","254");
    expect(0,"actual_speed_mm_s","0");
#ifdef TRACKING
    expect(1,"read_last_result","snapshot");expect(1,"feedback_gap_kind","observed_between_slots");
    expect(0,"checked_frames","1");expect(2,"checked_frames","0");
    expect(1,"peer_ctrl_c","77");expect(1,"self_minus_peer_read_ns","123");
    expect(1,"checked_frames","2");expect(1,"feedback_reused","0");
    expect(1,"pause_id","2");expect(1,"segment_id","3");expect(1,"restrictions","5");
    expect(1,"candidate_state","PAUSED");expect(1,"candidate_reason","zone_intrusion");
    expect(1,"can_resume","0");expect(1,"human_required","1");expect(1,"steady_count","25");
    expect(1,"candidate_progress","0.25");expect(1,"zone_age_ms","80");expect(1,"target_age_ms","");
    expect(1,"paired_committed","1");expect(1,"send_attempted","0");expect(1,"send_ok","");
    expect(2,"candidate_scale","");expect(2,"settle_mask","");expect(2,"paired_committed","0");
    expect(1,"follow_age_ms","48");
    expect(2,"peer_frame_ns","");expect(2,"follow_age_ms","");
    expect(0,"feedback_valid","1");expect(0,"candidate_valid","1");
    expect(2,"feedback_valid","0");expect(2,"candidate_valid","0");
    expect(2,"actual_speed_mm_s","");expect(2,"measured_mm_z","");expect(2,"offset_mm_z","");
#else
    expect(0,"read_enter_delay_ns","-50000");expect(0,"read_start_delay_ns","0");
    expect(1,"frame_delta_ns","8140000");expect(1,"read_last_result","new");
    expect(1,"polls","2");expect(1,"repeats","1");
    expect(1,"read_elapsed_ns","179000");expect(1,"read_last_duration_ns","30000");
    expect(1,"read_stat_duration_ns","10000");
    expect(2,"read_stage","late_before_read");expect(2,"read_last_result","none");
    expect(2,"read_overrun_ns","3000");expect(2,"polls","0");
    expect(2,"read_end_ns","");expect(2,"read_stat_duration_ns","");expect(2,"frame_delta_ns","");
    expect(3,"read_stage","late_pre");
    expect(4,"read_stage","late_stat");expect(4,"read_overrun_ns","40000");
    expect(4,"read_last_result","repeat");expect(4,"repeats","0");
    expect(5,"read_stage","late_post");
    expect(6,"read_stage","retry_expired");expect(6,"read_overrun_ns","32000");
    expect(7,"read_stage","late_before_retry");expect(7,"read_last_result","repeat");
    expect(8,"read_last_result","crossed");expect(8,"crossed","1");
    expect(9,"read_last_result","error");expect(9,"read_stage","rc_stat");
#endif
}
}

int main(int argc,char** argv){
    try {
        site::verify(argc==2&&!site::fs::exists(site::fs::path(argv[1])/"frames.csv"),"scratch_directory");
        exercise(argv[1]);
#ifdef TRACKING
        std::cout<<"PASS offline tracking snapshots, paired and missing feedback diagnostics\n";
#else
        std::cout<<"PASS offline read timing, delays, retry and timeout diagnostics\n";
#endif
    } catch(const std::exception& e){std::cerr<<"FAIL "<<e.what()<<'\n';return 1;}
}
