#if !defined(CONTRACT_TEST) || !defined(FEEDBACK_ONLY)
#error "site_test requires feedback only and the offline SDK stub"
#endif
#include "session.hpp"
#include "survey.hpp"
int main(int argc,char** argv){
    using namespace site;
    verify(argc==2,"scratch_directory");
    const fs::path dir=argv[1];
    static_assert(mode==Mode::Preview && edg_mode==1);
#ifdef EDG_PROBE
    constexpr auto phase=",feedback,";
    static_assert(feedback_slots==4000);
#else
    constexpr auto phase=",admit,";
    static_assert(feedback_slots==375);
#endif
    Recorder history;
    constexpr Slot count=limits::record_slots+17;
    for(Slot i=0;i<count;++i) {
        auto& row=history.next();
        row.s.due=100+i*period;row.m.committed=true;
        history.accept(row.m);
    }
    verify(history.oldest()==17&&history.committed==count,"log_window");
    history.save(dir);
    ifstream file(dir/"frames.csv");
    string line;getline(file,line);
    for(Slot i=17;i<count;++i){
        verify(bool(getline(file,line))&&line.find(to_string(i)+(i<lead?",baseline,":phase)+
               to_string(100+i*period)+",")==0,"log_order");
    }
    verify(!getline(file,line),"log_growth");
    Arm a(Side::Right);
    verify(a.id==1&&ports[a.id]==10010&&std::string(ips[a.id])=="192.168.71.36","right_binding");
    a.r.status.current_tool_id=1;
    a.inspect();
    Q right=rightDegrees.front();
    for(auto& v:right)v*=rad;
    check_start(right,Side::Right);
    a.login=true;a.edg=true;
    a.stop();a.logout();a.stop();a.logout();
    verify(a.r.order==vector<int>{2,3}&&a.off_servo==missing&&!a.uncertain,"edg_release");
    verify(a.r.mode==edg_mode&&a.off_edg==0&&a.out==0,"release");
    Arm b(Side::Left);b.r.status.protective_stop=1;
    bool rejected=false;
    try{b.inspect();}catch(const runtime_error& e){rejected=string(e.what())=="power_state_or_frame";}
    verify(rejected,"protective_stop_not_rejected");
    cout<<"PASS "<<binaryName<<" mode, state rejection and teardown order\n";
}
