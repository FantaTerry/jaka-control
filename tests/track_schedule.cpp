// Linux, no SDK. Test only this process and local mock threads.
#if !defined(CONTRACT_TEST) || !defined(PLACEMENT_TEST) || !defined(TRACKING) || !defined(__linux__)
#error "requires offline Linux scheduling test"
#endif
#include "stub/JAKAZuRobot.h"
#include "edg_schedule.hpp"
#include <future>
#include <pthread.h>
using namespace site;
int main(int argc,char** argv){
    try{
        verify(argc==2&&(string(argv[1])=="0"||string(argv[1])=="1"),"side");
        EdgSchedule rx;
        const int j=atoi(argv[1]);
        // A single scheduled worker need not own the unused arm's CPUs.
        cpu_set_t selected;
        CPU_ZERO(&selected);
        for(int k=0;k<rx.width;++k)CPU_SET(rx.first[j]+k,&selected);
        verify(!sched_setaffinity(0,sizeof selected,&selected),"test_side_mask");
        rx.place_worker(j);
        verify(rx.first_cpu>=0,"test_affinity");
        cpu_set_t sdk,mainMask;
        CPU_ZERO(&sdk);CPU_ZERO(&mainMask);
        for(int i=0;i<rx.width;++i){
            if(i<rx.split)CPU_SET(rx.first_cpu+i,&mainMask);
            else CPU_SET(rx.first_cpu+i,&sdk);
        }
        promise<void> done;
        const auto go=done.get_future().share();
        promise<bool> a,b;
        auto mock=[&](const char* name,promise<bool>& started,bool move){
            cpu_set_t was;
            bool ok=!pthread_setname_np(pthread_self(),name)&&
                    !sched_getaffinity(0,sizeof was,&was)&&CPU_EQUAL(&sdk,&was)&&
                    sched_getscheduler(0)==SCHED_OTHER;
            if(move) {
                CPU_ZERO(&was);CPU_SET(3,&was);
                ok=ok&&!sched_setaffinity(0,sizeof was,&was);
            }
            started.set_value(ok);
            go.wait();
        };
        thread receiver(mock,"edgcli",ref(a),true);
        thread logger(mock,"jakarobot_log",ref(b),false);
        const bool r=a.get_future().get(),l=b.get_future().get();
        rx.prepare();
        cpu_set_t worker,rxMask,logMask;
        const bool isolated=!sched_getaffinity(0,sizeof worker,&worker)&&CPU_EQUAL(&mainMask,&worker)&&
            !pthread_getaffinity_np(receiver.native_handle(),sizeof rxMask,&rxMask)&&CPU_EQUAL(&sdk,&rxMask)&&
            !pthread_getaffinity_np(logger.native_handle(),sizeof logMask,&logMask)&&CPU_EQUAL(&sdk,&logMask);
        done.set_value();receiver.join();logger.join();
        rx.require_group();
        rx.end_control();
        rx.describe(cout);
        verify(r&&l&&isolated&&rx.receivers==1,"test_group");
        verify((sched_getscheduler(0)&~SCHED_RESET_ON_FORK)==SCHED_OTHER,"test_reset");
        cout<<"PASS CPU groups, scheduler readback and release, no SDK\n";
    }catch(const exception& e){cerr<<"FAIL "<<e.what()<<'\n';return 1;}
}
