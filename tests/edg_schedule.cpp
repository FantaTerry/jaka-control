// Linux host scheduling only. A local dummy thread emulates the SDK's CPU 3
// placement. No SDK, robot connection, UDP socket, or servo commands.
#if !defined(CONTRACT_TEST) || !defined(PLACEMENT_TEST) || !defined(__linux__)
#error "build only with offline doubles on the target Linux host"
#endif
#include "stub/JAKAZuRobot.h"
#include "edg_schedule.hpp"
#include <future>
#include <pthread.h>
using namespace site;
int main(int argc,char** argv){
    try{
        verify(argc==2 && (string(argv[1])=="0"||string(argv[1])=="1"),"side");
        int j=atoi(argv[1]);
        cpu_set_t allowed;
        verify(!sched_getaffinity(0,sizeof allowed,&allowed)&&CPU_ISSET(3,&allowed),"test_cpu3_unavailable");
        EdgSchedule rx;
        rx.place_worker(j);
        bool rejected=false;
        try{rx.require_group();}catch(const runtime_error& e){
            rejected=string(e.what())=="edg_receiver_not_found";
        }
        verify(rejected,"unverified_receiver_not_rejected");
        promise<bool> started;
        promise<void> done;
        auto go=done.get_future();
        thread receiver([&]{
            cpu_set_t only;
            CPU_ZERO(&only);CPU_SET(3,&only);
            started.set_value(!pthread_setname_np(pthread_self(),"edgcli")&&
                              !sched_setaffinity(0,sizeof only,&only));
            go.wait();
        });
        const bool prepared=started.get_future().get();
        rx.prepare();
        cpu_set_t actual,worker,expected;
        CPU_ZERO(&expected);
        for(int k=0;k<4;k++)CPU_SET((j?8:4)+k,&expected);
        const bool moved=!pthread_getaffinity_np(receiver.native_handle(),sizeof actual,&actual)&&
                         !sched_getaffinity(0,sizeof worker,&worker)&&
                         CPU_EQUAL(&expected,&actual)&&CPU_EQUAL(&expected,&worker);
        done.set_value();
        receiver.join();
        rx.require_group();
        verify(prepared&&moved&&rx.slack_ns==1000&&rx.receivers==1,"receiver_group");
        cout<<"PASS "<<binaryName<<" "<<names[j]<<" mock receiver 3 -> "<<rx.first_cpu
            <<"-"<<rx.first_cpu+3<<" slack_ns="<<rx.slack_ns<<'\n';
    }catch(const exception& e){cerr<<"FAIL "<<e.what()<<'\n';return 1;}
}
