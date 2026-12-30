#pragma once
// Shared by feedback and servo builds. This code runs before the motion
// rendezvous, never in the servo loop or in the emergency release path.
#include "site.hpp"
#ifdef TRACKING
#include "track_phase.hpp"
#endif
#ifdef __linux__
#include <dirent.h>
#include <sched.h>
#include <sys/prctl.h>
#if defined(TRACKING) && (!defined(CONTRACT_TEST) || defined(PLACEMENT_TEST))
#include "track_rt.hpp"
#endif
#endif
namespace site {
struct EdgSchedule {
#ifdef TRACKING
    tracking::Phase phase;
    static constexpr int width=trackcfg::cpu_width,cores=trackcfg::cpu_count;
    static constexpr int first[2]={trackcfg::left_cpu,trackcfg::right_cpu};
    static constexpr int split=trackcfg::control_cpus;
    static constexpr long slack=trackcfg::timer_slack_ns;
    static_assert(split>0&&split<width);
#if defined(__linux__) && (!defined(CONTRACT_TEST) || defined(PLACEMENT_TEST))
    TrackRuntime rt;
#endif
#else
    static constexpr int width=4,cores=12;
    static constexpr int first[2]={4,8};
    static constexpr int split=0;
    static constexpr long slack=1000;
#endif
    int first_cpu=-1;
    long slack_ns=-1;
    // SDK threads inherit the background group. After they start, move
    // only their owning control thread to the front of the side's group.
    void place_worker(int j){
        verify(j==0||j==1,"worker_side");
#if defined(__linux__) && (!defined(CONTRACT_TEST) || defined(PLACEMENT_TEST))
        static_assert(cores<=CPU_SETSIZE);
        cpu_set_t allowed{},group;
        bool available=!sched_getaffinity(0,sizeof allowed,&allowed)&&sysconf(_SC_NPROCESSORS_ONLN)==cores;
        // Each participating worker verifies its own full CPU group before
        // pre-login rendezvous. A single worker needs no peer CPU allocation.
        const int start=first[j];
        for(int k=start;k<start+width;++k)if(!CPU_ISSET(k,&allowed))available=false;
        CPU_ZERO(&group);
        for(int k=start+split;k<start+width;++k)CPU_SET(k,&group);
        if(available&&!sched_setaffinity(0,sizeof group,&group)&&
           !sched_getaffinity(0,sizeof allowed,&allowed)&&CPU_EQUAL(&allowed,&group))first_cpu=start;
#ifdef TRACKING
        verify(first_cpu>=0,"edg_worker_affinity");
        rt.start(j);
#endif
#else
        (void)j;
#endif
    }
    void end_control()noexcept{
#if defined(__linux__) && defined(TRACKING) && (!defined(CONTRACT_TEST) || defined(PLACEMENT_TEST))
        rt.end();
#endif
    }
    // Some SDK builds set an independent affinity in the asynchronous
    // receiver. Check the effective masks after EDG starts and correct only
    // this process's named normal-policy SDK threads.
    string threads;
    int receivers=0,matched=0;
    bool isolated=false;
    void receiver_placement()noexcept{
#if defined(__linux__) && (!defined(CONTRACT_TEST) || defined(PLACEMENT_TEST))
        if(first_cpu<0)return;
        DIR* dir=opendir("/proc/self/task");
        if(!dir)return;
        try{
            cpu_set_t worker,background,initial;
            CPU_ZERO(&background);
            for(int k=split;k<width;++k)CPU_SET(first_cpu+k,&background);
            bool grouped=!sched_getaffinity(0,sizeof initial,&initial)&&CPU_EQUAL(&initial,&background);
            worker=background;
#ifdef TRACKING
            CPU_ZERO(&worker);
            for(int k=0;k<split;++k)CPU_SET(first_cpu+k,&worker);
            grouped=grouped&&!sched_setaffinity(0,sizeof worker,&worker);
#endif
            ostringstream report; // saved after shutdown, no output in the loop
            bool main_ok=false,background_ok=true;
            while(const auto* entry=readdir(dir)){
                char* end=nullptr;
                const auto tid=strtol(entry->d_name,&end,10);
                if(*end||tid<1)continue;
                const string base=string("/proc/self/task/")+entry->d_name+"/";
                ifstream comm(base+"comm");
                string name;
                cpu_set_t was,actual;
                if(!getline(comm,name)||sched_getaffinity(tid,sizeof was,&was))continue;
                const auto policy=sched_getscheduler(tid);
                int rc=missing;
                const bool receiver=tid!=getpid()&&name=="edgcli";
                const bool sdk=receiver||(split&&tid!=getpid()&&(name=="jakarobot_heart"||name=="jakarobot_log"));
                if(grouped && sdk && policy==SCHED_OTHER && !CPU_EQUAL(&background,&was))
                    rc=sched_setaffinity(tid,sizeof background,&background);
                if(sched_getaffinity(tid,sizeof actual,&actual))continue;
                if(tid==getpid())main_ok=grouped&&CPU_EQUAL(&worker,&actual);
                if(sdk&&split)background_ok&=policy==SCHED_OTHER&&CPU_EQUAL(&background,&actual);
                if(receiver){
                    ++receivers;
                    if(grouped && CPU_EQUAL(&background,&actual))++matched;
                }
                report<<"thread_"<<tid<<'='<<name<<" policy "<<policy<<" mask";
                for(int cpu=0;cpu<CPU_SETSIZE;cpu++)if(CPU_ISSET(cpu,&was))report<<' '<<cpu;
                report<<" set_rc "<<rc<<" effective";
                for(int cpu=0;cpu<CPU_SETSIZE;cpu++)if(CPU_ISSET(cpu,&actual))report<<' '<<cpu;
                report<<'\n';
            }
            isolated=main_ok&&background_ok;
            threads=report.str();
        }catch(...){}
        closedir(dir);
#endif
    }
    void prepare(){
#if defined(__linux__) && (!defined(CONTRACT_TEST) || defined(PLACEMENT_TEST))
        // Wait for the SDK's receiver to have published real feedback first.
        receiver_placement();
        // Apply only to this loop, after the SDK has made its own threads.
        if(prctl(PR_SET_TIMERSLACK,slack,0L,0L,0L)==0)
            slack_ns=prctl(PR_GET_TIMERSLACK,0L,0L,0L,0L);
#endif
    }
    bool verified()const{
        return first_cpu>=0 && receivers>0 && receivers==matched && (!split||isolated);
    }
    void require_group()const{
        verify(first_cpu>=0,"edg_worker_affinity");
        verify(receivers>0,"edg_receiver_not_found");
        verify(verified(),"edg_receiver_affinity");
#if defined(__linux__) && defined(TRACKING) && (!defined(CONTRACT_TEST) || defined(PLACEMENT_TEST))
        sched_param p{};
        verify(!sched_getparam(0,&p)&&p.sched_priority==rt.priority&&
               (sched_getscheduler(0)&~SCHED_RESET_ON_FORK)==rt.policy,"scheduler_changed");
#endif
    }
    void describe(ostream& out)const{
#ifdef TRACKING
        phase.describe(out);
#if defined(__linux__) && (!defined(CONTRACT_TEST) || defined(PLACEMENT_TEST))
        out<<"control_cpus="<<split<<"\nscheduler="<<TrackRuntime::name(rt.policy)
           <<"\npriority="<<rt.priority<<"\nfifo_rc="<<rt.fifo_rc<<"\nrtkit_rc="<<rt.kit_rc
           <<"\nrt_release_rc="<<rt.release_rc<<'\n';
#endif
#endif
        out<<"first_cpu="<<first_cpu<<"\nslack_ns="<<slack_ns
           <<"\nreceivers="<<receivers<<"\nmatched="<<matched
           <<"\nplacement_verified="<<verified()<<'\n'<<threads;
    }
    void save(const fs::path& dir)const{
        ofstream out;
        out.exceptions(ios::failbit|ios::badbit);
        out.open(dir/"rx.txt");
        describe(out);
        out.close();
    }
};
} // namespace site
