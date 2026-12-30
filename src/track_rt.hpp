#pragma once
// Linux only. Called in each tracking worker after fork, before SDK creation.
#include <dlfcn.h>
#include <sched.h>
#include <sys/resource.h>
#include <sys/syscall.h>

namespace site {
struct TrackRuntime {
    int fifo_rc=missing,kit_rc=missing,policy=SCHED_OTHER,priority=0,release_rc=missing;
    bool active=false;

    // System RTKit grants RR to this thread only. No child process, sudo,
    // binary capabilities, system configuration or additional build dependency.
    static int request_rr()noexcept{
        struct Bus;
        struct Message;
        struct Error;
        using Open=int(*)(Bus**);
        using Timeout=int(*)(Bus*,uint64_t);
        using Call=int(*)(Bus*,const char*,const char*,const char*,const char*,Error*,Message**,const char*,...);
        using Close=Bus*(*)(Bus*);
        void* lib=dlopen("libsystemd.so.0",RTLD_NOW|RTLD_LOCAL);
        if(!lib)return -ENOENT;
        auto openBus=reinterpret_cast<Open>(dlsym(lib,"sd_bus_open_system"));
        auto limit=reinterpret_cast<Timeout>(dlsym(lib,"sd_bus_set_method_call_timeout"));
        auto call=reinterpret_cast<Call>(dlsym(lib,"sd_bus_call_method"));
        auto closeBus=reinterpret_cast<Close>(dlsym(lib,"sd_bus_close_unref"));
        int rc=-ENOSYS;
        if(openBus&&limit&&call&&closeBus){
            Bus* bus=nullptr;
            rc=openBus(&bus);
            if(rc>=0){
                rc=limit(bus,trackcfg::pair_align_ms*1000ULL);
                constexpr auto service="org.freedesktop.RealtimeKit1";
                if(rc>=0)rc=call(bus,service,"/org/freedesktop/RealtimeKit1",service,
                    "MakeThreadRealtime",nullptr,nullptr,"tu",
                    uint64_t(syscall(SYS_gettid)),uint32_t(trackcfg::rt_priority));
                closeBus(bus);
            }
        }
        dlclose(lib);
        return rc<0?rc:0;
    }
    // Limit uninterrupted real-time CPU use within this short-lived process.
    // A soft warning requests orderly shutdown using the existing signal path.
    static int budget()noexcept{
        rlimit r{};
        if(getrlimit(RLIMIT_RTTIME,&r))return -errno;
        r.rlim_max=min<rlim_t>(r.rlim_max,trackcfg::rt_cpu_ms*1000ULL);
        r.rlim_cur=min(r.rlim_cur,r.rlim_max/2);
        if(!r.rlim_cur)return -EPERM;
        if(signal(SIGXCPU,handler)==SIG_ERR||setrlimit(RLIMIT_RTTIME,&r))return -errno;
        return 0;
    }
    static const char* name(int p)noexcept{
        return p==SCHED_FIFO?"FIFO":p==SCHED_RR?"RR":"OTHER";
    }
    void start(int side){
        verify((sched_getscheduler(0)&~SCHED_RESET_ON_FORK)==SCHED_OTHER,"unexpected_worker_scheduler");
        if(trackcfg::rt_priority){
            fifo_rc=budget();
            if(!fifo_rc){
                sched_param p{trackcfg::rt_priority};
                if(sched_setscheduler(0,SCHED_FIFO|SCHED_RESET_ON_FORK,&p)){
                    fifo_rc=-errno;
                    if(fifo_rc==-EPERM||fifo_rc==-EACCES)kit_rc=request_rr();
                }
            }
        }
        sched_param p{};
        const int mode=sched_getscheduler(0);
        verify(mode>=0&&!sched_getparam(0,&p),"scheduler_readback");
        policy=mode&~SCHED_RESET_ON_FORK;priority=p.sched_priority;
        active=policy==SCHED_FIFO||policy==SCHED_RR;
        if(active)verify((mode&SCHED_RESET_ON_FORK)&&priority==trackcfg::rt_priority,"scheduler_mismatch");
        verify(active||!trackcfg::rt_required,"realtime_required");
        if(trackcfg::rt_priority&&!active)
            cerr<<string("[WARNING] ")+names[side]+" 实时调度未获准，普通调度 fifo_rc="+to_string(fifo_rc)+
                  " rtkit_rc="+to_string(kit_rc)+"\n";
    }
    void end()noexcept{
        if(!active)return;
        sched_param p{};
        release_rc=sched_setscheduler(0,SCHED_OTHER|SCHED_RESET_ON_FORK,&p)==0?0:-errno;
        if(!release_rc)active=false;
    }
    ~TrackRuntime(){end();}
};
} // namespace site
