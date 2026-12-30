#pragma once
#include "session.hpp"
#include "edg_schedule.hpp"
namespace site {
template<class Before,class Ready>
NS enroll(Arm& a,Peer& peer,Bridge& app,const Session& t,EdgSchedule& rx,Before before,Ready ready_hook,Probe probe={}) {
    const int j=a.id;
#ifdef TRACKING
    constexpr NS lockWait=trackcfg::pair_lock_ms*ms, alignWait=trackcfg::pair_align_ms*ms;
#else
    constexpr NS lockWait=1200*ms,alignWait=500*ms;
#endif
    auto startup=[&]{peer.startup(app);t.valid();};
#ifdef TRACKING
    verify(t.args.uses(j)&&((peer.fd>=0)==(t.args.mask==3)),"worker_selection");
    rx.phase.paired=t.args.mask==3;
    startup();
#endif
    a.connect();constexpr bool review=mode==Mode::Servo||mode==Mode::Track||mode==Mode::Shadow;
    a.prepare(review?&t.reviewed[j]:nullptr,t.args.axes,probe,startup);
    if(review)check_load(delta(a.rpc,t.zero[j]),limits::channel_n,limits::channel_nm,"force_changed_since_review");
    startup();before();
    if(t.args.mask==3)peer.sync(-4,mono(),mono()+lockWait,false,startup);
    startup();a.start(startup);qualify(a,startup);
    // The SDK may have overridden the affinity it inherited at creation.
    // Do all /proc work before the pre-servo barrier and first slot deadline.
    rx.prepare();
    ready_hook();
#if defined(__linux__) && (defined(TRACKING) || defined(EDG_PROBE)) && !defined(CONTRACT_TEST)
    // Never silently fall back to both receivers sharing CPU 3 on this site.
    rx.require_group();
#endif
    auto rendezvous=[&](Slot phase){
        const NS limit=mono()+alignWait;
        NS edge=0;
#ifdef TRACKING
        if(phase==-2){
            rx.phase.estimate(a.initTrace,a.servo);
            edge=rx.phase.edge;
        }
#endif
        const NS ready=mono();
        if(t.args.mask!=3){startup();return ready;}
        const auto b=peer.sync(phase,ready,limit,false,[&]{
            startup();
            Sample s;a.readWarm(s,limit);a.checkStartupSample(s);
        },edge);
#ifdef TRACKING
        if(phase==-2)rx.phase.other=b.cacheEdge;
#endif
        return max(ready,b.stamp);
    };
#ifdef ENABLE_SERVO_OUTPUT
    rendezvous(-3);
    startup();a.enter(startup);qualify(a,startup);
#endif
    const NS earliest=rendezvous(-2)+2*ms;
#ifdef TRACKING
    const NS align=t.args.mask==3?rx.phase.choose(earliest,rx.phase.other):rx.phase.choose_local(earliest);
    // Preserve continuous qualification while waiting out the added fraction
    // of a period. Never borrow a warm packet for the first motion slot.
    if(rx.phase.used){
        for(NS now=mono();now+2*ms<align;now=mono()){
            startup();sleepTo(now+ms);
            Sample warm;a.readWarm(warm,align);a.checkStartupSample(warm);
        }
    }
#else
    const NS align=earliest;
#endif
    if(mono()<align)sleepTo(align);
    Sample s;a.readWarm(s,align+ms);a.checkStartupSample(s);
    startup();a.ref.fresh(mono());a.clock.fresh(mono());
    return align+period;
}

} // namespace site
