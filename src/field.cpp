// Stationary capture only. The TRACKING entry point lives in track_driver.cpp.
#if !defined(FEEDBACK_ONLY) || defined(ENABLE_SERVO_OUTPUT) || defined(TRACKING)
#error "field.cpp requires a feedback-only build without servo output"
#endif
#include "enroll.hpp"
#ifdef EDG_PROBE
#include "edg_evidence.hpp"
#endif

namespace site {
bool run(const Session& t,int j,Bridge& app,Peer& peer) {
    Recorder log;
#ifdef EDG_PROBE
    RxEvidence rx;
#else
    EdgSchedule rx;
#endif
    rx.place_worker(j);
    Arm a(arm_side(j));
    Q last{},baseline{};
    bool stopped=false;
    string reason;reason.reserve(256);
    try {
        const NS first=enroll(a,peer,app,t,rx,[]{},[&]{
#ifdef EDG_PROBE
            rx.attach(ports[j]);
#endif
        });
        Controller c(a.ref,a.rpc,a.clock,t.args.axes,mode,a.side,trackcfg::Limits(trackcfg::plan_speed_mm_s),t.args.params[j]);
        last=c.last_target();
        for(;;) {
            const Slot i=c.issued();
            auto& row=log.next();auto& s=row.s;s.due=first+i*period;
#ifdef EDG_PROBE
            rx.due=s.due;rx.prior=c.last_key();
#endif
            receive(a,s,c);
            s.genStart=mono();
            auto reject_send=[](const JointValue&)->int {
                throw runtime_error("observer_send");
            };
            c.cycle<JointValue>(s,row.m,[]{check();return mono();},reject_send,[&]{
                s.genEnd=mono();peer.ready(app,i,s.due+maxLate);
            });
            log.accept(row.m);last=c.last_target();baseline=c.baseline();
            peer.ack(i,c.last_sent(),s.due+period);
            app.feedback(i,s,row.m);
#ifdef EDG_PROBE
            rx.sample(s.b,0);
#endif
            if(log.committed==feedback_slots){
                stopped=true;reason="capture_complete";break;
            }
        }
    }catch(const Stopped&){stopped=true;reason="manual_stop";}
    catch(const LimitError& e){reason=e.what();log.fault=e.value;}
    catch(const exception& e){reason=e.what();}
    catch(...){reason="unknown_error";}
    // On failure close the barrier before any blocking SDK cleanup. An orderly
    // fixed-length capture leaves the link alive while the peer reads its final ack.
    if(log.committed!=feedback_slots || !stopped)peer.close_link();
#ifdef EDG_PROBE
    if(!stopped)rx.fault(a,reason);
    rx.before_close();
#endif
    a.stop();
    const auto audit=inspect_after_release(a,log,last,stopped);
    a.logout();
    const bool post=audit.passed;
    if(stopped&&!post)reason=audit.detail;
    if(stopped&&log.committed<=lead)reason="stopped_before_baseline_complete";
    if(stopped&&a.uncertain)reason="release_uncertain";
    if(stopped&&interrupted)reason="interrupted";
    bool success=stopped&&post&&!a.uncertain&&!interrupted&&log.committed>lead;
    success=success&&log.committed==feedback_slots&&!log.attempted&&!log.returned_ok&&
        a.off_edg==0&&a.out==0&&a.off_servo==missing&&reason=="capture_complete";
    if(!record(t,j,a,app,log,baseline,reason,audit,success))return false;
    rx.save(t.dir/names[j]);
    return success;
}
} // namespace site

int main(int argc,char** argv) {
    using namespace site;
    umask(0077);signals();
    try {
        Args args(argc,argv);
        static_assert(mode==Mode::Preview && edg_mode==1);
        verify(args.mask==3 && args.axes==Axes::Hold,"feedback_both_hold_only");
        // No observation job is registered in B6. A motion review cannot
        // authorize this distinct action, even in feedback-only mode.
        verify_station_lease(args.id,string("observe:")+binaryName);
        host(args.mask);
        Session t(args);t.open();
        const bool ok=launch(args.mask,t.supervisor,[&](int j,Bridge& app,Peer& peer){return run(t,j,app,peer);});
        return ok&&!interrupted?0:2;
    }catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
}
