#pragma once
#include "controller.hpp"
#include "track_phase.hpp"
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <vector>
#include <string_view>

namespace tracking {
using namespace test1224;

// Each arm owns ONE SDK instance. Sampling has its own clock and preallocated
// history. It never advances the command clock, publishes targets or waits for
// the peer. A repeated key keeps the time of first coherent observation.
struct Reading {
    NS slot=0,due=0,begin=0,end=0,first=0;
    Tick a{},b{};
    int pre=missing,stat=missing,post=missing;
    bool valid=false,checked=false,tcpWarning=false,jointWarning=false;
    const char* result="invalid";
    Q q{},dq{},w{};
};
struct FeedbackSampler {
    static constexpr NS step=trackcfg::sample_period_us*1000LL;
    static constexpr NS guard=trackcfg::sample_guard_us*1000LL;
    static constexpr NS leadTime=trackcfg::prepare_us*1000LL;
    static_assert(period%step==0 && guard<leadTime && leadTime<step);
    std::vector<Reading> history;
    ClockCheck anchor{},latest{};
    // Fixed-size history above is for audit only. The active buffer is a
    // single checked snapshot in Controller, never a queue of pending sends.
    Q previousQ{},previousDq{},previousW{};
    double peakSpeed=0,peakFollow=0,peakForce=0;
    NS peakFollowSlot=-1,combinedSlots=0,lost=0,reused=0;
    NS slot=0,total=0,missed=0,distinct=0,duplicates=0,torn=0;
    explicit FeedbackSampler(size_t capacity=trackcfg::history_frames):history(capacity){
        verify(capacity>0,"feedback_capacity");
    }
    void start(const ClockCheck& clock){
        verify(!total&&clock.seen>=3&&clock.host>0,"feedback_anchor");
        anchor=latest=clock;
    }
    template<class Sample,class State>
    void record(Sample& s,NS begin,NS end,const Tick& a,const Tick& b,
                int pre,int stat,int post,const State& state,
                force_edg::Controller& control,force_edg::Metrics& out){
        auto& r=history[total++%history.size()];
        r={};r.slot=slot;r.due=s.due;r.begin=begin;r.end=end;
        r.a=a;r.b=b;r.pre=pre;r.stat=stat;r.post=post;
        ++s.preReads;
        if(pre||stat||post){
            r.result="rc";
            require_zero(pre,"rc_pre","feedback_pre_rc");
            require_zero(stat,"rc_stat","feedback_pre_rc");
            require_zero(post,"rc_post","feedback_pre_rc");
        }
        if(a!=b){r.result="crossed";++torn;return;}
        verify(begin>0&&end>=begin&&begin>=latest.host&&b[0]&&b[1]<1000000000UL&&b[2]<256,
               "bad_feedback_stamp");
        for(int i=0;i<6;++i){
            r.q[i]=state.jointVal.jVal[i];r.dq[i]=state.jointVel.jVel[i];
            verify(std::isfinite(r.q[i])&&std::isfinite(r.dq[i]),"invalid_feedback_joint");
        }
        r.w=force_edg::six(state.torqSensor);
        r.valid=true;
        if(b==latest.key){
            r.first=latest.host;r.result="repeat";++duplicates;
            if(distinct)verify(r.q==previousQ&&r.dq==previousDq&&r.w==previousW,"snapshot_changed");
        }else{
            const auto advance=(b[2]+256-latest.key[2])%256;
            const bool missingFrame=advance!=1;
            r.result=missingFrame?"gap":"new";r.first=end;
            if(missingFrame)s.feedbackGapKind="source_gap";
            // An intermediate sample can raise a warning even if superseded.
            const auto prior=control.speed_warnings();
            control.observe(b,end,r.q,r.dq,r.w,out);
            r.tcpWarning=control.speed_warnings().tcp!=prior.tcp;
            r.jointWarning=control.speed_warnings().joint!=prior.joint;
            lost+=advance-1;
            latest={b,end,latest.seen+1};
            previousQ=r.q;previousDq=r.dq;previousW=r.w;
            ++distinct;++s.checkedFrames;r.checked=true;
            peakSpeed=std::max(peakSpeed,out.measured_speed);
            peakForce=std::max(peakForce,force_edg::length(out.user_N));
            if(out.follow_valid && (peakFollowSlot<0 || out.follow_mm>peakFollow)){
                peakFollow=out.follow_mm;peakFollowSlot=slot;
            }
        }
    }
    // Publish only a previously checked, complete sample. A torn read
    // cannot replace a good pre-read. Reuse never changes the first-seen age.
    template<class Sample> bool select(Sample& s){
        if(!distinct)return false;
        latest.recent(s.end);
        s.reused=s.checkedFrames==0;
        reused+=s.reused;
        if(s.checkedFrames>1){
            ++combinedSlots;
            if(std::string_view(s.feedbackGapKind)=="none")s.feedbackGapKind="observed_between_slots";
        }
        s.firstSeen=latest.host;
        s.a=s.b=latest.key;
        std::copy_n(previousQ.begin(),6,s.st.jointVal.jVal);
        std::copy_n(previousDq.begin(),6,s.st.jointVel.jVel);
        const auto& w=previousW;
        s.st.torqSensor={w[0],w[1],w[2],w[3],w[4],w[5]};
        return true;
    }
    // Last poll and snapshot selection precede dispatch. No SDK read or
    // retry in the dispatch window. Missed opportunities never pile up.
    template<class Sample,class Now,class Sleep,class Read>
    void collect(Sample& s,Now now,Sleep sleep,Read read){
        verify(anchor.host>0,"feedback_anchor");
        s.readReady=s.due-leadTime;
        for(NS wake=s.readReady-period+step;wake<=s.readReady;wake+=step){
            if(now()<wake)sleep(wake);
            const NS begin=now();
            if(begin+guard>=std::min(wake+step,s.due)){
                ++missed;++s.preMissed;continue;
            }
            read(begin);
        }
        s.begin=s.end=s.readDecision=now();
        verify(s.end>=s.readReady,"snapshot_early");
        at_most(s.end-s.due,maxLate,"snapshot_late_ns","snapshot_deadline");
        verify(select(s),"no_checked_feedback");
        s.pre=s.stat=s.post=0;
        s.frame=s.end;
        s.readStage=s.reused?"cached":"fresh";
    }
    NS dropped()const{return std::max<NS>(0,total-NS(history.size()));}
    void save(const std::filesystem::path& dir,bool capture)const{
        std::ofstream out(dir/"feedback.txt");
        out.exceptions(std::ios::badbit|std::ios::failbit);
        out<<"capture_enabled="<<capture<<"\nanchor_s="<<anchor.key[0]<<"\nanchor_ns="<<anchor.key[1]
           <<"\nanchor_c="<<anchor.key[2]<<"\nanchor_host_ns="<<anchor.host
           <<"\nhistory_dropped="<<dropped()<<"\nread_count="<<total<<"\nnew_count="<<distinct
           <<"\nmissing_frames="<<lost<<"\nreused_slots="<<reused<<"\ncombined_slots="<<combinedSlots<<"\nrepeat_count="<<duplicates<<"\ncrossed_count="<<torn<<"\npre_missed="<<missed<<'\n';
        out.close();
        if(!capture)return;
        std::ofstream f(dir/"feedback.csv");
        f.exceptions(std::ios::badbit|std::ios::failbit);
        f<<"slot,due_ns,kind,read_begin_ns,read_end_ns,s0,ns0,c0,s,ns,c,rc_pre,rc_stat,rc_post,first_seen_ns,result,checked";
        for(auto label:{"q_rad","dq_rad_s","wrench"})for(int i=1;i<=6;++i)f<<','<<label<<i;
        f<<",tcp_speed_warning,joint_speed_warning\n"<<std::setprecision(17);
        for(NS i=dropped();i<total;++i){
            const auto& r=history[i%history.size()];
            f<<r.slot<<','<<r.due<<','<<"pre"<<','<<r.begin<<','<<r.end;
            for(auto key:{r.a,r.b})for(auto x:key)f<<','<<x;
            f<<','<<r.pre<<','<<r.stat<<','<<r.post<<',';
            if(r.first)f<<r.first;
            f<<','<<r.result<<','<<r.checked;
            for(const auto& a:{r.q,r.dq,r.w})for(double x:a){f<<',';if(r.valid)f<<x;}
            f<<','<<r.tcpWarning<<','<<r.jointWarning<<'\n';
        }
        f.close();
    }
};
} // namespace tracking
