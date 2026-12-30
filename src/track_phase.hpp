#pragma once
#include "policy.hpp"
#include <ostream>

namespace tracking {
using namespace test1224;

// The timestamp of the last OLD and first NEW coherent SDK calls brackets
// an update of the SDK cache, not the instant of controller sampling or UDP
// arrival. Each process observes only its own cabinet on CLOCK_MONOTONIC.
struct Phase {
    NS edge=0, width=0, other=0, aligned=0, extra=0, clearance=0;
    bool used=false,paired=true;
    template<class Trace> void estimate(const Trace& trace,bool servo){
        edge=width=0;
        for(auto i=trace.size();i>1;--i){
            const auto& a=trace[i-2];
            const auto& b=trace[i-1];
            if(a.after!=servo || b.after!=servo)break;
            if(a.pre||a.stat||a.post||b.pre||b.stat||b.post||a.a!=a.b||b.a!=b.b||
               a.b[2]>=256||b.b[2]>=256||(b.b[2]+256-a.b[2])%256!=1)continue;
            if(!(a.begin>0 && a.begin<=a.host && a.host<=b.begin && b.begin<=b.host))continue;
            const NS span=b.host-a.begin;
            if(span<=0 || span>trackcfg::phase_bracket_us*1000LL)continue;
            width=span;
            edge=a.begin+span/2;
            return;
        }
    }
    // Choose the middle of the larger circular gap. Both processes use
    // the same inputs and tie break. The startup anchor is chosen only once.
    NS choose(NS earliest,NS peer,bool enable=trackcfg::phase_align){
        paired=true;other=peer;aligned=earliest;extra=clearance=0;
        auto recent=[&](NS t){return t>0&&t<=earliest&&earliest-t<=2*period;};
        used=enable&&recent(edge)&&recent(other);
        if(!used)return aligned;
        const NS a=std::min(edge%period,other%period),b=std::max(edge%period,other%period);
        const NS d=b-a;
        clearance=std::max(d,period-d)/2;
        const NS mid=((d>=period-d?a:b)+clearance)%period;
        extra=(mid+period-earliest%period)%period;
        aligned+=extra;
        return aligned;
    }
    // One local SDK cache edge has a unique opposite phase, no peer stamp.
    NS choose_local(NS earliest,bool enable=trackcfg::phase_align){
        paired=false;other=0;aligned=earliest;extra=clearance=0;
        used=enable&&edge>0&&edge<=earliest&&earliest-edge<=2*period;
        if(used){
            clearance=period/2;
            extra=(edge%period+clearance+period-earliest%period)%period;
            aligned+=extra;
        }
        return aligned;
    }
    void describe(std::ostream& out)const{
        out<<"phase_enabled="<<trackcfg::phase_align<<"\nphase_used="<<used
           <<"\nphase_local_edge_ns="<<edge<<"\nphase_local_width_ns="<<width
           <<'\n';
        if(paired)out<<"phase_peer_edge_ns="<<other<<'\n';
        out<<"phase_anchor_ns="<<aligned
           <<"\nphase_extra_ns="<<extra<<"\nphase_nominal_margin_ns="<<clearance<<'\n';
    }
};

// Pair locally-validated samples only. Neither absolute cabinet timestamps
// nor free-running counter values are comparable between different cabinets.
struct Mark {
    NS due=0,host=0;
    Tick key{};
    NS firstSeen=0;
    void check(NS wanted)const{
        verify(wanted>0&&due==wanted&&host>=due-trackcfg::prepare_us*1000LL&&host<=due+maxLate&&
               key[0]&&key[1]<1000000000UL&&key[2]<256,"feedback_pair_stamp");
        verify(!firstSeen||(firstSeen>0&&firstSeen<=host),"feedback_first_seen");
    }
    void pair(const Mark& other)const{
        check(due);other.check(due);
        verify(firstSeen&&other.firstSeen,"feedback_timeout");
        ClockCheck::check_age(std::max(host,other.host)-std::min(firstSeen,other.firstSeen));
    }
};
} // namespace tracking
