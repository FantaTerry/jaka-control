#pragma once
#include "motion_input.hpp"

namespace carry {
// Policy uses source timestamps only. The planner owns interpolation and
// dynamics. Hard feedback/command faults still reject the native send.
class MotionSafety {
    bool operator_slow_=false, skill_slow_=false;
    bool operator_pause_=false, skill_pause_=false;
    bool zone_blocked_=false, human_required_=false;
    double zone_cap_=1.;
    Time clear_begin_=-1, last_stamp_=-1, last_seq_=0;
    static void update_owner(bool& slow,bool& pause,bool stop,bool reduce,bool release,bool held) {
        if(reduce) slow=true;
        if(stop) pause=true;
        // A release while paused can never accidentally withdraw a slow request.
        if(release && !stop && !reduce) {
            if(pause) pause=false;
            else if(!held) slow=false;
        }
    }
public:
    void update(const Inputs& in,bool valid,bool held) {
        const bool permitted=in.supervised;
        update_owner(operator_slow_,operator_pause_,in.key=="SPACE",in.key=="3"||in.operator_slow,
                     permitted&&in.key=="1",held);
        update_owner(skill_slow_,skill_pause_,in.skill_key==' ',in.skill_key=='3'||in.skill_slow,
                     permitted&&in.skill_key=='1',held);
        if(operator_pause_)human_required_=true;
        if(!in.zone_required)return;
        const auto& m=in.monitor;
        // A missing initial reading cannot authorize start. Once present a
        // gap, an invalid frame or intrusion invalidates prior clearance.
        if(held && zone_cap_<1)zone_blocked_=human_required_=true;
        if(!valid||in.monitor_gap||m.action=="PAUSE"){
            clear_begin_=-1;
            if(m.seq || held || in.monitor_gap)zone_blocked_=human_required_=true;
        }else if(m.action=="SLOW"){
            if(held)zone_blocked_=human_required_=true;
            zone_cap_=std::min(zone_cap_,m.scale);
            clear_begin_=-1;
        }else if(m.seq!=last_seq_){
            if(last_stamp_<0 || m.ms<=last_stamp_ || m.ms-last_stamp_>in.monitor_age_ms ||
               m.seq<=last_seq_)clear_begin_=-1;
            if(clear_begin_<0)clear_begin_=m.ms;
            if(in.zone_clear_ms>0 && m.ms-clear_begin_>=in.zone_clear_ms) {
                zone_cap_=1.;
                zone_blocked_=false;
            }
        }
        if(m.seq!=last_seq_){last_stamp_=m.ms;last_seq_=m.seq;}
    }
    bool zone_blocked() const {return zone_blocked_;}
    bool paused() const {return operator_pause_||skill_pause_;}
    bool operator_paused() const {return operator_pause_;}
    bool skill_paused() const {return skill_pause_;}
    bool human_required()const{return human_required_;}
    double limit()const{
        return std::min(zone_cap_,operator_slow_||skill_slow_?trackcfg::slow_scale:1.);
    }
    void require_human(){human_required_=true;}
    void consume(){human_required_=operator_pause_=skill_pause_=false;}
    unsigned mask()const{
        return unsigned(operator_pause_) | (unsigned(skill_pause_)<<1) | (unsigned(zone_blocked_)<<2)
             | (unsigned(operator_slow_)<<3) | (unsigned(skill_slow_)<<4) | (unsigned(zone_cap_<1)<<5);
    }
};
} // namespace carry
