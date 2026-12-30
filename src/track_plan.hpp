#pragma once
#include "track_values.hpp"
#include "controller.hpp"
#include "carry.hpp"
#include <cctype>
#include <string>
#include <sstream>
namespace tracking {
using namespace force_edg;
struct Plan {
    int mask=0;
    trackcfg::Limits limits;
    bool uses(int j)const{return j>=0&&j<2&&(mask&(1<<j));}
    bool coordinator(int j)const{return j==(mask==1?0:1);}
    std::string kind;
    bool hand=false,zone=false,stationary_base=false;
    carry::JointPair q{};
    std::string knots;
    bool stream()const{return kind=="STREAM";}
    bool hold()const{return kind=="HOLD";}
    static trackcfg::Limits read_limits(std::istream& in,int& mask){
        std::string version, sides;
        double request;
        verify(bool(in>>version>>sides)&&version=="V2"&&(mask=carry::side_mask(sides)),"invalid_plan_version_or_sides");
        verify(bool(in>>request)&&std::isspace(in.peek()),"invalid_speed_mm_s");
        return trackcfg::Limits(request);
    }
    explicit Plan(std::istream& in):limits(read_limits(in,mask)){
        std::string flag;
        verify(bool(in>>kind>>flag)&&(flag=="0"||flag=="1"||flag=="ZB"),"bad_plan");
        stationary_base=flag=="ZB";
        verify(!stationary_base||(mask==3&&kind=="PAIR"),"base_dependency");
        zone=flag!="0";
        hand=stream();
        verify(hold()||stream()||kind=="CARRY"||kind=="PAIR","case");
        verify(!hold()||!zone,"input_type");
        // Never borrow a missing joint from the following knot count, or
        // interpret spare joints from a dual plan as a single-arm path.
        std::string line,extra;
        verify(bool(std::getline(in>>std::ws,line)),"bad_joint_row");
        std::istringstream joints(line);
        for(int j=0;j<2;++j)if(uses(j))for(auto& x:q[j])
            verify(bool(joints>>x)&&std::isfinite(x),"bad_joint");
        verify(!(joints>>extra),"extra_joint");
        if(!hold()&&!stream()) {
            verify(bool(std::getline(in>>std::ws,knots))&&knots.size()<=2500000,"missing_path");
        }
        verify(!(in>>extra),"trailing_plan");
    }
    carry::TrackMotion motion(const carry::JointPair& lock)const{
        std::istringstream path(knots);
        return carry::TrackMotion(kind,hand,knots.empty()?nullptr:&path,lock,limits,mask);
    }
};
using carry::origin;

// Bound unsuccessful settle checks on unchanged commands. Deliberate
// operator pauses and idle time are not counted against this deadline.
struct SettleWatch {
    int count=0;
    void check(carry::State state,bool unchanged,bool settled){
        const bool waiting=state==carry::State::Finishing||state==carry::State::Braking;
        count=waiting&&unchanged&&!settled?count+1:0;
        if(count>=trackcfg::settle_timeout_slots)
            throw LimitError("stop_feedback_timeout",{"unsettled_slots",double(count),trackcfg::settle_timeout_slots,"ge"});
    }
};
// The native receiver owns the hand edge, even when the UI is a frame behind.
struct HandGate {
    bool idle=true,neutral=false;
    carry::Time after=-1;
    void clear(){neutral=false;after=-1;}
    void filter(carry::Inputs& in){
        const bool zone_stop=in.zone_required && (in.monitor_gap || !in.monitor_fresh() || in.zone_paused());
        // 首帧迟到也要撤销等待中的授权，不能靠它恢复旧的按下沿。
        const bool no_source=in.now>in.target_age_ms && (!in.target.seq || (in.new_target&&!in.prev.seq));
        if(!idle || !in.supervised || zone_stop || in.target_gap || no_source ||
           in.key=="SPACE" || in.key=="Q"){
            clear();
        }else if(in.key=="S"){
            clear();after=in.now;
        }else if(after>=0&&in.new_target&&in.target.ms>after&&!in.target.active){
            neutral=true;
        }
        if(idle&&in.new_target&&in.target.active&&(!neutral||in.target.ms<=after))
            in.new_target=false;
    }
    void commit(carry::State state){
        idle=state==carry::State::Idle;
        if(!idle)clear();
    }
};
struct Steady : SettleEvidence {
    int count=0;
    unsigned mask=0;
    Q last{};
    double last_yaw=0;
    bool sample(const Q& cmd,const Q& q,const Q& dq,Side side){
        return slot(cmd,0,assess(cmd,q,dq,sub(forward(q,side).xyz_mm,forward(cmd,side).xyz_mm),
                                 length(tcp_limits::fk(q,dq).v)),false);
    }
    bool slot(const Q& cmd,double yaw,unsigned rejected,bool reused){
        mask=rejected;
        if(last!=cmd||last_yaw!=yaw)mask|=changed;
        last=cmd;last_yaw=yaw;
        if(mask)count=0;
        else if(!reused)count=std::min(trackcfg::settle_slots,count+1);
        if(reused||count<trackcfg::settle_slots)mask|=warming;
        return mask==0;
    }
};
} // namespace tracking
