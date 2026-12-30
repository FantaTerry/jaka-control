#pragma once
#include "track_plan.hpp"
#include "bridge.hpp"
namespace site {
// Fixed layout, protocol revision in the high byte and active mask in the low byte.
constexpr NS track_wire_tag(int mask){return 0x400|mask;}
struct Event {
    NS stamp,key,monitor_seq,monitor_ms,action;
    double scale;
    NS target_seq,target_ms,active;
    carry::TcpPair xyz;
    NS skill_key,pause_id,segment_id;
    NS observed; // Python 处理完的状态原戳，与按键及外部样本时间相互独立。
    NS tag;
};
// The slot's *measured* values precede its acknowledged target. Both timestamps
// are on this host's monotonic clock. Never use shadow targets as measurements.
struct Feedback {
    NS host;
    Tick key;
    Q q,dq,w;
    V tcp;
    NS steady,first_seen_ns;
    NS tcp_warnings=0,joint_warnings=0;
};
using FeedbackPair=std::array<Feedback,2>;
struct Display {
    NS stamp;
    carry::TcpPair pos;
    double scale;
    char state[16],reason[32];
    NS consumed_stamp,direction;
    FeedbackPair feedback;
    carry::TcpPair goal;
    double progress;
    NS pause_id,segment_id,released,aligned,armed,neutral,can_resume,human_required,restrictions,tag;
};
static_assert(sizeof(Event)==160&&sizeof(Feedback)==232&&sizeof(Display)==728);
// Only ZB plans carry a stationary-base sample (monotonic ms) or a failure code.
// The unchanged 160-byte layout remains available for independent arm sessions.
struct StationEvent { Event event; NS base_ms; };
static_assert(sizeof(StationEvent)==168);
struct Events {
    int fd;
    const int mask;
    NS started=0,latest=0,shown=0,observed=0;
    Slot dropped=0;
    NS offered=0,pause=0,segment=0;
    carry::Inputs in{};
    const bool stationary_base;
    NS last_base=0;
    static constexpr NS base_age_ms=300; // 与 chassis.BASE_MAX_AGE_MS 一致，待工位核定
    void base_status(NS now, NS stamp){
        if(in.base_issue)return; // Reject even a late good sample after any gap.
        if(stamp<0)in.base_issue=stamp==-1?"base_moving":stamp==-2?"base_stale":"base_unknown";
        else if(stamp<=0||stamp>now||stamp<last_base||now-stamp>=base_age_ms)in.base_issue="base_stale";
        else last_base=stamp;
    }
    Events(int f,bool zoned,bool hand=false,int active=3,bool base=false)
            :fd(f),mask(active),stationary_base(base){
        verify(!base||(zoned&&!hand&&active==3),"base_dependency");
        verify(mask>=1&&mask<=3,"active_selection");
        in.monitor.reason.reserve(32);
        in.zone_required=zoned;
        in.supervised=false;
        in.target_age_ms=hand?trackcfg::hand_age_ms:trackcfg::control_age_ms;
    }
    void message(const char* value){
        auto n=std::strlen(value);
        verify(::send(fd,value,n,MSG_DONTWAIT)==ssize_t(n),"event_link");
    }
    void show(const carry::TcpPair& pos,const carry::Sample& state,
              const FeedbackPair& feedback={},const carry::TcpPair& goal={},
              const tracking::HandGate& hand={}){
        Display d{mono()/ms,pos,state.scale,{},{},latest,0,feedback,goal,state.progress,
                  state.pause_id,state.segment_id,state.released,state.aligned,hand.after>=0,hand.neutral,
                  state.can_resume,state.human_required,state.restrictions,track_wire_tag(mask)};
        // Reserved storage is never presented as the other arm's measurement.
        if(mask!=3){
            const int idle=mask==1?1:0;
            d.feedback[idle]={};
            d.pos[idle]=d.goal[idle]={};
        }
        if(!state.can_resume || pause!=state.pause_id || segment!=state.segment_id)offered=0;
        if(state.state==carry::State::Running)
            d.direction=state.leg=="F"?1:state.leg=="B"?-1:0;
        const auto reason=state.reason.empty()?state.pause_reason:state.reason;
        // Stay latched internally. Losing either steady witness withdraws
        // PAUSED on the display until the active arms are re-qualified.
        const bool recheck=state.state==carry::State::Paused&&!state.pair.settled;
        std::strcpy(d.state,carry::name(recheck?carry::State::Braking:state.state));
        if(!reason.empty())std::memcpy(d.reason,reason.data(),std::min(sizeof(d.reason)-1,reason.size()));
        const auto n=::send(fd,&d,sizeof d,MSG_DONTWAIT);
        if(n<0&&(errno==EAGAIN||errno==EWOULDBLOCK)){++dropped;return;}
        verify(n==ssize_t(sizeof d),"display_disconnected");
        shown=d.stamp;
        pause=d.pause_id;segment=d.segment_id;
        if(state.can_resume && !offered)offered=shown;
    }
    static bool supervision_gap(NS age){
        verify(age>=0 && age<=trackcfg::telemetry_age_ms,"supervision_timeout");
        return age>trackcfg::control_age_ms;
    }
    carry::Inputs& read(){
        StationEvent packet_data{};
        Event& e=packet_data.event;
        const NS now=mono()/ms;
        if(stationary_base&&last_base)base_status(now,last_base);
        in.now=now-started;
        // 先检查旧回执，避免迟到的新包掩盖一次真实中断。进程心跳无法为回执续期。
        if(!observed)verify(in.now<=trackcfg::first_status_ms,"first_status_timeout");
        const bool gap=observed && supervision_gap(now-observed);
        in.supervised=observed && !gap;
        in.monitor_gap=in.monitor.seq&&!in.monitor_fresh();
        in.target_gap=in.target.seq&&!in.target_fresh();
        in.new_target=false;in.key=".";in.skill_key='.';in.resume_permit=false;
        in.operator_slow=in.skill_slow=false;
        bool had_target=false,had_monitor=false;
        int intents=0;
        for(int packet=0;;++packet){
            const auto n=::recv(fd,&packet_data,stationary_base?sizeof packet_data:sizeof e,MSG_DONTWAIT
#ifdef __linux__
                |MSG_TRUNC
#endif
            );
            if(n<0&&(errno==EAGAIN||errno==EWOULDBLOCK)){
                if(stationary_base&&!last_base&&!in.base_issue)in.supervised=false;
                return in;
            }
            // More than one nominal control window of queued intents cannot
            // authorize motion. Bounded drain, no unbounded work before send.
            verify(packet<trackcfg::control_age_ms/carry::dt_ms,"event_backlog");
            verify(n==ssize_t(stationary_base?sizeof packet_data:sizeof e)&&e.tag==track_wire_tag(mask),"event_version_or_sides");
            if(mask!=3)verify(e.xyz[mask==1?1:0]==V{},"inactive_target");
            verify(e.stamp>=started&&e.stamp>latest&&e.stamp<=now,
                   "stale_control");
            verify(e.observed>=started&&e.observed>=observed&&e.observed<=shown&&e.observed<=e.stamp,
                   "invalid_status_ack");
            if(stationary_base){
                verify(packet_data.base_ms<=e.stamp,"base_clock");
                base_status(now,packet_data.base_ms);
            }
            observed=e.observed;
            verify(now-observed<=trackcfg::telemetry_age_ms,"supervision_timeout");
            in.supervised=(!packet||in.supervised)&&!gap && now-observed<=trackcfg::control_age_ms;
            latest=e.stamp;
            verify(e.key>0&&e.key<=127&&std::strchr(".SFB13 RTQ!",int(e.key)),"input_key");
            verify(!e.skill_key||(e.skill_key>0&&e.skill_key<=127&&std::strchr(" 13R!",int(e.skill_key))),"skill_input");
            // Status acknowledgements and fresh hand samples are not keys.
            // Conflicting commands never authorize motion, in either order.
            const bool intent=e.key!='.'||(e.skill_key&&e.skill_key!='.');
            intents+=intent;
            const bool valid=in.supervised&&intents<=1&&e.pause_id==pause&&e.segment_id==segment;
            in.operator_slow|=e.key=='3'||e.key=='!';
            in.skill_slow|=e.skill_key=='3'||e.skill_key=='!';
            if(e.key=='Q')in.key="Q";
            else if(in.key!="Q"){
                if(e.key==32||e.key=='!')in.key="SPACE";
                else if(in.key!="SPACE" && e.key=='3')in.key="3";
                else if(in.key!="SPACE"&&in.key!="3"){
                    if(!valid)in.key=".";
                    else if(intent)in.key.assign(1,char(e.key));
                }
            }
            if(e.skill_key==32||e.skill_key=='!')in.skill_key=' ';
            else if(in.skill_key!=' ' && e.skill_key=='3')in.skill_key='3';
            else if(in.skill_key!=' ' && in.skill_key!='3'){
                if(!valid)in.skill_key='.';
                else if(intent)in.skill_key=e.skill_key?char(e.skill_key):'.';
            }
            if(in.skill_key=='R'&&in.key==".")in.key="R";
            // Only the R packet's own acknowledgement may consume the offer.
            // A later status-only packet cannot grant a missing permit.
            if(!valid||in.key!="R")in.resume_permit=false;
            else if(intent){
                in.resume_permit=offered&&e.observed>=offered;
                if(in.resume_permit)offered=0;
            }
            if(e.monitor_seq){
                verify(in.zone_required&&e.action!=3,"monitor_source_changed");
                verify(e.monitor_ms>=started&&e.monitor_ms<=e.stamp,"zone_clock");
                carry::Stamp m{e.monitor_seq,e.monitor_ms-started};
                m.check(in.monitor,in.now);
                verify((e.action>=-3&&e.action<=0&&e.scale==0)||
                       (e.action==1&&e.scale>0&&e.scale<=trackcfg::zone_scale)||
                       (e.action==2&&e.scale==1),"zone_action");
                // Advance source ordering even on expired samples. A negative
                // invalidation marker also rejects a whole mixed-age FIFO batch.
                m.valid=e.action!=-3&&m.fresh(in.now,in.monitor_age_ms);
                auto& v=in.monitor;
                // A later ALLOW cannot erase an earlier restrictive frame.
                if(had_monitor && v.action!="ALLOW")in.monitor_gap=true;
                had_monitor=true;
                static_cast<carry::Stamp&>(v)=m;
                in.monitor_gap|=!m.valid;
                v.scale=m.valid?e.scale:0.;
                v.action=!m.valid||e.action<=0?"PAUSE":e.action==1?"SLOW":"ALLOW";
                v.reason=!m.valid?"monitor_loss":e.action==-1?"zone_intrusion":e.action==-2?"zone_unknown":"monitor";
            }
            if(e.target_seq){
                verify(e.target_ms>=started&&e.target_ms<=e.stamp,"target_clock");
                carry::Stamp t{e.target_seq,e.target_ms-started};
                t.check(in.target,in.now);
                verify(e.active>=-1&&e.active<=1,"target_stamp");
                for(const auto& p:e.xyz)tcp_limits::finite(p);
                if(had_target)in.target_gap=true;
                had_target=true;
                t.valid=in.supervised&&e.active!=-1&&t.fresh(in.now,in.target_age_ms);
                in.prev=in.target;
                in.target={t,t.valid?e.xyz:carry::TcpPair{},t.valid&&e.active==1};
                in.target_gap|=!t.valid;
                in.new_target=t.valid;
            }
        }
    }
};
} // namespace site
