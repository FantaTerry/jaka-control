#pragma once
// Shared active-arm planner. No SDK, device calls or transport.
#include "external_path.hpp"
#include "track_limits.hpp"
#include "motion_safety.hpp"
#include <string_view>
#include <optional>

namespace carry {
enum class State { Ready, Idle, Running, Braking, Paused, Resuming, Finishing, Done, Quit };
inline const char* name(State state) {
    constexpr const char* names[] = {"READY","IDLE","RUNNING","BRAKING","PAUSED","RESUMING",
                                     "FINISHING","DONE","QUIT"};
    return names[static_cast<int>(state)];
}

struct Sample {
    State state = State::Ready;
    double progress = 0, offset_mm = 0, target_mm_s = 0, requested = 0, scale = 0;
    int pause_id = 0, segment_id = 0;
    bool turn_settled=false, turn_waiting=false;
    // Distance to the latest valid, anchored input, before smoothing (mm).
    double stream_error_mm=-1;
    bool released = false, aligned = false, can_resume=false;
    unsigned restrictions=0;
    bool human_required=false;
    std::string_view reason, pause_reason, leg = "OUT";
    TcpPair goal{};
    PairFrame pair{};
    double yaw_rad = 0;  // PAIR 两腕相对各自锁定姿态绕 base_link Z 的偏转角。
};

inline double smooth(double u) { return u*u*(3 - 2*u); }

// Historical simulator and test fixtures only. V2 paths always use ExternalPath.
// Absolute knots (base_link, mm) in PAIR, common offsets in CARRY.
class Path {
    const TcpPair origin_;
    const double distance_, leg_ms_, ramp_ms_, cruise_;
    const bool absolute_;
    TcpPair turn_;
    Vec delta_;
    double phase_ = 0;
    double ramp_area(double t) const {
        const double u = t / ramp_ms_;
        return ramp_ms_ * u*u*u * (1 - 0.5*u);
    }
    double position(double t) const {
        if (t < ramp_ms_) return cruise_ * ramp_area(t);
        if (t > leg_ms_ - ramp_ms_) return distance_ - cruise_ * ramp_area(leg_ms_ - t);
        return cruise_ * (t - 0.5*ramp_ms_);
    }
public:
    Path(const TcpPair& origin, Vec axis, double d, double leg_ms, bool absolute, double plan_limit) :
        origin_(origin), distance_(d), leg_ms_(leg_ms), ramp_ms_(leg_ms/8),
        cruise_(leg_ms>ramp_ms_ ? d / (leg_ms - ramp_ms_) : 0.), absolute_(absolute) {
        const double n = tcp_limits::length(axis);
        verify(std::isfinite(n) && n > 0, "invalid axis");
        verify(std::isfinite(d) && d > 0 && std::isfinite(leg_ms) && leg_ms >= trackcfg::min_segment_ms,
               "invalid distance or duration");
        const double limit = plan_limit;
        if (cruise_*1000 > limit)
            throw std::runtime_error("plan peak speed mm_s=" + std::to_string(cruise_*1000) +
                                     " limit_mm_s=" + std::to_string(limit));
        delta_ = xyz::scaled(axis,d/n);
        turn_ = {xyz::add(origin[0],delta_), xyz::add(origin[1],xyz::scaled(delta_,.5))};
    }
    double travel_slots(bool stream) const {
        return 2. * std::ceil((stream ? .5 : 1.) * leg_ms_ / dt_ms);
    }
    void advance(Sample& s, double elapsed) {
        phase_ = std::min(phase_ < leg_ms_ ? leg_ms_ : 2*leg_ms_, phase_ + elapsed);
        const double t = std::min(phase_, 2*leg_ms_ - phase_);
        const double ramp = std::min({t, leg_ms_ - t, ramp_ms_}) / ramp_ms_;
        s.target_mm_s = 1000*cruise_*smooth(ramp);
        s.offset_mm = position(t);
        s.progress = phase_ / (2*leg_ms_);
        s.leg = phase_ <= leg_ms_ ? "OUT" : "BACK";
        s.segment_id = phase_ <= leg_ms_ ? 1 : 2;
        const double u = s.offset_mm / distance_;
        if (absolute_) s.goal = mix(origin_,turn_,u);
        else {
            const auto offset = xyz::scaled(delta_,u);
            for (int i=0;i<2;++i) s.goal[i] = xyz::add(origin_[i],offset);
        }
        if (phase_ >= 2*leg_ms_) {
            s.state = State::Finishing;
            s.scale = s.requested = 0;
        }
    }
};

namespace detail {
// Only Motion owns a simulated Plant. TrackMotion consumes the caller's
// synchronized measurements and assumes the previous goal was acknowledged.
template<bool Tracking>
class Planner {
protected:
    const int mask_;
    bool uses(int j) const {return mask_&(1<<j);}
private:
    const double request_;
    const TcpPair home_;
    const bool stream_, hand_;
    ExternalPath external_;
    MotionSafety safety_;
    double operator_scale_ = 1;
    Time align_after_ = -1, idle_since_ = -1;
    double requested(const Inputs& in) const {
        if constexpr(Tracking)return safety_.limit();
        return in.zone_required ? std::min(operator_scale_,in.monitor.scale) : operator_scale_;
    }
    const double segment_mm_;
    std::optional<Path> path_;
    Follow follower_;
    TcpPair start_{};
    TcpPair input_origin_{};
    Time input_start_ms_ = -1;
    Inputs normalized_{};
    const int blend_ms = Tracking ? trackcfg::Limits::brake_ms(request_) : trackcfg::blend_ms;
    int blend_elapsed_ = blend_ms;
    double from_ = 0, scale_goal_ = 0;
    // Interruptible slew from the current scalar. A restriction discards
    // the interrupted target; no pending positive samples can leak through.
    int transition_ms_=blend_ms;
    void reset_scale(double value){
        s_.scale=scale_goal_=value;
        blend_elapsed_=blend_ms;
        transition_ms_=blend_ms;
    }
    bool manual_ = false, quitting_ = false;
    static constexpr double checkpoint_mm = Tracking ? trackcfg::align_mm : 1e-6;

    TcpPair measured() const { return {s_.pair.left.xyz,s_.pair.right.xyz}; }
    bool at_checkpoint() const {
        return (!Tracking || s_.pair.settled) && separation(measured(),s_.goal,mask_) <= checkpoint_mm;
    }
    bool aligned(const TcpPair& target) const {
        return separation(target,measured(),mask_) <= checkpoint_mm &&
               (!Tracking || (at_checkpoint() && separation(target,s_.goal,mask_) <= checkpoint_mm));
    }
    // Discard pre-engagement samples and translate the first active frame to
    // the last accepted goal. A measured offset is never itself a command.
    TcpPair anchored(const Target& target) const {
        if (target.ms <= input_start_ms_) return start_;
        TcpPair out{};
        for (int i=0;i<2;++i)if(uses(i))
            out[i] = xyz::add(start_[i],tcp_limits::sub(target.xyz[i],input_origin_[i]));
        return out;
    }
    const Inputs& follow_input(const Inputs& in) {
        if constexpr (!Tracking) return in;
        // Only the fields consumed by Follow are copied, with no string copies in the cycle.
        // When input is faster than 50 Hz, the nominal interpolation time
        // can predate both retained frames. Use the older endpoint, never
        // extrapolate past the latest sample or change its freshness clock.
        normalized_.now = in.prev.seq ? std::max(in.now,in.prev.ms + sample_ms) : in.now;
        normalized_.prev = in.prev;
        normalized_.target = in.target;
        normalized_.prev.xyz = anchored(in.prev);
        normalized_.target.xyz = anchored(in.target);
        return normalized_;
    }
    static bool monitor_valid(const Inputs& in) {
        if (!in.zone_required) return true;
        const auto& m = in.monitor;
        if (!(Tracking ? in.monitor_fresh() : m.fresh(in.now))) return false;
        if constexpr (!Tracking) return true;
        return m.ms >= 0 && m.ms <= in.now && !in.monitor_gap &&
               ((m.action == "ALLOW" && m.scale == 1.) ||
                (m.action == "SLOW" && m.scale > 0 && m.scale < 1.) ||
                (m.action == "PAUSE" && m.scale == 0));
    }
    bool target_valid(const Inputs& in) const {
        if (!(Tracking ? in.target_fresh() : in.target.fresh(in.now))) return false;
        if constexpr (!Tracking) return true;
        if (in.target.ms < 0 || in.target.ms > in.now) return false;
        for (int j=0;j<2;++j)if(uses(j))
            for (double x : in.target.xyz[j]) if (!std::isfinite(x)) return false;
        return true;
    }
    void blend(double goal) {
        if (goal == scale_goal_) return;
        from_ = s_.scale;
        scale_goal_ = goal;
        transition_ms_=blend_ms;
        if constexpr(Tracking) {
            // A marked endpoint already decelerates to zero in path space.
            // Shorten the scalar ramp only if both derivative budgets permit.
            if(goal==0 && from_>0 && external_.enabled()){
                const int n=int(std::min(double(blend_ms),2*external_.remaining_ms()/from_)/dt_ms);
                const double t=n*dt_ms/1000.;
                if(n>0 && 1.5*request_*from_<=trackcfg::accel_mm_s2*t &&
                   6*request_*from_<=trackcfg::jerk_mm_s3*t*t)transition_ms_=n*dt_ms;
            }
        }
        blend_elapsed_ = 0;
    }
    double advance_clock() {
        const double previous = s_.scale;
        blend_elapsed_=std::min(transition_ms_,blend_elapsed_+dt_ms);
        s_.scale=blend_elapsed_==transition_ms_?scale_goal_:
            from_+(scale_goal_-from_)*smooth(double(blend_elapsed_)/transition_ms_);
        if (s_.state == State::Resuming && blend_elapsed_ == transition_ms_)
            s_.state = State::Running;
        return dt_ms * .5 * (previous + s_.scale);
    }
    void brake(std::string_view why) {
        align_after_ = -1;
        ++s_.pause_id;
        s_.can_resume=false;
        if(why!="skill_pause")safety_.require_human();
        s_.state = State::Braking;
        s_.pause_reason = why;
        s_.aligned = s_.released = false;
        s_.requested = 0;
        blend(0);
    }
    void paused(const Inputs& in, bool monitor_ok, bool target_ok, bool releasing) {
        const bool previous=s_.can_resume;
        s_.can_resume=false;
        const bool clear=monitor_ok&&!in.zone_paused()&&(!Tracking||!safety_.zone_blocked());
        const bool checkpoint=at_checkpoint();
        s_.released = clear && !manual_ && (!Tracking||checkpoint);
        // A physical operator may consume their own pause directly on R.
        const bool own=Tracking && !stream_ && clear && checkpoint &&
                       safety_.operator_paused() && !safety_.skill_paused();
        s_.requested = s_.released ? requested(in) : 0;
        // Only a manual keyboard pause can request alignment with the release key.
        // A lost input, zone stop or hand still requires an explicit T.
        const bool keyboard_pause = Tracking && stream_ && !hand_ && s_.pause_reason == "manual_pause";
        const bool neutral = target_ok && !in.target.active && !in.target_gap && !in.monitor_gap;
        if (!s_.released || (keyboard_pause && !neutral)) align_after_ = -1;
        if (!s_.released || !neutral) s_.aligned = false;
        if (!monitor_ok) s_.reason = "monitor_loss";
        else if(Tracking&&safety_.zone_blocked())s_.reason="waiting_clear";
        else if(Tracking&&!checkpoint)s_.reason="checkpoint_mismatch";
        else if(own)s_.reason="press_R";
        else if (!s_.released) s_.reason = "release_first";
        else if (stream_) {
            if (in.key == "T" || (keyboard_pause && neutral && releasing))
                align_after_ = in.now;
            const bool here = neutral && aligned(in.target.xyz);
            if (!here) s_.aligned = false;
            // Recheck the held point on every tick. A transient unsettled frame
            // requires a new neutral sample, never replay of the previous direction.
            if (!s_.aligned && here && align_after_ >= 0 && in.new_target &&
                in.target.ms >= align_after_) {
                if (!keyboard_pause) align_after_ = -1;
                follower_.reset(Tracking ? s_.goal : measured());
                s_.aligned = true;
            }
            if (!s_.aligned) {
                s_.reason = align_after_ >= 0 ? "waiting_neutral" : "align_first";
                return;
            }
        }
        if (!s_.released && !own) return;
        s_.can_resume=checkpoint;
        if (in.key != "R") { s_.reason = "press_R"; return; }
        if(Tracking && (!previous || !in.resume_permit ||
                (in.skill_key=='R' && safety_.human_required()))) {
            s_.reason="new_resume_required";
            return;
        }
        if (!at_checkpoint()) {
            s_.reason = "checkpoint_mismatch";
            return;
        }
        if constexpr(Tracking){
            safety_.consume();manual_=false;s_.requested=requested(in);
        }
        s_.pause_reason = "";
        s_.released = s_.can_resume = false;
        if (stream_) {
            // Resume only arms a new direction. Old targets cannot advance this session.
            align_after_ = -1;
            s_.state = State::Idle;
            idle_since_ = in.now;
            reset_scale(s_.requested);
        } else {
            s_.state = State::Resuming;
            blend(s_.requested);
        }
    }
    void handle(const Inputs& in) {
        s_.reason = "";
        const bool monitor_ok = monitor_valid(in);
        const bool target_ok = target_valid(in);
        if (in.key == "Q") {
            if constexpr (Tracking) {
                quitting_ = true;
                if (s_.state == State::Running || s_.state == State::Resuming) brake("quit");
                else if (s_.state != State::Braking) {
                    s_.state = State::Finishing;
                    s_.scale = s_.requested = 0;
                }
                return;
            }
            s_.state = stream_ && s_.state == State::Idle && s_.segment_id ?
                State::Done : State::Quit;
            return;
        }
        const bool was_manual=manual_;
        if constexpr(Tracking) {
            // 底盘依赖失效后保留原有制动与停稳过程。Q 可正常收尾，R 不能解除。
            if(in.base_issue&&!quitting_){
                s_.released=s_.aligned=s_.can_resume=false;
                safety_.require_human();
                if(s_.state==State::Running||s_.state==State::Resuming||s_.state==State::Finishing)
                    brake(in.base_issue);
                else s_.reason=in.base_issue;
                return;
            }
            safety_.update(in,monitor_ok,s_.state==State::Paused||s_.state==State::Braking);
            manual_=safety_.paused();
            if(!in.supervised || (in.zone_required && (!monitor_ok||in.zone_paused())))
                safety_.require_human();
            if(s_.state==State::Finishing && !quitting_ &&
               (!in.supervised||manual_||!monitor_ok||safety_.zone_blocked())){
                brake(!in.supervised?"supervision_stale":!monitor_ok?"monitor_loss":
                      safety_.zone_blocked()?"monitor_pause":safety_.operator_paused()?"manual_pause":"skill_pause");
                return;
            }
        }else if (in.key == "SPACE") manual_ = true;
        if (s_.state == State::Braking || s_.state == State::Finishing) {
            if (in.key != ".") s_.reason = "waiting_feedback";
            return;
        }
        // 业务监督失效由执行端判定。只制动一次，恢复后仍须显式接续。
        if (Tracking && !in.supervised) {
            s_.released = s_.aligned = s_.can_resume = false;
            align_after_ = -1;
            if (s_.state == State::Running || s_.state == State::Resuming)
                brake("supervision_stale");
            else s_.reason = s_.state == State::Paused ? "supervision_stale" : "waiting_supervision";
            return;
        }
        if (in.key == "3") operator_scale_ = trackcfg::slow_scale;
        const bool releasing = Tracking ? was_manual&&!manual_ : manual_ && in.key == "1";
        if (!Tracking && in.key == "1") {
            manual_ = false;
            operator_scale_ = 1.;
        }
        if (s_.state == State::Paused) {
            paused(in,monitor_ok,target_ok,releasing);
            return;
        }
        if (s_.state == State::Ready) {
            if (in.key != "S") { s_.reason = "start_first"; return; }
            if (Tracking && !at_checkpoint()) { s_.reason = "bad_start"; return; }
            if (!monitor_ok || manual_ || in.zone_paused() || safety_.zone_blocked()) {
                s_.reason = monitor_ok ? "release_first" : "monitor_loss";
                return;
            }
            manual_ = false;
            if constexpr(Tracking)safety_.consume();
            s_.state = State::Running;
            reset_scale(s_.requested = requested(in));
            return;
        }
        if (in.zone_required && s_.state == State::Idle && !in.monitor.seq && in.now <= (Tracking ? in.monitor_age_ms : stale_ms)) {
            s_.reason = "waiting_monitor";
            return;
        }
        if (!monitor_ok || in.monitor_gap) { brake("monitor_loss"); return; }
        if (manual_ || in.zone_paused() || safety_.zone_blocked()) {
            if(Tracking&&safety_.skill_paused()&&!safety_.operator_paused()&&!safety_.zone_blocked()) {brake("skill_pause");return;}
            if (manual_ || in.monitor.reason=="manual_pause") brake("manual_pause");
            else if (in.monitor.reason=="zone_intrusion") brake("zone_intrusion");
            else if (in.monitor.reason=="zone_unknown") brake("zone_unknown");
            else brake("monitor_pause");
            return;
        }
        if (stream_ && (in.target.seq ? !target_ok || in.target_gap :
                        in.now > (Tracking ? in.target_age_ms : stale_ms))) {
            // 只有停稳交接或上一段已停稳才在 IDLE。等待新目标期间始终保持原点，
            // 新段仍需新授权、激活沿和 at_checkpoint()，复用反馈不能启动。
            if (Tracking && s_.state == State::Idle) {
                s_.reason = "waiting_target";
                return;
            }
            brake("target_loss");
            return;
        }
        s_.requested = requested(in);
        if (s_.state == State::Idle) {
            reset_scale(s_.requested);
            const bool engage = hand_ ? (in.new_target && in.prev.seq && !in.prev.active &&
                                         in.target.active && in.target.ms > idle_since_ && in.key != "R") :
                                        (in.key == "F" || in.key == "B");
            if (engage) {
                if (!in.new_target || !target_ok || !in.target.active || !aligned(in.target.xyz)) {
                    s_.reason = "bad_start";
                    return;
                }
                if constexpr(Tracking)safety_.consume();
                start_ = Tracking ? s_.goal : measured();
                input_origin_ = in.target.xyz;
                input_start_ms_ = in.target.ms;
                follower_.reset(start_);
                s_.goal = start_;
                s_.state = State::Running;
                s_.leg = hand_ ? "HAND" : (in.key == "F" ? "F" : "B");
                s_.progress = 0;
                s_.aligned = false;
                ++s_.segment_id;
            } else if (in.key == "R") s_.reason = "not_paused";
            return;
        }
        if (in.key == "R") s_.reason = "not_paused";
        const double source_limit = Tracking ? (hand_?std::min(trackcfg::hand_jump_speed,trackcfg::Limits::output):trackcfg::Limits::output) : tcp_limits::speed_mm_s;
        if ((hand_ || (Tracking && stream_)) && in.new_target &&
            separation(in.prev.xyz,in.target.xyz,mask_) > source_limit *
                (in.target.ms - in.prev.ms) / 1000. + 1e-9) {
            brake(hand_ ? "hand_jump" : "target_jump");
            return;
        }
        if (in.key == "F" || in.key == "B") s_.reason = "waiting_feedback";
        blend(s_.requested);
    }

protected:
    double output_cap()const{return trackcfg::Limits::output;}
    Sample s_;
    Planner(std::string_view which, Vec axis, double distance, double leg_ms,
            bool hand, std::istream* path, const JointPair& start, double request, int mask=3) :
        mask_(mask),request_(request),home_(origin(start,mask)),
        stream_(which == "STREAM"), hand_(hand), segment_mm_(.5*distance) {
        if (!path && !hand && which!="HOLD")
            path_.emplace(home_,axis,distance,leg_ms,which=="PAIR",request_);

        verify(stream_ || which=="PAIR" || which=="CARRY" || (Tracking && which=="HOLD"),"unknown motion case");
        verify(!hand_ || stream_, "hand requires STREAM");
        if (path) external_.read(*path,which,home_,Tracking ? trackcfg::path_start_mm : 1e-6,Tracking,request_,mask_);
        s_.goal = home_;
        if (stream_) {
            s_.state = State::Idle;
            s_.leg = "IDLE";
            follower_.reset(home_);
        }
    }

    double travel_slots() const {
        return external_.enabled() ? double(external_.travel_slots()) : path_ ? path_->travel_slots(stream_) : 0.;
    }
    void advance(const Inputs& in) {
        const auto prior = s_.state;
        s_.stream_error_mm=-1;
        handle(in);
        if (s_.state == State::Running || s_.state == State::Braking ||
            s_.state == State::Resuming) {
            const double previous_rate=s_.scale;
            const double elapsed = prior == State::Ready ? 0 : advance_clock();
            if (external_.enabled()) {
                external_.restrict_to_action(Tracking && s_.state==State::Braking,previous_rate);
                external_.advance(s_,elapsed);
                // Reaching an action gate with its own zero velocity stops
                // path time there. Release can only enter the next action later.
                if(Tracking && s_.state==State::Braking && external_.at_gate())reset_scale(0);
            }
            else if (!stream_) {
                if(Tracking && s_.turn_waiting){
                    if(s_.pair.settled){s_.turn_settled=true;s_.turn_waiting=false;}
                }else{
                    verify(path_.has_value(),"missing_fixed_path");
                    path_->advance(s_,elapsed);
                    s_.turn_waiting=Tracking && s_.progress==.5 && !s_.turn_settled;
                }
            }
            else {
                const auto old = s_.goal;
                const auto& target=follow_input(in);
                if(Tracking && s_.state==State::Running && target_valid(in))
                    s_.stream_error_mm=separation(target.target.xyz,measured());
                s_.goal = follower_.next(target,s_.state==State::Braking,hand_,s_.scale,Tracking,request_);
                s_.target_mm_s = separation(s_.goal,old)*1000/dt_ms;
                s_.offset_mm = separation(home_,s_.goal);
                if (s_.segment_id && !hand_)
                    s_.progress = std::min(1.,separation(start_,s_.goal)/segment_mm_);
            }
        }
    }
    const Sample& finish(const Inputs& in) {
        if (s_.state==State::Braking && s_.pair.settled &&
            (stream_ ? follower_.drained() : s_.scale == 0)) {
            s_.state = quitting_ ? State::Quit : State::Paused;
            s_.scale = 0;
            s_.released = !quitting_ && !in.base_issue && in.supervised && monitor_valid(in) && !manual_ && !in.zone_paused() && !safety_.zone_blocked();
        }
        if (s_.state==State::Finishing && s_.pair.settled)
            s_.state = quitting_ ? State::Quit : State::Done;
        if (stream_ && s_.state==State::Running && !in.target.active && follower_.drained()
            && (hand_ || separation(s_.goal,Tracking ? normalized_.target.xyz : in.target.xyz) < 1e-8)
            && s_.pair.settled) {
            s_.state = State::Idle;
            idle_since_ = in.now;
            s_.target_mm_s = 0;
        }
        if constexpr(Tracking){
            s_.restrictions=safety_.mask();
            s_.human_required=safety_.human_required();
            if(s_.state!=State::Paused)s_.can_resume=false;
        }
        if (s_.reason.empty() && s_.state==State::Braking) s_.reason = s_.pause_reason;
        return s_;
    }
};
}  // namespace detail

class TrackMotion : private detail::Planner<true> {
public:
    using Planner::travel_slots;
    TrackMotion(std::string_view which, bool hand, std::istream* path, const JointPair& start,
                const trackcfg::Limits& limits,int mask=3) :
        Planner(which,{},0,0,hand,path,start,limits.plan,mask) {}
    // Only historical offline tests supply an explicit synthetic round trip.
    TrackMotion(std::string_view which, Vec axis, double distance, double leg_ms,
                bool hand, std::istream* path, const JointPair& start, const trackcfg::Limits& limits,int mask=3) :
        Planner(which,axis,distance,leg_ms,hand,path,start,limits.plan,mask) {}

    // Feedback belongs to the previous acknowledged goal. Only xyz and settled
    // in Sample::pair are populated here. The caller owns the actual joint data.
    const Sample& step(const Inputs& in, const TcpPair& measured, bool settled) {
        if (s_.state == State::Quit || s_.state == State::Done) return s_;
        for(int j=0;j<2;++j)if(uses(j)){
            tcp_limits::finite(measured[j]);
            (j?s_.pair.right:s_.pair.left).xyz=measured[j];
        }
        const auto previous = s_.goal;
        const double previous_yaw = s_.yaw_rad;
        s_.pair.settled = settled && separation(previous,measured,mask_) <= trackcfg::settle_mm;
        advance(in);
        for (int i=0;i<2;++i)if(uses(i))
            tcp_limits::step(tcp_limits::sub(s_.goal[i],previous[i]),test1224::period,output_cap());
        if (s_.goal != previous || s_.yaw_rad != previous_yaw) s_.pair.settled = false;
        return finish(in);
    }
};
}  // namespace carry
