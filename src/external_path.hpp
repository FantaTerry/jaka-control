#pragma once
#include "motion_input.hpp"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <istream>
#include <limits>
#include <string>
#include <string_view>
#include <vector>

namespace carry {
class ExternalPath {
    struct Knot {
        Time ms = 0;
        TcpPair xyz{};
        double peak_mm_s = 0;  // Faster arm on the incoming segment.
        double yaw_rad = 0;    // Both wrists, relative to their own lock, about base_link Z.
    };
    std::vector<Knot> knots_;
    std::vector<std::size_t> ends_;
    std::size_t action_=0;
    bool braking_=false;
    int mask_=3;
    double fraction_=0, increment_=0, change_=0, brake_rate_=0;
    static double position(double t,double duration){
        const double ramp=duration/8,edge=std::min(t,duration-t);
        const double u=std::min(1.,edge/ramp);
        const double area=edge<ramp?ramp*u*u*u*(1-.5*u):edge-.5*ramp;
        const double fraction=area/(duration-ramp);
        return t<=duration/2?fraction:1-fraction;
    }
    TcpPair base_{};  // CARRY interpolates a common displacement before adding each TCP origin.
    std::size_t segment_ = 1;
    double phase_ms_ = 0;

public:
    bool enabled() const { return !knots_.empty(); }
    // Only explicit action ends are gates. Each has a native zero-velocity,
    // zero-acceleration endpoint from the 1/8 ramp, including for yaw.
    double remaining_ms() const {
        return knots_[ends_[action_]].ms-phase_ms_;
    }
    bool at_gate() const {return enabled() && remaining_ms()==0;}
    void restrict_to_action(bool braking,double rate) {
        if(braking&&!braking_){
            brake_rate_=rate;
        }
        braking_=braking;
    }
    // Each segment lands on its own endpoint, including off-grid durations.
    Time travel_slots() const {
        Time total = 0;
        for (std::size_t i=1;i<knots_.size();++i)
            total += (knots_[i].ms - knots_[i-1].ms + dt_ms-1) / dt_ms;
        return total;
    }

    void read(std::istream& in, std::string_view which, const TcpPair& home,
              double start_tolerance_mm, bool tracking, double plan_limit, int mask=3) {
        verify(mask>=1&&mask<=3,"invalid_path_sides");
        mask_=mask;
        knots_.clear();
        verify(which == "CARRY" || which == "PAIR", "invalid path case");
        verify(start_tolerance_mm >= 0 && start_tolerance_mm <= trackcfg::path_start_mm, "path start tolerance");
        const bool common = which == "CARRY";
        TcpPair start{};
        base_={};
        for(int j=0;j<2;++j)if(mask_&(1<<j)){
            tcp_limits::finite(home[j]);
            (common?base_:start)[j]=home[j];
        }
        in >> std::ws;
        ends_.clear();action_=0;braking_=false;fraction_=increment_=change_=0;
        if (in.peek()=='A') {
            std::string tag;
            int n=0;
            verify(tracking && (in>>tag>>n) && tag=="A" && n>0 && n<trackcfg::max_knots,
                   "action_count");
            for(int i=0;i<n;++i) {
                int k=0;
                verify((in>>k) && k>0 && (ends_.empty()||std::size_t(k)>ends_.back()),"action_order");
                ends_.push_back(std::size_t(k));
            }
            in>>std::ws;
        }
        const bool wrist = in.peek() == 'W';
        if (wrist) {
            std::string tag;
            verify(tracking && !common && (in >> tag) && tag == "W", "wrist yaw requires tracking PAIR");
        }
        int count;
        verify((in >> count) && count >= 2 && count <= trackcfg::max_knots, "invalid path size");
        if(ends_.empty()) ends_.push_back(count-1);
        verify(ends_.back()==std::size_t(count-1),"action_end");
        std::vector<Knot> path(count);
        for (int i = 0; i < count; ++i) {
            auto& k = path[i];
            verify((in >> k.ms) && k.ms >= 0 &&
                   k.ms <= std::numeric_limits<std::int32_t>::max(), "invalid path time");
            for (int j=0;j<2;++j)if(mask_&(1<<j)) {
                auto& p = k.xyz[j];
                verify(bool(in >> p[0] >> p[1] >> p[2]), "missing path coordinates");
                tcp_limits::finite(p);
                if(common)break;
            }
            if(common && mask_==3)k.xyz[1]=k.xyz[0];
            if (wrist) {
                double deg;
                verify((in >> deg) && std::isfinite(deg) && std::abs(deg) <= trackcfg::wrist_yaw_deg,
                       "invalid wrist yaw");
                verify(i || deg == 0, "wrist yaw must start at zero");
                k.yaw_rad = deg * test1224::rad;
            }
            if (!i) {
                const double error = separation(k.xyz,start);
                if (k.ms != 0 || error > start_tolerance_mm)
                    throw std::runtime_error("path start mismatch t_ms=" + std::to_string(k.ms) +
                        " error_mm=" + std::to_string(error) +
                        " limit_mm=" + std::to_string(start_tolerance_mm));
                // Use the locked origin for interpolation and the first speed check.
                k.xyz = start;
                continue;
            }
            const auto& prev = path[i-1];
            const double duration = k.ms - prev.ms;
            verify(duration >= trackcfg::min_segment_ms, "short or unordered path segment");
            k.peak_mm_s = 1000 * separation(prev.xyz, k.xyz) / (duration - duration/8);
            const double limit = tracking ? plan_limit : tcp_limits::speed_mm_s;
            if (!std::isfinite(k.peak_mm_s) || k.peak_mm_s > limit)
                throw std::runtime_error("path peak speed segment=" + std::to_string(i) +
                    " mm_s=" + std::to_string(k.peak_mm_s) + " limit_mm_s=" + std::to_string(limit));
        }
        std::string extra;
        verify(!(in >> extra), "trailing path input");
        knots_.swap(path);
        phase_ms_ = 0;
        segment_ = 1;
    }

    template<class S> void advance(S& s, double elapsed) {
        verify(enabled() && std::isfinite(elapsed) && elapsed >= 0, "invalid path advance");
        const double end = knots_.back().ms;
        if(at_gate() && elapsed>0) {
            if(braking_) elapsed=0;
            else if(phase_ms_<end) ++action_;
        }
        // Hit every waypoint, even at fractional speed or off-grid timestamps.
        if(elapsed>0 && phase_ms_==knots_[segment_].ms && phase_ms_<end){
            if(braking_)elapsed=0;
            else {++segment_;fraction_=increment_=change_=0;}
        }
        const auto& a=knots_[segment_-1];
        const auto& b=knots_[segment_];
        const double duration=b.ms-a.ms, ramp=duration/8;
        const double old=phase_ms_;
        phase_ms_=std::min(old+elapsed,double(b.ms));
        // A declining time multiplier alone can still accelerate the TCP
        // on the rising part of a segment. Limit the actual shared fraction
        // (including yaw). Invert only when the envelope is active.
        if(braking_ && elapsed>0 && brake_rate_>0){
            // If acceleration is positive, instantly flattening speed can
            // itself violate the discrete jerk bound. Shed that slope first.
            const double span=separation(a.xyz,b.xyz);
            constexpr double dt=dt_ms/1000.;
            const double jerk_step=span>0 ? (trackcfg::jerk_mm_s3-1.e-4)*dt*dt*dt/span : 0.;
            const double floor=span>0 ? increment_+change_-jerk_step : 0.;
            const double envelope=increment_*std::min(1.,elapsed/(dt_ms*brake_rate_));
            const double cap=fraction_+std::max(envelope,floor);
            brake_rate_=elapsed/dt_ms;
            if(position(phase_ms_-a.ms,duration)>cap){
                double lo=old,hi=phase_ms_;
                for(int j=0;j<36;++j){
                    const double mid=.5*(lo+hi);
                    if(position(mid-a.ms,duration)<=cap)lo=mid;else hi=mid;
                }
                phase_ms_=lo;
            }
        }
        const double t=phase_ms_-a.ms,edge=std::min(t,duration-t);
        const double u=std::min(1.,edge/ramp);
        const double progress=position(t,duration);
        change_=std::max(0.,progress-fraction_)-increment_;
        increment_=std::max(0.,progress-fraction_);
        fraction_=progress;
        const auto point = mix(a.xyz, b.xyz, progress);
        s.yaw_rad = progress >= 1 ? b.yaw_rad : a.yaw_rad + progress * (b.yaw_rad - a.yaw_rad);
        for (int j = 0; j < 2; ++j) if(mask_&(1<<j))s.goal[j] = xyz::add(base_[j], point[j]);
        s.target_mm_s = b.peak_mm_s * u*u*(3 - 2*u);
        s.offset_mm = separation(knots_.front().xyz, point);
        s.progress = phase_ms_ / end;
        s.leg = "PATH";
        s.segment_id = static_cast<int>(segment_);
        if (phase_ms_ >= end && !braking_) {
            s.state = decltype(s.state)::Finishing;
            s.scale = s.requested = 0;
        }
    }
};
}  // namespace carry
