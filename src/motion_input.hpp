#pragma once
#include "kinematics.hpp"
#include "track_values.hpp"
#include <cstdint>
#include <sstream>
#include <string>
#include <string_view>

namespace carry {
using Vec = std::array<double, 3>;
using TcpPair = std::array<Vec, 2>;  // Absolute left/right TCP coordinates in base_link, mm.
using Joints = std::array<double, 6>;
using JointPair = std::array<Joints, 2>;  // Left then right, radians.

struct ArmFrame {
    Joints q, cmd;       // Simulated encoder sample and new target, rad.
    Vec xyz, rpy;        // FK of q in base_link, mm and rad.
    double speed;        // Norm of consecutive FK positions / virtual dt.
};
struct PairFrame {
    ArmFrame left, right;
    double relative_mm, relative_rad;
    bool settled;
};

using Time = std::int64_t;
constexpr int dt_ms = test1224::period / test1224::ms;
static_assert(dt_ms == 8);
constexpr int sample_ms = trackcfg::sample_ms;
constexpr int stale_ms = 4 * sample_ms;  // Offline experiment, not a hardware limit.
using test1224::verify;

// The transport and controller share physical side indices, even for a
// right-only plan. Empty array slots are storage only, never arm feedback.
inline int side_mask(std::string_view sides) {
    return sides=="left"?1:sides=="right"?2:sides=="both"?3:0;
}
inline TcpPair origin(const JointPair& q,int mask=3) {
    verify(mask>=1&&mask<=3,"invalid_arm_mask");
    TcpPair out{};
    if(mask&1)out[0]=force_edg::forward(q[0],force_edg::Side::Left).xyz_mm;
    if(mask&2)out[1]=force_edg::forward(q[1],force_edg::Side::Right).xyz_mm;
    return out;
}

struct Stamp {
    Time seq = 0, ms = -1;
    bool valid = true;  // Invalidated frames advance ordering, never the lease.
    Time age(Time now) const { return seq == 0 ? -1 : now - ms; }
    bool fresh(Time now, Time lifetime = stale_ms) const {
        return valid && seq > 0 && ms >= 0 && ms <= now && age(now) <= lifetime;
    }
    void check(const Stamp& prev, Time now) const {
        verify(seq > prev.seq && ms > prev.ms && ms <= now, "invalid source seq/timestamp");
    }
};
struct Monitor : Stamp {
    std::string action = "PAUSE", reason = "no_sample";
    double scale = 0;
};
struct Target : Stamp {
    TcpPair xyz{};
    bool active = false;
};

struct Inputs {
    Monitor monitor;
    Target prev, target;
    const char* base_issue=nullptr; // 本轮底盘静止证据失效，不能靠按键解除
    bool new_target = false;
    bool monitor_gap = false, target_gap = false;
    bool zone_required = true, supervised = true; // 离线输入自带监控，现场由 Events 逐拍设置监督状态。
    std::string key;
    // Separate physical operator and Python task. No transport field can set the clearance window.
    char skill_key='.';
    bool operator_slow=false,skill_slow=false; // OR of protective intents in this cycle
    Time zone_clear_ms=trackcfg::zone_clear_ms;
    bool resume_permit=true; // Events verifies the last displayed pause and segment.
    Time now = 0;
    Time monitor_age_ms = trackcfg::zone_age_ms, target_age_ms = trackcfg::hand_age_ms;
    bool monitor_fresh() const { return monitor.fresh(now,monitor_age_ms); }
    bool zone_paused() const { return zone_required && monitor.action=="PAUSE"; }
    bool target_fresh() const { return target.fresh(now,target_age_ms); }
};

inline TcpPair mix(const TcpPair& a, const TcpPair& b, double u) {
    if (u <= 0) return a;
    if (u >= 1) return b;
    TcpPair out{};
    for (int i=0; i<2; ++i) out[i] = xyz::add(a[i], xyz::scaled(tcp_limits::sub(b[i],a[i]),u));
    return out;
}
inline double separation(const TcpPair& a, const TcpPair& b,int mask=3) {
    const auto distance=[&](int j){return tcp_limits::length(tcp_limits::sub(b[j],a[j]));};
    return mask==1 ? distance(0) : mask==2 ? distance(1) : std::max(distance(0),distance(1));
}

// A finite, positive FIR. Return the final point exactly once all taps
// agree: tiny residuals must not prevent the settled-state transition.
template<int N> class PositionMean {
    static_assert(N > 0);
    std::array<TcpPair,N> window_{};
    int head_ = 0;
public:
    void reset(const TcpPair& point) {
        window_.fill(point);
        head_ = 0;
    }
    bool full(const TcpPair& point) const {
        return std::all_of(window_.begin(),window_.end(),[&](const auto& v){return v==point;});
    }
    TcpPair push(const TcpPair& point) {
        window_[head_] = point;
        head_ = (head_ + 1) % N;
        if (full(point)) return point;
        TcpPair sum{};
        for (const auto& p : window_)
            for (int i=0; i<2; ++i) sum[i] = xyz::add(sum[i],p[i]);
        for (auto& v : sum) v = xyz::scaled(v,1./N);
        return sum;
    }
};

// Two independent absolute positions in one frame. Delay by one source period
// for interpolation. Never extrapolate a lost input, or replay a queue on R.
class Follow {
    PositionMean<trackcfg::filter_slots> primary_;
    PositionMean<trackcfg::stream_smooth_slots> secondary_;
    TcpPair last_{}, raw_{};
    bool smooth_ = false;
public:
    void reset(const TcpPair& point) {
        last_ = raw_ = point;
        primary_.reset(point);
        secondary_.reset(point);
        smooth_ = false;
    }
    bool drained() const {
        return primary_.full(last_) && (!smooth_ || secondary_.full(last_));
    }
    TcpPair next(const Inputs& input, bool braking, bool hand, double scale, bool tracking,
                 double speed_limit) {
        if (!braking) {
            const auto& a = input.prev;
            const auto& b = input.target;
            const Time at = input.now - sample_ms;
            if (a.seq && at >= a.ms && (!hand || a.active || !b.active)) {
                const auto next = mix(a.xyz, b.xyz, double(at-a.ms) / (b.ms-a.ms));
                const double limit = speed_limit * dt_ms / 1000.;
                if (hand) {
                    // Scale each new hand displacement once. Discard any excess
                    // now, so a stopped hand cannot pull us up to an old pose.
                    const double shift = separation(next,raw_);
                    const double factor = tracking && shift > limit ? scale * limit / shift : scale;
                    for (int j=0; j<2; ++j)
                        last_[j] = xyz::add(last_[j],xyz::scaled(tcp_limits::sub(next[j],raw_[j]),factor));
                    raw_ = next;
                } else {
                    // The keyboard source already scales path time. Bound one
                    // delayed/interpolated step without shortening the segment.
                    const double shift = separation(next,last_);
                    last_ = tracking && shift > limit ? mix(last_,next,limit/shift) : next;
                }
            }
        }
        // During a brake, drain both stages using the frozen input. The
        // legacy offline model keeps its original single-window response.
        smooth_ = tracking;
        const auto filtered = primary_.push(last_);
        return smooth_ ? secondary_.push(filtered) : filtered;
    }
};
}  // namespace carry
