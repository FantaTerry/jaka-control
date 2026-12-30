#pragma once
#include "policy.hpp"
#include <algorithm>
#include <cmath>
namespace trackcfg {
// The request is per task. Hardware-facing ceilings and warnings come only
// from the station configuration compiled into this binary.
struct Limits {
    const double plan;
    static constexpr double output=tcp_limit_mm_s, feedback=feedback_warn_mm_s;
    static constexpr double joint_rate=joint_speed_deg_s, joint_warn=joint_warn_deg_s;
    explicit Limits(double requested_mm_s):plan(requested_mm_s) {
        static_assert(schema_version==2 && plan_speed_mm_s>0 && feedback>0 &&
                      joint_rate>0 && joint_warn>0 &&
                      plan_speed_mm_s*period_ms*1000<=output*min_cadence_us,
                      "invalid station speed budget");
        test1224::verify(std::isfinite(plan) && plan>0 && plan<=plan_speed_mm_s,"invalid_speed_mm_s");
    }
    // A cubic multiplier has area T/2. Round down the duration for distance,
    // then verify both derivative bounds. Never accelerate to recover lost time.
    static int brake_ms(double speed) {
        if(speed<=0)return blend_ms;
        const int duration=int(std::min(double(blend_ms),2000.*brake_budget_mm/speed)/period_ms)*period_ms;
        const double t=duration/1000.;
        test1224::verify(t>0 && 1.5*speed<=accel_mm_s2*t &&
                         6*speed<=jerk_mm_s3*t*t,"brake_budget_or_dynamics");
        return duration;
    }
};
} // namespace trackcfg
