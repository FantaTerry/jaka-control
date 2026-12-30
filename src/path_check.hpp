#pragma once
#include "track_plan.hpp"

namespace tracking {
struct AxisCheck {
    LocalIK ik;
    PlanDynamics dynamics;
    Q last;
    V previous{}, actual{};
    double peak=0,previous_yaw=0,peak_yaw=0,peak_joint_rate=0;
    AxisCheck(const Q& q,Side side):ik(q,side),last(q){}
    void check(const V& offset,double yaw,const trackcfg::Limits& limits) {
        const Q cmd=offset==previous && yaw==previous_yaw?last:ik.target(offset,last,yaw);
        const V xyz=ik.checked_displacement(cmd,offset,yaw);
        Metrics metrics{};
        dynamics.check(sub(offset,previous),last,cmd,limits,metrics);
        tcp_limits::step(sub(xyz,actual),period,limits.output);
        tcp_limits::step(sub(tcp_limits::fk(cmd).p,tcp_limits::fk(last).p),period,limits.output);
        peak=std::max(peak,length(offset));
        peak_yaw=std::max(peak_yaw,std::abs(yaw));
        peak_joint_rate=std::max(peak_joint_rate,metrics.joint_rate_deg_s);
        last=cmd;previous=offset;actual=xyz;previous_yaw=yaw;
    }
};

// The offline candidate and both locked references go through the same
// geometry and dynamics checks. No hardware I/O, dispatch or simulated clock.
struct PathCheck {
    std::optional<AxisCheck> arms[2];
    carry::Sample goal{};
    explicit PathCheck(const carry::JointPair& q,int mask=3) {
        if(mask&1)arms[0].emplace(q[0],Side::Left);
        if(mask&2)arms[1].emplace(q[1],Side::Right);
    }
};
template<class Guard>
PathCheck check_path(const Plan& p,const carry::JointPair& lock,int mask,Guard guard){
    guard();
    verify(mask && (mask&p.mask)==mask,"check_path_side");
    const auto home=origin(lock,p.mask);
    PathCheck result(lock,mask);
    if(p.hand||p.hold())return result;
    carry::ExternalPath external;
    std::istringstream source(p.knots);
    external.read(source,p.kind,home,trackcfg::path_start_mm,true,p.limits.plan,p.mask);
    const auto count=external.travel_slots();
    verify(count>0 && count<=trackcfg::check_max_slots,"path_too_long");
    auto& goal=result.goal;
    auto check_goal=[&]{
        for(int j=0;j<2;++j)if(mask&(1<<j))
            result.arms[j]->check(sub(goal.goal[j],home[j]),goal.yaw_rad,p.limits);
    };
    for(int i=0;i<int(count);++i){
        guard();
        external.advance(goal,carry::dt_ms);
        check_goal();
        // 终点保持时两个静止差分覆盖加速度及跃度。
        if(goal.progress==1){check_goal();check_goal();}
    }
    verify(goal.progress==1,"incomplete_path");
    guard();
    return result;
}
} // namespace tracking
