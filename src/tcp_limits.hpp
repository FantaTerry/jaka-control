#pragma once
// Reject-only final gate. No SDK ownership, network I/O, motion generation or overrides.
#include "policy.hpp"
#ifdef TRACKING
#include "track_values.hpp"
#endif
#include <array>
#include <cmath>
#include <algorithm>
#include <limits>
#include <type_traits>

namespace tcp_limits {
using test1224::NS;
using test1224::Q;
using test1224::verify;
using test1224::period;
using test1224::ms;
using V = std::array<double,3>;
// The historical admittance model has no configuration or authority over tracking.
inline constexpr double legacy_speed_mm_s=5.;
#ifdef TRACKING
inline constexpr double speed_mm_s=trackcfg::tcp_limit_mm_s;
#else
inline constexpr double speed_mm_s=legacy_speed_mm_s;
#endif
#if defined(TRACKING) || defined(FEEDBACK_ONLY)
inline constexpr double reference_deg = trackcfg::reference_deg;
#else
inline constexpr double reference_deg = .005;
#endif
inline constexpr double tool_mm = 180.;
static_assert(period==8000000, "check EDG slot and step count");
#ifdef __FAST_MATH__
#error Finite checks require IEEE floating-point behavior
#endif

inline V sub(const V& a,const V& b) noexcept {
    return {a[0]-b[0],a[1]-b[1],a[2]-b[2]};
}
inline double length(const V& v) noexcept {
    return std::hypot(v[0],v[1],v[2]);
}
inline void finite(const V& v){
    for(double x:v)verify(std::isfinite(x),"tcp_nonfinite");
}
inline void velocity(const V& v,double cap=legacy_speed_mm_s){
    finite(v);
    test1224::at_most(length(v),std::min(legacy_speed_mm_s,cap),"speed_mm_s","tcp_feedback_speed_mm_s");
}
inline void step(const V& d,NS dt,double cap=speed_mm_s){
    finite(d);
    verify(dt>0,"tcp_clock");
    // No time credit for a late slot. Both the SDK cycle and wall time apply.
    const double bound=std::min(speed_mm_s,cap)*double(std::min(period,dt))/1.e9;
    test1224::at_most(length(d),bound,"step_mm","tcp_step_or_rate");
}

// Rigid base rotation/translation preserve distance and speed norms. The two
// surveyed tools have the same on-axis offset. Their fixed yaw does not change
// the TCP origin. Use each arm's own mount frame, never mix absolute frames.
// Geometry follows the supplied jaka_s5_dual.urdf. q in rad, dq in rad/s.
// Propagate velocity via omega cross displacement. No numerical differentiation.
struct Kinematics { V p{}, v{}; };
inline Kinematics fk(const Q& q,const Q& dq={}){
    test1224::pose(q);
    for(double a:dq)verify(std::isfinite(a),"tcp_bad_joint_rate");
    constexpr double origin[6][4]={
        {0,-.22535,120.15,0},{0,0,0,1.5708},
        {430,0,0,0},{368.5,0,-114,0},
        {0,-113.5,0,1.5708},{.26137,117.5,.25782,-1.5708}};
    double R[3][3]={{1,0,0},{0,1,0},{0,0,1}};
    V w{};
    Kinematics out{};
    auto shift=[&](double x,double y,double z){
        V d{};
        for(int i=0;i<3;++i){
            d[i]=R[i][0]*x+R[i][1]*y+R[i][2]*z;
            out.p[i]+=d[i];
        }
        for(int i=0;i<3;++i){
            int a=(i+1)%3,b=(i+2)%3;
            out.v[i]+=w[a]*d[b]-w[b]*d[a];
        }
    };
    auto turn=[&](int axis,double theta){
        int a=(axis+1)%3,b=(axis+2)%3;
        const double c=std::cos(theta),s=std::sin(theta);
        for(auto& row:R){
            const double x=row[a],y=row[b];
            row[a]=c*x+s*y;
            row[b]=c*y-s*x;
        }
    };
    for(int j=0;j<6;++j){
        const auto& o=origin[j];
        shift(o[0],o[1],o[2]);
        if(o[3]!=0.)turn(0,o[3]);
        for(int k=0;k<3;++k)w[k]+=R[k][2]*dq[j];
        turn(2,q[j]);
    }
    shift(0,0,tool_mm);
    finite(out.p);finite(out.v);
    return out;
}

// A small joint angle can still move the TCP by several millimetres.
inline bool same_position(const Q& a,const Q& b){
    return length(sub(fk(a).p,fk(b).p))<=trackcfg::reference_mm;
}

// The reference controls entry only. Thereafter the gate checks the current
// pose and velocity, and bounds each step from the last accepted packet.
class Envelope {
public:
    Envelope(const Q& locked,const Q& actual){
        test1224::pose(locked);
        test1224::pose(actual);
        verify(test1224::closeQ(locked,actual,reference_deg),"tcp_reference_changed");
    }
    void check_feedback(const Q& q,const Q& dq)const{
        velocity(fk(q,dq).v);
    }
    V check_candidate(const Q& last,const Q& candidate,NS dt=period,double cap=speed_mm_s)const{
        const auto p=fk(candidate).p;
        const V d=sub(p,fk(last).p);
        step(d,dt,cap);
        return d;
    }
};

// State changes only after a successful vendor return. A rejected or incomplete
// transaction leaves the gate latched. There is no in-session reset.
class SendGate {
    const Envelope area_;
    Q last_;
    std::int64_t accepted_=0;
    NS done_=0;
    enum class Phase{ready,pending,fault};
    Phase phase_=Phase::ready;
public:
    SendGate(const Q& locked,const Q& actual):area_(locked,actual),last_(locked){}
    SendGate(const SendGate&)=delete;
    SendGate& operator=(const SendGate&)=delete;
    template<class Plan,class Frame,class Joint>
    void begin(std::int64_t i,const Plan& path,const Frame& s,const Joint& packet,
               const Q& previous,const V& displacement,const test1224::ClockCheck& clock,NS now,double cap){
        const auto prior=phase_; phase_=Phase::fault;
        verify(prior==Phase::ready&&i==accepted_&&i>=0,"tcp_sequence");
        verify(previous==last_ && path.q[i]==last_,"tcp_last_ack");
        verify(!s.pre&&!s.stat&&!s.post && s.a==s.b && s.b==clock.key &&
               s.frame>=clock.host && clock.host>0,"tcp_frame_mismatch");
#ifdef TRACKING
        clock.recent(now);
#else
        clock.fresh(now);
#endif
        Q actual{},rate{},wire{};
        std::copy_n(s.st.jointVal.jVal,6,actual.begin());
        std::copy_n(s.st.jointVel.jVel,6,rate.begin());
        std::copy_n(packet.jVal,6,wire.begin());
        verify(wire==s.cmd && path.branch(wire),"tcp_packet_mismatch");
        verify(i!=0 || wire==last_,"tcp_first_target");
#ifdef TRACKING
        // Controller records jointVel excursions on new samples. Recheck
        // numerical validity here, never use raw velocity to gate a command.
        (void)fk(actual,rate);
#else
        area_.check_feedback(actual,rate);
#endif
        // 同一份发令预算检查基座系位移与 SDK 报文独立回算值。
        // step() 同时使用 8 ms 和实际可用时间的较小值，不给迟到补额度。
        if(i)verify(done_>0 && now>done_,"tcp_send_clock");
        const NS dt=i?now-done_:period;
        area_.check_candidate(last_,wire,dt,cap);
#ifdef TRACKING
        if(i)step(sub(displacement,path.displacement[i]),dt,cap);
#else
        (void)displacement;
#endif
        phase_=Phase::pending;
    }
    void finish(int rc,NS sent,NS done,const Q& ack){
        const auto prior=phase_;phase_=Phase::fault;
        test1224::require_zero(rc,"rc_send","tcp_unconfirmed");
        verify(prior==Phase::pending && sent>done_ && done>=sent,"tcp_unconfirmed");
        last_=ack;done_=done;++accepted_;phase_=Phase::ready;
    }
};
} // namespace tcp_limits
