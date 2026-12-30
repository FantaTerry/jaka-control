#pragma once
#include "track_values.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <string>
namespace test1224 {
using NS=std::int64_t;
using Q=std::array<double,6>;
using Tick=std::array<unsigned long,3>;
constexpr double rad=0.017453292519943295;
constexpr int wrist=3;
constexpr NS ms=1000000, period=trackcfg::period_ms*ms, maxLate=trackcfg::late_us*1000LL;
#ifdef TRACKING
constexpr NS expiry=trackcfg::review_ms*ms;
#else
constexpr NS expiry=300000*ms;
#endif
static_assert(period==8000000 && maxLate==2000000);
constexpr int missing=-99999;
inline void verify(bool x, const char* why){ if(!x) throw std::runtime_error(why); }
// Preserve the value from the actual rejected sample, including intermediate
// reads and pre-servo checks. Formatting and I/O happen only after release.
struct FaultValue {
 const char* metric=nullptr;
 double actual=0,limit=0;
 const char* op="gt";
 int joint=0;
};
struct LimitError final : std::runtime_error {
 FaultValue value;
 LimitError(const char* reason,FaultValue v):std::runtime_error(reason),value(v){}
};
template<class T,class U> inline void at_most(T actual,U limit,const char* metric,const char* reason,int joint=0){
 if(!(actual<=limit))throw LimitError(reason,{metric,double(actual),double(limit),"gt",joint});
}
template<class T> inline void require_zero(T value,const char* metric,const char* reason){
 if(value)throw LimitError(reason,{metric,double(value),0,value>0?"gt":"lt"});
}
inline bool near(double a,double b,double tol){return std::isfinite(a)&&std::isfinite(b)&&std::abs(a-b)<=tol;}
inline bool closeQ(const Q& a,const Q& b,double tolDeg){
 for(int j=0;j<6;j++) if(!near(a[j],b[j],tolDeg*rad)) return false;
 return true;
}
#ifdef TRACKING
namespace arm_pose_limits = trackcfg;
#else
namespace arm_pose_limits {
constexpr double joint_margin_deg=2.,branch_deg=20.,rpy_cos_min=.25,status_vel_tol=1e-6;
}
#endif
inline void pose(const Q& q){
 for(double x:q) verify(std::isfinite(x)&&std::abs(x)<360*rad,"invalid_joint");
 // Absolute joint limits in the supplied jaka_s5_dual.urdf, in radians.
 // This software margin is not a certified stopping distance.
 constexpr Q lower{-6.28,-1.48,-3.05,-1.48,-6.28,-6.28};
 constexpr Q upper{ 6.28, 4.62, 3.05, 4.62, 6.28, 6.28};
 for(int j=0;j<6;++j){
  const double lo=lower[j]+arm_pose_limits::joint_margin_deg*rad,hi=upper[j]-arm_pose_limits::joint_margin_deg*rad;
  if(q[j]<=lo)throw LimitError("joint_travel",{"position_rad",q[j],lo,"le",j+1});
  if(q[j]>=hi)throw LimitError("joint_travel",{"position_rad",q[j],hi,"ge",j+1});
 }
 const double wrist_sin=std::abs(std::sin(q[4])),exclusion=std::sin(arm_pose_limits::branch_deg*rad);
 if(!(wrist_sin>exclusion))throw LimitError("J5_exclusion",{"abs_sin",wrist_sin,exclusion,"le",5});
}
struct ClockCheck{
 Tick key{}; NS host=0; std::uint64_t seen=0;
 // Monotonic host time, never the age of the last poll of an unchanged key.
 static constexpr NS timeout=trackcfg::feedback_timeout_ms*ms;
 // 柜端发出时间只看前进和异常跳变。主机的发令截止不用于判定反馈间隔。
 static bool valid_interval(NS dt,unsigned advance){
#ifdef TRACKING
  (void)advance;
  return dt>0 && dt<=timeout;
#else
  return std::abs(dt-NS(advance)*period)<=maxLate;
#endif
 }
 static void check_age(NS elapsed){
  if(elapsed>=timeout)throw LimitError("feedback_timeout",{"feedback_age_ms",elapsed/double(ms),timeout/double(ms),"ge"});
 }
 void recent(NS now)const{
  verify(seen>=3&&now>=host,"feedback_timeout");
  check_age(now-host);
 }
 bool accept(const Tick& x,NS now,bool streaming=false){
  verify(x[0]>0&&x[1]<1000000000UL&&x[2]<256,"bad_controller_time");
  if(seen){
   if(streaming)recent(now);
   else verify(now>=host&&now-host<=18*ms,"stale_feedback");
   if(x==key)return false;
   verify(x[0]>=key[0]&&x[0]-key[0]<=1,"controller_clock_discontinuity");
   NS dt=NS(x[0]-key[0])*1000000000LL+NS(x[1])-NS(key[1]);
   unsigned advance=(x[2]+256-key[2])%256;
   const unsigned bound=streaming?unsigned((timeout+period-1)/period):2U;
   verify(advance>0&&advance<=bound&&valid_interval(dt,advance),
          "timestamp_or_count_gap");
#ifdef TRACKING
   // The cache key is a cabinet timestamp plus a modulo-256 count. An
   // elapsed interval must identify that count unambiguously on the cabinet
   // grid. Never apply the host's dispatch deadline to a cabinet timestamp.
   if(streaming){
    const NS phase=std::abs(dt-NS(advance)*period);
    if(phase>=period/2)
     throw LimitError("timestamp_or_count_gap",{"cabinet_phase_error_ns",double(phase),period/2,"ge"});
   }
#endif
  }
  key=x;host=now;++seen;return true;
 }
 void fresh(NS now)const{verify(seen>=3&&now>=host&&now-host<=12*ms,"stale_or_no_feedback");}
 bool adjacent(const Tick& x,NS now){
  verify(seen>=3,"no_motion_clock_anchor");
  if(x==key){fresh(now);return false;}
  verify(x[2]<256&&(x[2]+256-key[2])%256==1,"motion_frame_gap");
  return accept(x,now);
 }
};
}
