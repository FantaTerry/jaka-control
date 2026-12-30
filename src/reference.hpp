#pragma once
#include "policy.hpp"
#include "tcp_limits.hpp"
namespace test1224 {
// Two pre-EDG samples. Current and actual are separate SDK calls in radians.
// Only a stable current value can supply the absolute target. Never fall back
// to a measured, archived or rounded value if qualification fails.
constexpr double lock_deg=tcp_limits::reference_deg;
#if defined(TRACKING) || defined(FEEDBACK_ONLY)
constexpr double edg_lock_deg=lock_deg;
constexpr NS lock_window=trackcfg::reference_window_ms*ms;
#else
constexpr double edg_lock_deg=.020;
constexpr NS lock_window=3000*ms;
#endif
struct PositionRead {
 NS actualLo=0,actualHi=0,jointLo=0,jointHi=0;
 int rcActual=missing,rcJoint=missing;
 Q actual{},joint{};
 void validate()const{
  verify(rcActual==0&&rcJoint==0,"position_rpc_failed");
  verify(actualLo>0&&actualLo<=actualHi&&actualHi<=jointLo&&jointLo<=jointHi,
         "position_rpc_order");
  pose(actual);pose(joint);
  verify(closeQ(actual,joint,lock_deg),"reference_actual_mismatch");
#if defined(TRACKING) || defined(FEEDBACK_ONLY)
  verify(tcp_limits::same_position(actual,joint),"reference_tcp_mismatch");
#endif
 }
};
struct Reference {
 std::array<PositionRead,2> reads{};
 bool qualified=false;
 void qualify(NS now,const Q* reviewed){
  qualified=false;
  const auto& a=reads[0];const auto& b=reads[1];
  a.validate();b.validate();
  verify(a.jointHi<=b.actualLo&&now>=b.jointHi&&now-a.actualLo<lock_window,"reference_window");
  verify(closeQ(a.actual,b.actual,lock_deg),"drift");
#if defined(TRACKING) || defined(FEEDBACK_ONLY)
  // Compare readings with a tolerance. Always lock the unmodified second target.
  verify(closeQ(a.joint,b.joint,lock_deg),"reference_changed");
  verify(tcp_limits::same_position(a.actual,b.actual)&&tcp_limits::same_position(a.joint,b.joint),"tcp_drift");
  if(reviewed){
   for(const auto* q:{&b.joint,&a.actual,&b.actual}){
    verify(closeQ(*reviewed,*q,lock_deg),"reference_changed_since_review");
    verify(tcp_limits::same_position(*reviewed,*q),"tcp_changed_since_review");
   }
  }
#else
  verify(a.joint==b.joint,"reference_changed");
  if(reviewed)verify(*reviewed==b.joint,"reference_changed_since_review");
#endif
  qualified=true;
 }
 const Q& locked()const{
  verify(qualified,"reference_unqualified");
  return reads[1].joint;
 }
 void fresh(NS now)const{
  verify(qualified&&now>=reads[1].jointHi&&now-reads[1].jointLo<lock_window,"reference_stale");
 }
 void checkEdg(const Q& q)const{
  pose(q);
  verify(closeQ(q,reads[1].actual,edg_lock_deg),"EDG_pose_mismatch");
  verify(closeQ(q,locked(),edg_lock_deg),"EDG_reference_mismatch");
#if defined(TRACKING) || defined(FEEDBACK_ONLY)
  verify(tcp_limits::same_position(q,reads[1].actual)&&tcp_limits::same_position(q,locked()),"EDG_tcp_mismatch");
#endif
 }
 void checkFirst(const Q& cmd,const Q& feedback,NS now)const{
  fresh(now);checkEdg(feedback);
  verify(cmd==locked(),"first_six_axis_target_mismatch");
 }
};
} // namespace test1224
