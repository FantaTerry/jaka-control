#pragma once
#include "arm_fk.hpp"
#include "xyz.hpp"
#include "wrench_rotation.hpp"

namespace force_edg {
using namespace test1224;
using tcp_limits::V;
using tcp_limits::sub;
using tcp_limits::length;
using xyz::scaled;
using xyz::add;
using replay::user_force;
using Pose = arm_fk::Pose;

inline bool branch_ok(const Q& q,Side side) {
    return side==Side::Left ? q[2]>arm_pose_limits::branch_deg*rad && q[4]<-arm_pose_limits::branch_deg*rad :
           side==Side::Right && q[2]<-arm_pose_limits::branch_deg*rad && q[4]>arm_pose_limits::branch_deg*rad;
}

inline Pose forward(const Q& q,Side side) {
    pose(q);
    verify(branch_ok(q,side),"arm_branch");
    const auto p=arm_fk::measure(q,side);
    tcp_limits::finite(p.xyz_mm);
    tcp_limits::finite(p.rpy);
    verify(std::abs(std::cos(p.rpy[1]))>arm_pose_limits::rpy_cos_min,"rpy_singularity");
    return p;
}

// Physical rotation error, independent of wrap and equivalent Euler encodings.
inline bool orientation_matches(V current,V attitude,double tolerance) {
    // Squared Frobenius distance of two rotations is 8 sin²(theta/2).
    // Compare the bases directly so equivalent RPY encodings are accepted.
    double distance2=0;
    for(int i=0;i<3;++i){
        V axis{};axis[i]=1;
        const V d=sub(user_force(axis,current),user_force(axis,attitude));
        distance2+=xyz::dot(d,d);
    }
    const double limit=std::sin(tolerance/2);
    return distance2<=8*limit*limit;
}

inline V angles(V a, V b) {
    V d=sub(a,b);
    for(double& x:d)x=std::remainder(x,360*rad);
    return d;
}

// Translation is relative to the live locked TCP. Absolute URDF and cabinet
// positions have different origins. Their axes are checked before enrollment.
class LocalIK {
    const Side side_;
    const Pose home_;
    // 解算器内部收敛精度，与真实 TCP 跟踪误差、停稳判定无关。
    static constexpr double position_eps_mm=1e-7, angle_eps_rad=1e-9;
    // Scale radian errors to a comparable length for pivoting.
    static Q difference(const Pose& to,const Pose& from) {
        V p=sub(to.xyz_mm,from.xyz_mm),a=scaled(angles(to.rpy,from.rpy),180.);
        return {p[0],p[1],p[2],a[0],a[1],a[2]};
    }
    using Matrix=std::array<Q,6>;
    static Q solve(Matrix A, Q b) {
        for(int i=0;i<6;++i) {
            int pivot=i;
            for(int j=i+1;j<6;++j)
                if(std::abs(A[j][i])>std::abs(A[pivot][i]))pivot=j;
            std::swap(A[i],A[pivot]);std::swap(b[i],b[pivot]);
            verify(std::abs(A[i][i])>1.0,"ik_singular");
            for(int j=i+1;j<6;++j) {
                const double w=A[j][i]/A[i][i];
                for(int k=i+1;k<6;++k)A[j][k]-=w*A[i][k];
                b[j]-=w*b[i];
            }
        }
        for(int j=5;j>=0;--j) {
            for(int k=j+1;k<6;++k)b[j]-=A[j][k]*b[k];
            b[j]/=A[j][j];
            verify(near(b[j],0,2*rad),"ik_iteration_jump");
        }
        return b;
    }
public:
    explicit LocalIK(const Q& origin,Side side):side_(side),home_(forward(origin,side)) {}
    // R = Rz(yaw) Ry(pitch) Rx(roll)。绕 base_link 的 Z 左乘，不旋转 TCP 位置。
    static V yawed(V home_rpy,double yaw_rad) {
        verify(std::isfinite(yaw_rad),"invalid_yaw");
        home_rpy[2]=std::remainder(home_rpy[2]+yaw_rad,360*rad);
        return home_rpy;
    }
    V displacement(const Q& q)const {return sub(forward(q,side_).xyz_mm,home_.xyz_mm);}
    V checked_displacement(const Q& q,const V& requested,double yaw_rad=0)const {
        const Pose p=forward(q,side_);
        const V actual=sub(p.xyz_mm,home_.xyz_mm);
        // 反算相对位移会再次减去起点，保留原有浮点运算余量。
        verify(length(sub(actual,requested))<=1.1*position_eps_mm,"candidate_offset");
        verify(length(angles(yawed(home_.rpy,yaw_rad),p.rpy))<=angle_eps_rad,"candidate_orientation");
        return actual;
    }
    Q target(const V& offset, Q seed,double yaw_rad=0)const {
        tcp_limits::finite(offset);
        const Q previous=seed;
        const Pose goal{add(home_.xyz_mm,offset),yawed(home_.rpy,yaw_rad)};
        for(int n=0;n<=4;++n) {
            verify(closeQ(previous,seed,2.),"ik_branch_jump");
            const auto p=forward(seed,side_);
            if(length(sub(goal.xyz_mm,p.xyz_mm))<=position_eps_mm &&
               length(angles(goal.rpy,p.rpy))<=angle_eps_rad)return seed;
            if(n==4)break;
            Matrix J{};
            constexpr double h=1e-6;
            for(int j=0;j<6;++j) {
                Q a=seed,b=seed;
                a[j]+=h;b[j]-=h;
                const auto d=difference(forward(a,side_),forward(b,side_));
                for(int k=0;k<6;++k)J[k][j]=d[k]/(2*h);
            }
            const Q dq=solve(J,difference(goal,p));
            for(int j=0;j<6;++j)seed[j]+=dq[j];
        }
        throw std::runtime_error("ik_residual");
    }
};
} // namespace force_edg
