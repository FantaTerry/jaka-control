// The only C++ adaptation for ordinary (non-EDG) arm calls.
// All units and vendor return codes pass through. The handle is JAKAZuRobot*.
// Python owns login/logout. The PGI code uses the same handle.
#include <JAKAZuRobot.h>
#include "policy.hpp"
#include <algorithm>
#include <cmath>

namespace {
using Robot = JAKAZuRobot;
constexpr int exception_rc = -90001;
template<class F> int call(void *ptr, F f) noexcept {
    if (!ptr) return -90002;
    try { return f(*static_cast<Robot*>(ptr)); }
    catch (...) { return exception_rc; }
}
void pack(const CartesianPose& t, double *p) {
    p[0]=t.tran.x; p[1]=t.tran.y; p[2]=t.tran.z;
    p[3]=t.rpy.rx; p[4]=t.rpy.ry; p[5]=t.rpy.rz;
}
CartesianPose unpack(const double *p) {
    CartesianPose t{};
    t.tran.x=p[0]; t.tran.y=p[1]; t.tran.z=p[2];
    t.rpy.rx=p[3]; t.rpy.ry=p[4]; t.rpy.rz=p[5];
    return t;
}
JointValue joint(const double *q) {
    JointValue j{}; std::copy_n(q,6,j.jVal); return j;
}
}

extern "C" {
void *s5_new() noexcept { try { return new Robot(); } catch (...) { return nullptr; } }
void s5_free(void *p) noexcept { delete static_cast<Robot*>(p); }
int s5_login(void *p,const char *ip) { return call(p,[&](Robot& r){return r.login_in(ip);}); }
int s5_logout(void *p) { return call(p,[](Robot& r){return r.login_out();}); }
int s5_version(void *p,char *s) { return call(p,[&](Robot& r){return r.get_sdk_version(s);}); }
int s5_mode(void *p,int *sim) { return call(p,[&](Robot& r){return r.get_sim_enable(sim,0);}); }
int s5_status(void *p,int *out) {
    return call(p,[&](Robot& r) {
        RobotStatus s{};
        const int rc=r.get_robot_status(&s);
        if (rc) return rc;
        const int values[] = {s.is_socket_connect,s.powered_on,s.enabled,s.inpos,s.errcode,
            s.emergency_stop,s.protective_stop,int(s.on_soft_limit),s.drag_status,
            int(s.current_tool_id),int(s.current_user_id),
            s.torq_sensor_monitor_data.status,s.torq_sensor_monitor_data.errcode};
        std::copy_n(values,13,out);
        return 0;
    });
}
int s5_joints(void *p,double *out) {
    return call(p,[&](Robot& r) {
        JointValue j{}; const int rc=r.get_actual_joint_position(&j);
        if (!rc) std::copy_n(j.jVal,6,out);
        return rc;
    });
}
int s5_tcp(void *p,double *out) {
    return call(p,[&](Robot& r) {
        CartesianPose t{}; const int rc=r.get_tcp_position(&t);
        if (!rc) pack(t,out);
        return rc;
    });
}
int s5_frame(void *p,int tool,int id,double *out) {
    return call(p,[&](Robot& r) {
        CartesianPose t{};
        const int rc=tool?r.get_tool_data(id,&t):r.get_user_frame_data(id,&t);
        if (!rc) pack(t,out);
        return rc;
    });
}
int s5_payload(void *p,double *out) {
    return call(p,[&](Robot& r) {
        PayLoad l{}; const int rc=r.get_payload(&l);
        if (!rc) {
            out[0]=l.mass; out[1]=l.centroid.x; out[2]=l.centroid.y; out[3]=l.centroid.z;
        }
        return rc;
    });
}
int s5_sensor(void *p,int *out) {
    return call(p,[&](Robot& r) {
        const int rc=r.get_torque_sensor_mode(out);
        return rc ? rc : r.get_torque_ref_point(out+1);
    });
}
int s5_sensor_on(void *p) { return call(p,[](Robot& r){return r.set_torque_sensor_mode(1);}); }
int s5_wrench(void *p,int type,double *out,int *status) {
    return call(p,[&](Robot& r) {
        TorqSensorData f{}; f.status=f.errorCode=-1;
        const int rc=r.get_torque_sensor_data(type,&f);
        if (rc) return rc;
        status[0]=f.status; status[1]=f.errorCode;
        auto& v=f.data;
        out[0]=v.fx; out[1]=v.fy; out[2]=v.fz;
        out[3]=v.tx; out[4]=v.ty; out[5]=v.tz;
        return 0;
    });
}
int s5_fk(void *p,const double *q,double *out) {
    return call(p,[&](Robot& r) {
        CartesianPose t{}; const auto j=joint(q);
        const int rc=r.kine_forward(&j,&t);
        if (!rc) pack(t,out);
        return rc;
    });
}
int s5_ik(void *p,const double *seed,const double *pose,double *out) {
    return call(p,[&](Robot& r) {
        const auto j=joint(seed); const auto t=unpack(pose); JointValue sol{};
        const int rc=r.kine_inverse(&j,&t,&sol);
        if (!rc) std::copy_n(sol.jVal,6,out);
        return rc;
    });
}
int s5_power_on(void *p) { return call(p,[](Robot& r){return r.power_on();}); }
int s5_enable(void *p) { return call(p,[](Robot& r){return r.enable_robot();}); }
int s5_disable(void *p) { return call(p,[](Robot& r){return r.disable_robot();}); }
int s5_power_off(void *p) { return call(p,[](Robot& r){return r.power_off();}); }
int s5_abort(void *p) { return call(p,[](Robot& r){return r.motion_abort();}); }
int s5_idle(void *p,int *out) {
    return call(p,[&](Robot& r) {
        BOOL servo=-1, ft=-1; ProgramState prog=PROGRAM_PAUSED;
        MotionStatus m{}; char file[256]{'?'};
        m.queue=m.active_queue=m.queue_full=m.paused=m.isOnLimit=m.isInEstop=m.isInCollision=-1;
        int rc=r.is_in_servomove(&servo,0);
        if (!rc) rc=r.get_program_state(&prog);
        if (!rc) rc=r.get_loaded_program(file,255);
        if (!rc) rc=r.get_ft_ctrl_mode(&ft);
        if (!rc) rc=r.get_motion_status(&m);
        if (rc) return rc;
        *out=((servo?1:0) | (prog!=PROGRAM_IDLE?2:0) | (file[0]?4:0) | (ft?8:0)
            | (m.inpos!=1?16:0) | ((m.queue || m.active_queue || m.queue_full)?32:0)
            | (m.paused?64:0) | (m.isOnLimit?128:0) | (m.isInEstop?256:0) | (m.isInCollision?512:0));
        return 0;
    });
}
// One bounded INCREMENT, with five zero increments. Never turn a stale read into a six-axis setpoint.
// ABI v2: evidence[0] is the last stage, evidence[1] records entry into joint_move.
// SDK return codes, including exceptions, do not establish whether a write was attempted.
int s5_step_v2(void *p,int axis,double delta,const double *reviewed,int *evidence) {
    if (!evidence) return -90002;
    evidence[0]=evidence[1]=0;
    return call(p,[&](Robot& r) {
        using namespace test1224;
        if (!reviewed || axis<0 || axis>=6 || !std::isfinite(delta) || std::abs(delta)>.5*rad ||
            std::abs(delta)<.05*rad) return -90003;
        JointValue actual{},current{},inc{};
        RobotStatus s{};
        evidence[0]=1;
        int sim=-1,rc=r.get_sim_enable(&sim,0);
        if (rc) return rc;
        if (sim!=0) return -90007;
        evidence[0]=2;
        int busy=-1;
        rc=s5_idle(p,&busy);
        if (rc) return rc;
        if (busy) return -90004;
        evidence[0]=3;
        if ((rc=r.get_actual_joint_position(&actual))) return rc;
        evidence[0]=4;
        if ((rc=r.get_joint_position(&current))) return rc;
        evidence[0]=5;
        if ((rc=r.get_robot_status(&s))) return rc;
        evidence[0]=6;
        if (s.enabled!=1 || s.powered_on!=1 || s.is_socket_connect!=1 || s.inpos!=1 ||
            s.emergency_stop || s.protective_stop || s.drag_status || s.on_soft_limit || s.errcode)
            return -90004;
        Q start{};
        for (int i=0;i<6;++i) {
            start[i]=actual.jVal[i];
            if (!near(start[i],reviewed[i],.015*rad) || !near(start[i],current.jVal[i],.015*rad) ||
                !near(start[i],s.joint_position[i],.015*rad) ||
                !near(s.robot_monitor_data.jointMonitorData[i].instVel,0,1e-6)) return -90005;
        }
        Q end=start;
        inc.jVal[axis]=delta;
        end[axis]+=delta;
        try { pose(start); pose(end); } catch(...) { return -90006; }
        evidence[0]=7;
        evidence[1]=1;
        return r.joint_move(&inc,MoveMode::INCR,FALSE,.5*rad,1.0*rad);
    });
}
}
