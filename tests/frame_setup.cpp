// Offline only. No SDK, login, EDG or device operations.
#ifndef CONTRACT_TEST
#error Use the offline tests/stub headers
#endif
#include "site.hpp"

int main() {
    using namespace site;
    static_assert(arm_fk::mount_spacing_mm==223. && Arm::user_y_mm==111.5);
    for(Side side:{Side::Left,Side::Right}) {
        Arm a(side);
        const bool right=side==Side::Right;
        const double pi=3.141592653589793;
        CartesianPose user{{0,111.5,0},right?Rpy{}:Rpy{pi,pi,0}};
        CartesianPose tool{{0,0,180},{0,0,right?2.356194490192345:0.7853981633974483}};
        auto rejected=[&](CartesianPose u,CartesianPose t) {
            try{a.check_frames(u,t);}
            catch(const runtime_error& e){return string(e.what())=="frame_setup";}
            return false;
        };
        CartesianPose old=user;old.tran.y=95;
        a.check_frames(user,tool);
        check_payload({2,{0,0,50}});
        auto invalid_payload=[](const PayLoad& payload){
            try{check_payload(payload);}
            catch(const runtime_error& e){return string(e.what())=="payload";}
            return false;
        };
        const double unknown=numeric_limits<double>::quiet_NaN();
        auto limit_user=user,limit_tool=tool;
        limit_user.tran.x=limit_tool.tran.x=trackcfg::frame_mm;
        a.check_frames(limit_user,limit_tool);
        limit_user.tran.x=nextafter(trackcfg::frame_mm,INFINITY);
        verify(rejected(limit_user,tool),"user_frame_outside");
        limit_tool.tran.x=nextafter(trackcfg::frame_mm,INFINITY);
        verify(rejected(user,limit_tool),"tool_frame_outside");
        for(double bad:{unknown,numeric_limits<double>::infinity(),-numeric_limits<double>::infinity()}){
            limit_tool=tool;
            limit_tool.rpy.rz=bad;
            verify(rejected(user,limit_tool),"missing_yaw");
            limit_user=user;
            limit_user.tran.y=bad;
            verify(rejected(limit_user,tool),"missing_user_position");
            limit_tool=tool;
            limit_tool.tran.z=bad;
            verify(rejected(user,limit_tool),"missing_tool_position");
            verify(invalid_payload({bad,{0,0,50}}),"missing_mass");
            verify(invalid_payload({2,{0,bad,50}}),"missing_centroid");
        }
        check_payload({2,{trackcfg::centroid_mm,0,50}});
        verify(invalid_payload({2,{nextafter(trackcfg::centroid_mm,INFINITY),0,50}}),"bad_payload_accepted");
        // A single stationary readback for regression only. Never an execution start.
        const Q sample=right
            ? Q{-2.075826156564759,1.0482492824006655,-1.9407333203140822,3.0915662857281014,.9781390161590303,-2.8852083913611395}
            : Q{-1.0489243681007632,2.1778374075918743,1.9407242131752978,.030539421632642182,-1.026037937032629,2.8974890806620905};
        const auto pose=force_edg::forward(sample,side);
        verify(near(pose.xyz_mm[1],right?-184.67958105:124.91166607,1.e-6),"mount_y");
        auto start_error=[&](const Q& q)->string {
            try{check_start(q,side);return {};}
            catch(const runtime_error& e){return e.what();}
        };
        verify(start_error(sample).empty(),"unexpected_start_rejection");
        Q invalid=sample;invalid[4]=0;
        verify(start_error(invalid)=="J5_exclusion","lost_wrist_gate");
        invalid=sample;invalid[2]*=-1;
        verify(start_error(invalid)=="arm_branch","lost_branch_gate");
#ifdef FEEDBACK_ONLY
        verify(rejected(old,tool)&&a.frame_detail.find("user[1]")!=string::npos&&
               a.frame_detail.find("delta_mm=(0,-16.5,0)")!=string::npos,"wrong_user_y");
        auto changed=tool;changed.rpy.rz+=.9*trackcfg::frame_rad;
        a.check_frames(user,changed);
        changed.rpy.rz+=.2*trackcfg::frame_rad;
        verify(rejected(user,changed)&&a.frame_detail.find(right?"tool[1]":"tool[2]")!=string::npos&&
               a.frame_detail.find("user[1]")==string::npos,"wrong_tool_yaw");
        user.tran.x=1.1*trackcfg::frame_mm;
        verify(rejected(user,changed)&&a.frame_detail.find(" | ")!=string::npos,"both_frames");
#else
        verify(rejected(old,tool),"old_frame_accepted");
#endif
        cout<<"PASS offline "<<binaryName<<" "<<names[a.id]<<" frame_setup\n";
    }
}
