    // Both cabinets use positive Y for user 1. The signed mounts live in arm_fk.
    static constexpr double user_y_mm=arm_fk::half_spacing_mm;
    string frame_detail;
    void check_frames(const CartesianPose& u,const CartesianPose& t) {
        frame_detail.clear();
        auto matches=[&](const char* label,int index,const CartesianPose& p,V xyz,V attitude) {
            const auto dp=sub(pos(p),xyz),da=angles(rpy(p),attitude);
            if(frame_matches(dp,da))return true;
            ostringstream line;
            line<<setprecision(17)<<names[id]<<" frame_setup "<<label<<"["<<index<<"]";
            auto triple=[&](const char* key,V v) {
                line<<" "<<key<<"=("<<v[0]<<","<<v[1]<<","<<v[2]<<")";
            };
            triple("actual_mm",pos(p));triple("expected_mm",xyz);triple("delta_mm",dp);
            triple("actual_rad",rpy(p));triple("expected_rad",attitude);triple("delta_rad",da);
            if(!frame_detail.empty())frame_detail+=" | ";
            frame_detail+=line.str();
            return false;
        };
        const bool user_ok=matches("user",1,u,{0,user_y_mm,0},id?V{}:V{180*rad,180*rad,0});
        const bool tool_ok=matches("tool",id?1:2,t,{0,0,180},{0,0,(id?135:45)*rad});
        verify(user_ok&&tool_ok,"frame_setup");
    }
