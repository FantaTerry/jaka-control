// 数学预检。仅对已知路径逐点检查，不造反馈、控制柜、心跳或操作员。
#include "path_check.hpp"
#include <iostream>
#include <iomanip>

namespace {
using namespace tracking;
void check(const Plan& p) {
    const auto home=origin(p.q,p.mask);
    const char* side=p.mask==1?" side=left":p.mask==2?" side=right":"";
    std::cout<<std::setprecision(12)<<"base_link origin mm";
    for(int j=0;j<2;++j)if(p.uses(j))for(auto x:home[j])std::cout<<" "<<x;
    std::cout<<"\n";
    // 手柄未来的目标未知。HOLD 保持起点。两者均不制造参考行程。
    if(p.hand||p.hold()){
        std::cout<<p.kind<<side<<" origin_only SDK=0\n";
        return;
    }
    const auto result=check_path(p,p.q,p.mask,NoBarrier{});
    const auto& arms=result.arms;
    const auto& goal=result.goal;
    const auto values=[&](double AxisCheck::*field){
        if(arms[0])std::cout<<(*arms[0]).*field;
        if(p.mask==3)std::cout<<",";
        if(arms[1])std::cout<<(*arms[1]).*field;
    };
    std::cout<<p.kind<<side<<" path peak_mm=";
    values(&AxisCheck::peak);
    std::cout<<" end_delta_mm="<<carry::separation(goal.goal,home,p.mask);
    const double yaw=arms[p.uses(0)?0:1]->peak_yaw;
    if(yaw>0) {
        std::cout<<" peak_yaw_deg="<<yaw/rad<<" end_yaw_deg="<<goal.yaw_rad/rad<<" peak_joint_deg_s=";
        values(&AxisCheck::peak_joint_rate);
    }
    std::cout<<" SDK=0\n";
}
}
int main(){
    try{check(tracking::Plan(std::cin));return 0;}
    catch(const std::exception& e){std::cerr<<e.what()<<"\n";return 2;}
}
