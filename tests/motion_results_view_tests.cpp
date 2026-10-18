#include "robot/motion_results_view.hpp"
#include <cassert>
#include <cstring>
#include <iostream>
using namespace motiontest;
using motion_results_view::format;
int main(int argc,char**) {
    MotionResult r;r.request.target={-6.75f,-60,145};
    auto row=format(r);assert(!std::strcmp(row.motion,"MOVE")&&!std::strcmp(row.target,"(-6.75, -60)"));
    assert(!std::strcmp(row.status,"--"));
    r.request.kind=Kind::Turn;row=format(r);assert(!std::strcmp(row.target,"145 deg"));
    r.request.target.heading=-30;assert(!std::strcmp(format(r).target,"-30 deg"));
    r.request.aimAtPoint=true;r.request.target={20,-2,233};r.request.aimForwards=false;
    assert(!std::strcmp(format(r).target,"back to (20, -2)"));
    r.request.aimForwards=true;assert(!std::strcmp(format(r).target,"to (20, -2)"));
    r.request.aimAtPoint=false;
    r.request.kind=Kind::Swing;
    for(int side=0;side<2;++side) {r.request.lockedSide=side;assert(!std::strcmp(format(r).target,side?"RIGHT":"LEFT"));}
    for(auto e:{Exit::SmallSettle,Exit::LargeSettle,Exit::EarlyExit}) {
        r.exit=e;row=format(r);assert(!std::strcmp(row.status,"GOOD")&&row.tone==motion_results_view::Tone::Good);
    }
    r.exit=Exit::TimedOut;assert(!std::strcmp(format(r).status,"TIMEOUT"));
    for(auto e:{Exit::SensorFault,Exit::ExecutionFault,Exit::Cancelled,Exit::Skipped}) {
        r.exit=e;assert(!std::strcmp(format(r).status,"FAULT"));assert(r.exit==e);
    }
    r.exit=Exit::Running;assert(!std::strcmp(format(r).status,"RUN"));
    r.request.kind=Kind::Pose;r.request.target={NAN,0,0};assert(!std::strcmp(format(r).target,"(?, 0)"));
    assert(motion_results_view::rowY+7*motion_results_view::rowHeight+14<213);
    motion_results_view::Pagination pages;
    pages.sync(1,24,true,0);assert(pages.page()==0&&pages.pages()==3);
    pages.move(1);assert(pages.page()==1); // rows 9-16
    pages.sync(1,24,true,0);assert(pages.page()==1); // not overridden by active-row following
    pages.move(1);assert(pages.page()==2);pages.move(1);assert(pages.page()==2);
    pages.sync(1,24,false,-1);assert(pages.page()==2); // retained after completion/disable
    pages.move(-1);assert(pages.page()==1);pages.move(-1);pages.move(-1);assert(pages.page()==0);
    pages.sync(2,24,true,8);assert(pages.page()==1); // new run restores following
    pages.sync(2,24,true,16);assert(pages.page()==2);
    pages.sync(3,0,false,-1);pages.move(1);assert(pages.page()==0&&pages.pages()==1);
    pages.sync(4,9,false,-1);assert(pages.pages()==2);
    pages.sync(5,64,false,-1);assert(pages.pages()==8);pages.move(20);assert(pages.page()==7);
    if(argc==1) {std::cout<<"compact results formatter passed\n";return 0;}
    // Synthetic examples only, not results from a robot run.
    const Kind kinds[]{Kind::Point,Kind::Turn,Kind::Point,Kind::Point,Kind::Turn,Kind::Point,Kind::Swing,Kind::Swing,
                       Kind::Swing,Kind::Point,Kind::Turn,Kind::Point,Kind::Point,Kind::Turn,Kind::Point,Kind::Swing};
    const Pose targets[]{{-6.75f,-60,0},{0,0,145},{-18.5f,-51.5f,0},{-8,-48,0},
                         {0,0,290},{13.5f,-58.5f,0},{0,0,180},{0,0,-50},
                         {0,0,270},{12,-60,0},{0,0,225},{21.5f,-48.5f,0},
                         {8,-48,0},{0,0,70},{-13.5f,-58.5f,0},{0,0,180}};
    const Exit exits[]{Exit::SmallSettle,Exit::EarlyExit,Exit::TimedOut,Exit::SmallSettle,
                       Exit::ExecutionFault,Exit::SmallSettle,Exit::EarlyExit,Exit::EarlyExit,
                       Exit::SmallSettle,Exit::SmallSettle,Exit::TimedOut,Exit::SmallSettle,
                       Exit::EarlyExit,Exit::SmallSettle,Exit::SmallSettle,Exit::Running};
    std::cout<<motion_results_view::numberX<<'|'<<motion_results_view::motionX<<'|'
             <<motion_results_view::targetX<<'|'<<motion_results_view::statusX<<'|'
             <<motion_results_view::rowY<<'|'<<motion_results_view::rowHeight<<'\n';
    for(int i=0;i<16;++i) {
        r={};r.request.kind=kinds[i];r.request.target=targets[i];r.request.lockedSide=(i==8||i==15)?1:0;r.exit=exits[i];
        row=format(r);std::cout<<i+1<<'|'<<row.motion<<'|'<<row.target<<'|'<<row.status<<'|'<<int(row.tone)<<'\n';
    }
}
