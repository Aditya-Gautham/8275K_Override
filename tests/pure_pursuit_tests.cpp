// Actual follower + fake clock/output, not a physical dynamics model.
#include <cassert>
#include <cstdio>
#include <functional>
#include <fstream>
#include <iterator>
#include <string>
#include "main.h"
#include "robot/motion_runner.hpp"
#include "robot/motion_chaining.hpp"
#include "robot/motion_results_view.hpp"
namespace fixture {
unsigned now=0,cancelAt=0,faultAt=0,writes=0,intercepts=0;
bool enabled=true,healthy=true,acquisitionFailure=false,cancelAfterAcquire=false,direct=false;
lemlib::Pose position{0,0,0}; float left=0,right=0,firstLeft=0,firstRight=0;
std::function<void()> onAcquire;
std::function<void(unsigned)> poseAt;
motiontest::MotionRequest captured;
motiontest::MotionRequest active;
motiontest::ChainHandoff handoff;
motiontest::Exit result=motiontest::Exit::Running;
void tick(unsigned ms) { now+=ms; if(cancelAt&&now>=cancelAt) enabled=false;
    if(faultAt&&now>=faultAt) healthy=false;
    if(poseAt) poseAt(now);
    if(!enabled||!healthy||handoff.expired(now))left=right=0;
}
void reset() { now=cancelAt=faultAt=writes=intercepts=0; enabled=healthy=true;
    acquisitionFailure=cancelAfterAcquire=direct=false; left=right=firstLeft=firstRight=0;
    position={0,0,0};onAcquire={};poseAt={};captured={};active={};handoff.clear();result=motiontest::Exit::Running; }
}
namespace motiontest {
bool directScriptCall(){return fixture::direct;}
void runScriptMotion(MotionRequest r){fixture::captured=r;++fixture::intercepts;}
bool allowed(){return fixture::enabled&&fixture::healthy;}
void finish(Exit e){fixture::result=prioritizeExit(fixture::result,e);}
void stopOutput(){fixture::left=fixture::right=0;fixture::handoff.clear();}
void finishMotionOutput(){
    if(allowed() && chainingExit(fixture::active,fixture::result))fixture::handoff.retain(fixture::now);
    else stopOutput();
}
bool writeOutput(float l,float r,float e,float h){
    if(!std::isfinite(l)||!std::isfinite(r)||!std::isfinite(e)||!std::isfinite(h)){finish(Exit::ExecutionFault);return false;}
    assert(allowed());assert(std::fabs(l)<=127.001f && std::fabs(r)<=127.001f);
    if(!fixture::writes){fixture::firstLeft=l;fixture::firstRight=r;}
    ++fixture::writes;fixture::handoff.clear();fixture::left=l;fixture::right=r;return true;
}
}
int main(int argc, char** argv){
    using namespace lemlib::pursuit; using motiontest::Exit;
    const std::string text="0, 0, 60\r\n0,12,50\r\n0,24,0\r\n0,24,0\r\n0,44,0\r\nendData\r\nmetadata ignored";
    const auto parsed=parse(text.data(),text.size()); assert(parsed.path && !parsed.error);
    const auto& path=*parsed.path;
    assert(path.stopIndex==2 && path.endpoint().y==24 && path.points.size()==5);
    const auto reverse=reversed(path);
    assert(reverse.path && reverse.path->valid() && reverse.path->stopIndex==path.stopIndex);
    assert(reverse.path->points.front().y==24 && reverse.path->points.front().speed==50);
    assert(reverse.path->endpoint().y==0 && reverse.path->points.back().y==-20);
    assert(path.points.front().y==0 && path.endpoint().y==24); // Source untouched.
    for(std::size_t i=0;i<=path.stopIndex;++i) {
        assert(reverse.path->points[i].x==path.points[path.stopIndex-i].x);
        assert(reverse.path->points[i].y==path.points[path.stopIndex-i].y);
    }
    for(float cap:{0.f,-1.f,float(NAN),float(INFINITY)}) assert(!reversed(path,cap).path);
    assert(!reversed(Path{}).path);
    Path oversized=path;oversized.points.assign(maxPoints,{0,1,30});
    oversized.points.front().y=0;oversized.points.back()={0,2,0};oversized.stopIndex=maxPoints-1;
    assert(oversized.valid() && !reversed(oversized).path);
    for(const std::string bad:{"","0,0,50\n0,24,0", "0,0,50\nendData", "0,0,0\n0,24,0\nendData",
         "0,0,50\n0,24,0\n5,30,10\nendData", "0,0,128\n0,24,0\nendData", "nan,0,50\n0,24,0\nendData",
         "0,0,50,2\n0,24,0\nendData", "0,0,-10\n0,24,0\nendData", "0,0,50junk\n0,24,0\nendData",
         "0,0,50\n0,0,0\nendData"}) assert(!parse(bad.data(),bad.size()).path);
    assert(!parse(nullptr,20).path);assert(!parse(text.data(),maxBytes+1).path);
    assert(intersection({0,0,0},{0,0,0},{0,0,0},10)==-1);
    assert(std::fabs(intersection({0,0,0},{0,20,0},{0,0,0},10)-.5f)<.001f);
    assert(intersection({20,0,0},{20,20,0},{0,0,0},10)==-1);
    for(float h:{0.f,float(M_PI_2),float(M_PI),float(3*M_PI_2)}) {
        assert(std::fabs(curvature({},h,{10*std::sin(h),10*std::cos(h),0}))<.001f);
    }
    assert(curvature({},0,{10,10,0})>0);assert(curvature({},0,{-10,10,0})<0);
    assert(curvature({},0,{0,0,0})==0);
    std::size_t segment=0;assert(std::fabs(lookahead(path,{},0,segment,10).y-10)<.001f);
    assert(closest(path,{0,44,0},0)==path.stopIndex);
    assert(closest(path,{0,0,0},1)==1); // No regression after progress.
    const auto f=wheelCommands(100,.1f,12,true),r=wheelCommands(100,.1f,12,false);
    assert(f.left>f.right && r.left==-f.right && r.right==-f.left && f.left<=127);
    const auto limited=wheelCommands(100,.1f,12,true,65);
    assert(std::fabs(limited.left-65)<.001f && std::fabs(limited.right/limited.left-f.right/f.left)<.001f);
    lemlib::Chassis chassis;
    for(bool forwards:{true,false}) {
        fixture::reset();fixture::position.theta=forwards?0:180;
        chassis.follow(path,10,30,forwards,false);
        assert(fixture::result==Exit::TimedOut && fixture::writes==3 && !chassis.locked);
        assert(std::fabs(fixture::firstLeft-fixture::firstRight)<.001f);
        assert(forwards?fixture::firstLeft>0:fixture::firstLeft<0);
        assert(fixture::left==0 && fixture::right==0);
    }
    // Named limits apply to each request, including reverse travel. The
    // speed floor goes through the original slew ramp and the stop stays zero.
    Path gentle=path;
    gentle.points[0].speed=5;
    const auto originalSlew=chassis.lateralSettings.slew;
    for(bool forwards:{true,false}) {
        fixture::reset();
        fixture::position.theta=forwards?0:180;
        chassis.lateralSettings.slew=0;
        chassis.follow(gentle,10,30,FollowOptions{.forwards=forwards,.maxSpeed=35,.minSpeed=25},false);
        assert(fixture::result==Exit::TimedOut && fixture::writes==3);
        assert(std::fabs(fixture::firstLeft-(forwards?25:-25))<.001f);
        assert(fixture::left==0 && fixture::right==0);
    }
    fixture::reset();chassis.lateralSettings.slew=7;
    chassis.follow(gentle,10,30,FollowOptions{.minSpeed=25},false);
    assert(std::fabs(fixture::firstLeft-7)<.001f);
    fixture::reset();chassis.lateralSettings.slew=0;
    chassis.follow(path,10,30,FollowOptions{.maxSpeed=35},false);
    assert(std::fabs(fixture::firstLeft-35)<.001f);
    chassis.lateralSettings.slew=originalSlew;
    fixture::reset();chassis.follow(path,10,30,FollowOptions{.maxSpeed=30,.minSpeed=31},false);
    assert(fixture::result==Exit::ExecutionFault && !fixture::writes && !chassis.locked);

    Path tail{{{0,0,30},{0,12,30},{0,20,25},{0,24,0},{0,44,0}},3};
    for(float minSpeed:{0.f,20.f}) {
        fixture::reset();
        fixture::poseAt=[](unsigned t){fixture::position.y=t>=20?24:20;};
        chassis.follow(tail,10,30,FollowOptions{.minSpeed=minSpeed,.earlyExitRange=4},false);
        assert(fixture::result==Exit::EarlyExit && !chassis.locked);
        assert(fixture::now==(minSpeed>0?10u:20u) && fixture::left==0 && fixture::right==0);
    }
    fixture::reset();
    fixture::position={3,20,0}; // In the path's final tail, but 5 in from the actual endpoint.
    chassis.follow(tail,10,30,FollowOptions{.minSpeed=20,.earlyExitRange=4},false);
    assert(fixture::result==Exit::TimedOut && fixture::writes);
    fixture::reset();
    const Path loop{{{0,0,30},{0,10,30},{10,10,30},{1,0,0}},3};
    chassis.follow(loop,10,30,FollowOptions{.minSpeed=20,.earlyExitRange=4},false);
    assert(fixture::result==Exit::TimedOut && fixture::writes); // Close from the start is not along-path progress.
    for(int fault=0;fault<5;++fault) {
        fixture::reset();
        if(fault==0)fixture::cancelAt=10;
        if(fault==1)fixture::faultAt=10;
        if(fault==2)fixture::acquisitionFailure=true;
        if(fault==3)fixture::cancelAfterAcquire=true;
        if(fault==4)fixture::position.x=NAN;
        chassis.follow(path,10,100,true,false);
        assert(!chassis.locked && fixture::left==0 && fixture::right==0);
        assert(fixture::result==(fault==1?Exit::SensorFault: fault==0||fault==3?Exit::Cancelled:Exit::ExecutionFault));
    }
    fixture::reset();fixture::poseAt=[](unsigned t){fixture::position.y=t>=20?24:12;};
    chassis.follow(path,10,100,true,false);assert(fixture::result==Exit::EarlyExit && !chassis.locked);
    // Characterize the current limitation, NOT an accuracy acceptance test:
    // nearest-terminal completion can succeed five inches BESIDE the endpoint.
    // Keep visible until the endpoint contract is deliberately redesigned.
    fixture::reset();fixture::position={5,24,0};
    chassis.follow(path,10,100,true,false);
    assert(fixture::result==Exit::EarlyExit && !fixture::writes);
    assert(std::hypot(fixture::position.x-path.endpoint().x,fixture::position.y-path.endpoint().y)==5);
    fixture::reset();chassis.follow(path,0,100,true,false);assert(fixture::result==Exit::ExecutionFault && !fixture::writes);
    fixture::reset();chassis.follow(path,10,100,true,true);assert(fixture::result==Exit::Cancelled && !fixture::writes);
    fixture::reset();chassis.follow(path,10,10,true,false);assert(fixture::writes==1); // Reusable after cancellation/fault.
    // Explicit successful path chaining retains output briefly; timeout/fault/
    // cancellation and an already-reached path never pass an old command along.
    for(int scenario=0;scenario<6;++scenario) {
        fixture::reset();fixture::active.kind=motiontest::Kind::Path;fixture::active.chainToNext=true;
        if(scenario==0)fixture::poseAt=[](unsigned t){fixture::position.y=t>=20?24:12;};
        if(scenario==1)fixture::cancelAt=10;
        if(scenario==2)fixture::faultAt=10;
        if(scenario==3)fixture::acquisitionFailure=true;
        if(scenario==4){fixture::position.y=24;fixture::left=30;fixture::right=-30;}
        chassis.follow(path,10,30,true,false);
        assert(!chassis.locked);
        if(scenario==0) {
            assert(fixture::result==Exit::EarlyExit && fixture::left>0 && fixture::right>0);
            fixture::tick(49);assert(fixture::left>0);
            fixture::tick(1);assert(fixture::left==0 && fixture::right==0);
        } else assert(fixture::left==0 && fixture::right==0);
    }
    // Ideal differential-drive kinematics: exercise the real controller along a
    // quarter circle both forwards and backwards. Not a load/friction model.
    Path arc;
    for(int i=0;i<=45;++i) {
        const float angle=i*float(M_PI_2)/45;
        arc.points.push_back({24*(1-std::cos(angle)),24*std::sin(angle),i==45?0.f:45.f});
    }
    arc.stopIndex=45;arc.points.push_back({44,24,0});
    for(bool forwards:{true,false}) {
        fixture::reset();fixture::position.theta=forwards?0:180;
        fixture::poseAt=[&](unsigned) {
            const float velocity=.3f*(fixture::left+fixture::right)/2;
            const float yaw=.3f*(fixture::left-fixture::right)/chassis.drivetrain.trackWidth;
            const float heading=fixture::position.theta*float(M_PI)/180;
            fixture::position.x+=velocity*.01f*std::sin(heading+yaw*.005f);
            fixture::position.y+=velocity*.01f*std::cos(heading+yaw*.005f);
            fixture::position.theta+=yaw*.01f*180/float(M_PI);
        };
        chassis.follow(arc,8,10000,forwards,false);
        assert(fixture::result==Exit::EarlyExit && !chassis.locked && fixture::left==0 && fixture::right==0);
        const float error=std::hypot(fixture::position.x-24,fixture::position.y-24);
        assert(error<2);
        std::printf("Ideal quarter-circle %s endpoint error: %.3f in, %u ms\n",forwards?"forward":"reverse",error,fixture::now);
    }
    std::string huge;for(std::size_t i=0;i<maxPoints+1;++i)huge+="0,0,60\n";
    huge+="0,24,0\nendData";assert(!parse(huge.data(),huge.size()).path);
    // Supplied Jerry #74 split assets, through the real follower with the same
    // ideal motor-to-velocity model. This checks intent, not wall clearance.
    for(int file=1;file<argc;++file) {
        std::ifstream input(argv[file]);assert(input.good());
        std::string bytes((std::istreambuf_iterator<char>(input)),{});
        auto loaded=parse(bytes.data(),bytes.size());assert(loaded.path);
        const bool forwards=file==1;const auto start=loaded.path->points.front();
        fixture::reset();fixture::position={start.x,start.y,forwards?90.f:180.f};
        fixture::poseAt=[&](unsigned) {
            const float velocity=.3f*(fixture::left+fixture::right)/2;
            const float yaw=.3f*(fixture::left-fixture::right)/chassis.drivetrain.trackWidth;
            const float heading=fixture::position.theta*float(M_PI)/180;
            fixture::position.x+=velocity*.01f*std::sin(heading+yaw*.005f);
            fixture::position.y+=velocity*.01f*std::cos(heading+yaw*.005f);
            fixture::position.theta+=yaw*.01f*180/float(M_PI);
        };
        chassis.follow(*loaded.path,forwards?10:6,forwards?3000:4000,forwards,false);
        const auto end=loaded.path->endpoint();
        const float error=std::hypot(fixture::position.x-end.x,fixture::position.y-end.y);
        assert(fixture::result==Exit::EarlyExit && !chassis.locked && error<3);
        assert(fixture::left==0 && fixture::right==0);
        std::printf("Jerry 74 %s ideal endpoint error %.3f in, nose %.2f deg, %u ms\n",
                    forwards?"forward":"reverse",error,fixture::position.theta,fixture::now);
    }
    // The named options submit an owned copy through the same worker; direction
    // and point order are independent. Invalid transforms stop an incoming handoff.
    for(bool forwards:{true,false}) {
        fixture::reset();fixture::direct=true;
        std::string data=text;asset file{reinterpret_cast<uint8_t*>(data.data()),data.size()};
        chassis.follow(file,10,500,FollowOptions{
            .forwards=forwards,.reverseOrder=true,.maxSpeed=85,.minSpeed=20,.earlyExitRange=3
        });
        assert(fixture::intercepts==1 && !fixture::writes && motiontest::validRequest(fixture::captured));
        assert(fixture::captured.forwards==forwards && fixture::captured.target.y==0);
        assert(fixture::captured.maxSpeed==85 && fixture::captured.minSpeed==20 && fixture::captured.earlyExitRange==3);
        assert(fixture::captured.path->points.front().y==24);
        data.clear();assert(fixture::captured.path->valid());
    }
    fixture::reset();fixture::direct=true;fixture::left=fixture::right=30;
    asset ordered{reinterpret_cast<uint8_t*>(const_cast<char*>(text.data())),text.size()};
    chassis.follow(ordered,10,500,FollowOptions{.reverseOrder=true,.reverseDeceleration=0});
    assert(!fixture::captured.path && fixture::left==0 && fixture::right==0);
    fixture::reset();chassis.follow(ordered,10,500,FollowOptions{.reverseOrder=true});
    assert(!fixture::intercepts && !fixture::writes); // Options cannot start driver motion either.
    fixture::reset();fixture::direct=true;asset invalid{nullptr,0};
    chassis.follow(invalid,10,100);assert(!motiontest::validRequest(fixture::captured) && !fixture::writes);
    fixture::reset();{
        std::string temporary=text;asset file{reinterpret_cast<uint8_t*>(temporary.data()),temporary.size()};
        chassis.follow(file,10,500,true);assert(!fixture::intercepts && !fixture::writes); // No driver/startup launch.
        fixture::direct=true;chassis.follow(file,10,500,false);assert(fixture::intercepts==1);
    }
    assert(fixture::captured.path && fixture::captured.target.y==24 && !fixture::captured.forwards);
    assert(motiontest::validRequest(fixture::captured)); // Owns data after temporary asset is gone.
    fixture::captured.chainToNext=true;assert(motiontest::validRequest(fixture::captured));
    fixture::captured.lookaheadIn=NAN;assert(!motiontest::validRequest(fixture::captured));
    fixture::captured.lookaheadIn=10;fixture::captured.path.reset();assert(!motiontest::validRequest(fixture::captured));
    motiontest::MotionResult row;row.request.kind=motiontest::Kind::Path;row.exit=Exit::EarlyExit;
    const auto display=motion_results_view::format(row);
    assert(std::string(display.motion)=="PATH" && std::string(display.status)=="GOOD");
    std::puts("Pure pursuit parser, geometry, forward/reverse, owned payload, stops, reuse and results PASS");
}
