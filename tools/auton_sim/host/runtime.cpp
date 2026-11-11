#include "runtime.hpp"
#include "docking.hpp"
#include "subsystems/cascade_config.hpp"
#include "robot/drive_bringup_config.hpp"
#include "robot/motion_chaining.hpp"
#include <iomanip>
#include <iostream>
#include <sstream>

lemlib::Chassis chassis;
sim::Claw manualClaw;
sim::Toggles togglePistons;
sim::DistanceOdom distanceOdom;
namespace sim {
unsigned now=0, limit=120000;
int line=0, motionLine=0, motionId=0;
lemlib::Pose pose{0,0,0}; // Controller's odometry estimate.
lemlib::Pose physicalPose{0,0,0}; // Host ground truth; never reset mid-run.
DockingStop dock;
double left=0,right=0, driveScale=1, upRate=24, downRate=24, responseMs=80, velocityLeft=0,velocityRight=0;
double height=cascade_bringup::bottomHeightIn, targetHeight=height;
bool executingMotion=false;
bool chainNext=false, sequenceMode=false;
motiontest::MotionRequest activeRequest;
motiontest::ChainHandoff handoff;
motiontest::Exit exit=motiontest::Exit::Running;
cascade_home::Controller lift(cascade_bringup::autonomousHeightConfig);
int liftLine=0;
bool liftPending=false;

std::string quote(const std::string& s) {
    std::ostringstream o; o << '"';
    for(unsigned char c:s) { if(c=='"'||c=='\\') o << '\\' << c; else if(c=='\n') o << "\\n"; else if(c>=32) o << c; }
    o << '"'; return o.str();
}
void mark(int sourceLine) { line=sourceLine; }
void event(const char* type,const std::string& text,const char* state) {
    std::cout << "{\"record\":\"event\",\"t\":" << now << ",\"line\":" << line
              << ",\"type\":" << quote(type) << ",\"text\":" << quote(text) << ",\"state\":" << quote(state) << "}\n";
}
void frame() {
    std::cout << "{\"record\":\"frame\",\"t\":"<<now<<",\"x\":"<<physicalPose.x<<",\"y\":"<<physicalPose.y
      <<",\"heading\":"<<physicalPose.theta<<",\"odomX\":"<<pose.x<<",\"odomY\":"<<pose.y<<",\"odomHeading\":"<<pose.theta
      <<",\"docked\":"<<(dock.contact?"true":"false")
      <<",\"height\":"<<height<<",\"targetHeight\":"<<targetHeight
      <<",\"liftMv\":"<<lift.state().commandMv<<",\"liftState\":"<<quote(cascade_home::phaseName(lift.state().phase))
      <<",\"clawClosed\":"<<(manualClaw.closed?"true":"false")<<",\"togglesDown\":"<<(togglePistons.deployed?"true":"false")
      <<",\"left\":"<<left<<",\"right\":"<<right<<",\"motion\":"<<motionId<<",\"line\":"<<(executingMotion?motionLine:line)<<"}\n";
}
cascade_estimation::CascadeState feedback() {
    cascade_estimation::CascadeState s; s.heightIn=height; s.heightValid=s.referenceValid=s.externalConnected=true; s.timestampMs=now; return s;
}
void advance(unsigned ms) {
    while(ms) {
        if(handoff.expired(now)) {left=right=0;handoff.clear();}
        unsigned dt=std::min(5u-now%5,ms); // Land on clock grid even after e.g. delay(33).
        if(now+dt>limit) throw std::runtime_error("Simulation duration limit reached; remaining route not executed");
        double speed=M_PI*drive_bringup::wheelDiameterIn*drive_bringup::wheelRpm/60*driveScale;
        // Provisional first-order motor response, not a friction/load model.
        // Instantaneous velocity makes derivative feedback unrealistically violent.
        double blend=responseMs<=0?1:1-std::exp(-double(dt)/responseMs);
        velocityLeft+=(left/127*speed-velocityLeft)*blend;
        velocityRight+=(right/127*speed-velocityRight)*blend;
        double vl=velocityLeft, vr=velocityRight;
        double distance=(vl+vr)*.5*dt/1000;
        double dh=(vl-vr)/drive_bringup::trackWidthIn*dt/1000;
        double chord=std::abs(dh)<1e-8 ? distance : distance*2*std::sin(dh/2)/dh;
        const auto physicalBefore=physicalPose;
        const bool wasDocked=dock.contact;
        for(auto* p:{&pose,&physicalPose}) {
            double mid=p->theta*M_PI/180+dh/2;
            p->x+=chord*std::sin(mid);p->y+=chord*std::cos(mid);p->theta+=dh*180/M_PI;
        }
        const auto unconstrained=physicalPose;
        dock.constrain(physicalBefore,physicalPose);
        // Ideal tracking pods measure actual constrained travel, not motor spin
        // against the stop. Preserve any pre-existing odometry error until an
        // explicit source setPose() corrects it; never reseed on contact.
        const double dx=physicalPose.x-unconstrained.x,dy=physicalPose.y-unconstrained.y;
        const double yaw=(pose.theta-physicalPose.theta)*M_PI/180;
        pose.x+=dx*std::cos(yaw)+dy*std::sin(yaw);
        pose.y+=-dx*std::sin(yaw)+dy*std::cos(yaw);
        const auto before=lift.state();
        height+=before.commandMv/12000.0*(before.commandMv>=0?upRate:downRate)*dt/1000;
        now+=dt; ms-=dt;
        if(dock.contact!=wasDocked) {
            const int saved=line; if(executingMotion)line=motionLine;
            event("dock",dock.contact?"Contact with assumed guided matchloader stop":"Departed matchloader stop",
                  dock.contact?"CONTACT":"DEPARTED"); line=saved;
        }
        if(now%10==0) {
            lift.update(now,true,false,liftPending,feedback()); liftPending=false;
            if(before.active() && !lift.state().active()) {
                int saved=line; line=liftLine; event("lift-end","Cascade request ended",cascade_home::phaseName(lift.state().phase)); line=saved;
            }
        }
        frame();
    }
}
void setPose(float x,float y,float h) {
    if(!std::isfinite(x)||!std::isfinite(y)||!std::isfinite(h)) throw std::runtime_error("Nonfinite start pose");
    pose={x,y,h};
    if(now==0) {
        dock.contact=false;
        physicalPose=pose;event("pose","Seed starting robot and odometry pose");
    } else {
        if(dock.enabled && std::abs(x-dock.x)<.01 && std::abs(y-dock.y)<.01 && !dock.contact)
            event("warning","Matchloader pose reset without docking contact; physical position was NOT snapped to the reset","NO_CONTACT");
        event("pose-reset","Reset controller odometry to ("+std::to_string(x)+", "+std::to_string(y)+", "+std::to_string(h)+"); physical robot position unchanged","ODOM_ONLY");
    }
    frame();
}
void delay(unsigned ms) { event("delay",std::to_string(ms)+" ms wait"); advance(ms); }
// Preserve every call, including repeated commands and open/close at the same
// timestamp. The object simulator consumes these events, not just frame edges.
void Claw::open() {closed=false;event("claw","Open / release","OPEN");frame();}
void Claw::close() {closed=true;event("claw","Close / attempt grasp","CLOSED");frame();}
void Toggles::raise() { deployed=false;event("toggles","Raised","UP"); }
void Toggles::deploy() { deployed=true;event("toggles","Deployed at autonomous entry","DOWN"); }
[[noreturn]] void unsupported(const char* name) { event("unsupported",name,"ERROR"); throw std::runtime_error(name); }
void initialize(double scale,double up,double down,unsigned maxMs,double response,bool dockingEnabled,double dockX,double dockY) {
    driveScale=scale; upRate=up; downRate=down; limit=maxMs;responseMs=response;
    dock.enabled=dockingEnabled;dock.x=dockX;dock.y=dockY;
    chassis.drivetrain.horizontalDrift=drive_bringup::horizontalDrift;
    std::cout<<std::fixed<<std::setprecision(5);
    std::cout<<"{\"record\":\"config\",\"trackWidthIn\":"<<drive_bringup::trackWidthIn
       <<",\"wheelDiameterIn\":"<<drive_bringup::wheelDiameterIn<<",\"wheelRpm\":"<<drive_bringup::wheelRpm
       <<",\"bottomHeightIn\":"<<cascade_bringup::bottomHeightIn<<",\"liftToleranceIn\":"<<cascade_bringup::autonomousHeightConfig.toleranceIn
       <<",\"driveSpeedScale\":"<<scale<<",\"driveResponseMs\":"<<response<<",\"liftUpIps\":"<<up<<",\"liftDownIps\":"<<down
       <<",\"dockingEnabled\":"<<(dock.enabled?"true":"false")<<",\"dockX\":"<<dock.x<<",\"dockY\":"<<dock.y
       <<",\"dockHalfWidthIn\":"<<DockingStop::halfWidthIn<<",\"dockHeadingToleranceDeg\":"<<DockingStop::headingToleranceDeg
       <<",\"initialClawClosed\":true}\n";
    // Startup claw is closed in the current firmware; entry deploys G before route.
    togglePistons.deploy();frame();
}
void finishRun() {
    left=right=0; event("route-end","Auton function returned; 2 s of settling playback follows");
    // Firmware sampler remains alive after route return; do not falsely cancel lift.
    auto old=limit; limit=now+2000; advance(2000); limit=old;
}
}
namespace cascade_bringup {
static bool start(double target,unsigned timeout,int overrideMv,int minMv,int maxMv) {
    if(!std::isfinite(target)||timeout==0||timeout>10000||overrideMv<0||overrideMv>12000||minMv<0||minMv>maxMv||maxMv>12000) {
        sim::event("warning","Cascade request REJECTED (invalid); existing request retained","REJECTED"); return false;
    }
    if(sim::liftPending||sim::lift.state().active())
        sim::event("lift-replace","Previous cascade target replaced by latest height command","REPLACED");
    auto c=autonomousHeightConfig; c.targetHeightIn=target; c.timeoutMs=timeout; if(overrideMv>0)c.raiseMv=overrideMv;
    c.minVoltageMv=minMv;c.maxVoltageMv=maxMv;
    sim::targetHeight=target;sim::lift=cascade_home::Controller(c); sim::liftPending=true;sim::liftLine=sim::line;
    sim::event("lift-start","Height target "+std::to_string(target)+" in","RUNNING"); return true;
}
bool startMoveToHeight(double h,uint32_t t,int mv) {return start(h,t,mv,0,12000);}
bool startMoveToHeight(double h,uint32_t t,HeightMoveOptions o) {
    if(!std::isfinite(o.minVoltage)||!std::isfinite(o.maxVoltage)||o.minVoltage<0||o.minVoltage>o.maxVoltage||o.maxVoltage>12) {
        sim::event("warning","Invalid per-move cascade voltage limits","REJECTED");return false;
    }
    return start(h,t,0,std::lround(o.minVoltage*1000),std::lround(o.maxVoltage*1000));
}
bool startRaiseFullSpeed(double h,uint32_t t) {return startMoveToHeight(h,t,12000);}
void stop() {sim::liftPending=false;sim::lift.cancel();sim::event("lift-stop","Stop cascade request","CANCELLED");}
bool heightMotionHealthy() {return sim::liftPending||sim::lift.state().active()||sim::lift.state().phase==cascade_home::Phase::Completed;}
bool waitForHeight() {while(sim::liftPending||sim::lift.state().active())sim::advance(10);return sim::lift.state().phase==cascade_home::Phase::Completed;}
bool moveToHeight(double h,uint32_t t,HeightMoveOptions o) {return startMoveToHeight(h,t,o)&&waitForHeight();}
Diagnostics status() { Diagnostics d;d.encoder=sim::feedback();d.autonomousHeight=sim::lift.state();d.autonomousTargetIn=sim::targetHeight;return d; }
}
namespace motiontest {
bool directScriptCall() {return !sim::executingMotion;}
bool allowed() {return true;}
bool stopped() {return sim::left==0&&sim::right==0;}
void chainNextMotion() {if(directScriptCall()&&!sim::sequenceMode)sim::chainNext=true;}
void finish(Exit reason) {sim::exit=prioritizeExit(sim::exit,reason);}
void stopOutput() {sim::left=sim::right=0;sim::handoff.clear();}
void finishMotionOutput() {
    if(sim::executingMotion&&!sim::sequenceMode&&chainingExit(sim::activeRequest,sim::exit))sim::handoff.retain(sim::now);
    else stopOutput();
}
bool writeOutput(float l,float r,float e,float h) {
    if(!std::isfinite(l)||!std::isfinite(r)||!std::isfinite(e)||!std::isfinite(h)) {finish(Exit::ExecutionFault);stopOutput();return false;}
    sim::handoff.clear();sim::left=std::clamp(l,-127.f,127.f);sim::right=std::clamp(r,-127.f,127.f);return true;
}
MotionResult runMotion(const MotionRequest& r) {
    if(sim::executingMotion) throw std::runtime_error("Nested blocking motion in callback is unsupported");
    MotionResult result;result.request=r; result.start={sim::pose.x,sim::pose.y,sim::pose.theta};result.startMs=sim::now;
    sim::motionLine=sim::line;sim::executingMotion=true;sim::exit=Exit::Running;++sim::motionId;
    sim::activeRequest=r;
    bool completed=false;
    auto done=onExit([&completed]{sim::executingMotion=false;clearHook();if(!completed)stopOutput();});
    sim::event("motion-start",kindName(r.kind),"RUNNING");
    auto direction=r.direction==1?lemlib::AngularDirection::CW_CLOCKWISE:r.direction==2?lemlib::AngularDirection::CCW_COUNTERCLOCKWISE:lemlib::AngularDirection::AUTO;
    if(!validRequest(r)) finish(Exit::ExecutionFault);
    else if(r.kind==Kind::Point) chassis.moveToPoint(r.target.x,r.target.y,r.timeoutMs,{.forwards=r.forwards,.maxSpeed=r.maxSpeed,.minSpeed=r.minSpeed,.earlyExitRange=r.earlyExitRange,.pidSelector=r.pidSelector,.clampDistance=r.clampDistance,.chasePoint=r.chasePoint,.lockedHeading=r.holdHeading?std::optional<float>(r.target.heading):std::nullopt},false);
    else if(r.kind==Kind::Pose) chassis.moveToPose(r.target.x,r.target.y,r.target.heading,r.timeoutMs,{.forwards=r.forwards,.horizontalDrift=r.horizontalDrift,.lead=r.lead,.maxSpeed=r.maxSpeed,.minSpeed=r.minSpeed,.earlyExitRange=r.earlyExitRange,.pidSelector=r.pidSelector},false);
    else if(r.kind==Kind::Swing) chassis.swingToHeading(r.target.heading,r.lockedSide==0?lemlib::DriveSide::LEFT:lemlib::DriveSide::RIGHT,r.timeoutMs,{.direction=direction,.maxSpeed=r.maxSpeed,.minSpeed=r.minSpeed,.earlyExitRange=r.earlyExitRange},false);
    else chassis.turnToHeading(r.target.heading,r.timeoutMs,{.direction=direction,.maxSpeed=r.maxSpeed,.minSpeed=r.minSpeed,.earlyExitRange=r.earlyExitRange,.pidSelector=r.pidSelector,.aimAtPoint=r.aimAtPoint,.aimX=r.target.x,.aimY=r.target.y,.aimForwards=r.aimForwards},false);
    finishMotionOutput();
    result.exit=sim::exit;result.end={sim::pose.x,sim::pose.y,sim::pose.theta};result.elapsedMs=sim::now-result.startMs;
    sim::line=sim::motionLine;
    sim::event("motion-end",kindName(r.kind),exitName(result.exit));
    std::cout<<"{\"record\":\"motion\",\"id\":"<<sim::motionId<<",\"line\":"<<sim::motionLine
      <<",\"kind\":"<<sim::quote(kindName(r.kind))<<",\"start\":"<<result.startMs<<",\"end\":"<<sim::now
      <<",\"exit\":"<<sim::quote(exitName(result.exit))<<",\"target\":["<<r.target.x<<","<<r.target.y<<","<<r.target.heading
      <<"],\"forwards\":"<<(r.forwards?"true":"false")<<",\"lockedSide\":"<<r.lockedSide<<",\"pidSelector\":"<<r.pidSelector
      <<",\"maxSpeed\":"<<r.maxSpeed<<",\"minSpeed\":"<<r.minSpeed<<",\"timeoutMs\":"<<r.timeoutMs<<"}\n";
    sim::frame();completed=true;return result;
}
void runScriptMotion(MotionRequest r) {r.chainToNext=sim::chainNext;sim::chainNext=false;runMotion(r);}
bool runSequence(const char*,Pose seed,const MotionRequest* requests,int count,TimeoutPolicy policy) {
    const bool previous=sim::sequenceMode;sim::sequenceMode=true;
    auto restore=onExit([previous]{sim::sequenceMode=previous;});
    chassis.setPose(seed.x,seed.y,seed.heading);
    for(int i=0;i<count;++i) {auto r=runMotion(requests[i]);if(!validExit(r.exit)&&policy==TimeoutPolicy::Abort)return false;if(r.exit==Exit::TimedOut)sim::advance(500);}
    return true;
}
}
