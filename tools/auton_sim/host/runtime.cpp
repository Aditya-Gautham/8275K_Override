#include "runtime.hpp"
#include "docking.hpp"
#include "async_motion.hpp"
#include "collision_bridge.hpp"
#include "subsystems/cascade_config.hpp"
#include "robot/drive_bringup_config.hpp"
#include "robot/motion_chaining.hpp"
#include <iomanip>
#include <iostream>
#include <sstream>

lemlib::Chassis chassis;
sim::Claw manualClaw;
sim::Superstructure superstructure;
sim::Claw& sim::Superstructure::claw() { return manualClaw; }
sim::Toggles togglePistons;
sim::DistanceOdom distanceOdom;
namespace sim {
unsigned now=0, limit=120000;
int line=0, motionLine=0, motionId=0;
lemlib::Pose pose{0,0,0}; // Controller's odometry estimate.
lemlib::Pose physicalPose{0,0,0}; // Host ground truth; never reset mid-run.
DockingStop dock;
CollisionBridge collision;
static double startDx=0, startDy=0;
void enableCollisionPhysics(double dx,double dy) {
    startDx=dx; startDy=dy; collision.enable();
}
double left=0,right=0, driveScale=1, responseMs=80, velocityLeft=0,velocityRight=0;
double upRate=0, downRate=0, liftVelocity=0; // initialize() takes the 12 V rates from the run settings.
constexpr double riseTauMs=108, fallTauMs=40;
double height=cascade_bringup::bottomHeightIn, targetHeight=height;
bool executingMotion=false;
bool scriptAsync=false;
AsyncMotion motionWorker;
bool chainNext=false, sequenceMode=false;
motiontest::MotionRequest activeRequest;
motiontest::ChainHandoff handoff;
motiontest::Exit exit=motiontest::Exit::Running;
cascade_home::Controller lift(cascade_bringup::autonomousHeightConfig);
// Use the firmware controller with the host's approximate powered lift response.
cascade_home::PidController scoringLift(cascade_bringup::scoringLowerConfig);
cascade_home::SwitchReturnController switchLift(cascade_bringup::switchReturnConfig);
enum class LiftMode { Height, ScoringDescent, SwitchReturn };
LiftMode liftMode=LiftMode::Height;
unsigned liftEpoch=0;
cascade_bringup::ReleaseStatus release=cascade_bringup::ReleaseStatus::None;
double releaseHeight=0;
int liftLine=0;
bool liftPending=false;
cascade_home::State liftState() {
    if(liftMode==LiftMode::SwitchReturn)return switchLift.state();
    return liftMode==LiftMode::ScoringDescent?scoringLift.state():lift.state();
}
cascade_home::BottomContact bottomContact() {
    // Ideal switch at the calibrated physical stop; no contact bounce or flex.
    return height<=cascade_bringup::bottomHeightIn?cascade_home::BottomContact::Pressed
                                                :cascade_home::BottomContact::Open;
}
void finishRelease(cascade_bringup::ReleaseStatus state) {
    if(release!=cascade_bringup::ReleaseStatus::Pending)return;
    release=state;
    const int saved=line;line=liftLine;
    event("lift-release","Height-triggered claw command (ideal simulated height)",
          cascade_bringup::releaseStatusName(state));
    line=saved;
}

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
      <<",\"liftMv\":"<<liftState().commandMv<<",\"liftState\":"<<quote(cascade_home::phaseName(liftState().phase))
      <<",\"clawRelease\":"<<quote(cascade_bringup::releaseStatusName(release))
      <<",\"clawClosed\":"<<(manualClaw.closed?"true":"false")<<",\"togglesDown\":"<<(togglePistons.deployed?"true":"false")
      <<",\"left\":"<<left<<",\"right\":"<<right<<",\"motion\":"<<motionId<<",\"line\":"<<(executingMotion?motionLine:line)<<"}\n";
}
cascade_estimation::CascadeState feedback() {
    cascade_estimation::CascadeState s; s.heightIn=height; s.heightValid=s.referenceValid=s.externalConnected=true; s.timestampMs=now; return s;
}
// Ruler-calibrated P6 fit, see docs/cascade-motion-model.md. Scale the whole
// 6/8/12 V curve when a user changes a 12 V rate. Below 6 V is extrapolated.
void advanceLift(int mv, unsigned dt) {
    if (!mv) { liftVelocity=0; return; } // Ideal HOLD; no free fall after stop.
    const bool up=mv>0;
    const double volts=std::abs(mv)/1000.0;
    const double at6=up?18.9:45.0, at8=up?32.9:60.1, at12=up?47.3:75.9;
    const double speed=volts<=6 ? at6*volts/6 :
                       volts<=8 ? std::lerp(at6,at8,(volts-6)/2) :
                                  std::lerp(at8,at12,(volts-8)/4);
    const double target=speed/at12*(up?upRate:-downRate);
    const double tau=up?riseTauMs:fallTauMs;
    // Integrate the exponential exactly even when a script splits a 5 ms tick.
    const double dv=(target-liftVelocity)*(-std::expm1(-double(dt)/tau));
    height+=(target*dt-dv*tau)/1000;
    liftVelocity+=dv;
    // Model the hard stop only for switch homing. Keep the archived
    // height/scoring preview's existing below-reference behavior intact.
    if(!up && liftMode==LiftMode::SwitchReturn && bottomContact()==cascade_home::BottomContact::Pressed) {
        height=cascade_bringup::bottomHeightIn;
        liftVelocity=0;
    }
}
void advance(unsigned ms) {
    if(AsyncMotion::onWorker()) {motionWorker.sleep(now,ms);return;}
    while(ms) {
        if(handoff.expired(now)) {left=right=0;handoff.clear();}
        unsigned dt=std::min(5u-now%5,ms); // Land on clock grid even after e.g. delay(33).
        dt=motionWorker.nextStep(now,dt);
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
        if(collision.enabled) {
            const double mid=physicalBefore.theta*M_PI/180+dh/2;
            const auto resolved=collision.step(now,dt,physicalBefore.x,physicalBefore.y,physicalBefore.theta,
                chord*std::sin(mid),chord*std::cos(mid),dh*180/M_PI,executingMotion?motionLine:line,motionId);
            // Ideal pods/IMU observe constrained motion. Preserve any previous
            // estimate-frame offset; setPose never teleports the physical body.
            const double dx=resolved.x-physicalBefore.x,dy=resolved.y-physicalBefore.y;
            const double yaw=(pose.theta-physicalBefore.theta)*M_PI/180;
            pose.x+=dx*std::cos(yaw)+dy*std::sin(yaw);
            pose.y+=-dx*std::sin(yaw)+dy*std::cos(yaw);
            pose.theta+=resolved.heading-physicalBefore.theta;
            physicalPose={float(resolved.x),float(resolved.y),float(resolved.heading)};
        } else {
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
        }
        const auto before=liftState();
        advanceLift(before.commandMv,dt);
        now+=dt; ms-=dt;
        if(dock.contact!=wasDocked) {
            const int saved=line; if(executingMotion)line=motionLine;
            event("dock",dock.contact?"Contact with assumed guided matchloader stop":"Departed matchloader stop",
                  dock.contact?"CONTACT":"DEPARTED"); line=saved;
        }
        if(now%10==0) {
            const bool requested=liftPending;
            if(liftMode==LiftMode::SwitchReturn) switchLift.update(now,true,false,requested,feedback(),bottomContact());
            else if(liftMode==LiftMode::ScoringDescent) scoringLift.update(now,true,false,requested,feedback());
            else lift.update(now,true,false,requested,feedback());
            liftPending=false;
            if(liftMode==LiftMode::ScoringDescent && release==cascade_bringup::ReleaseStatus::Pending) {
                const auto phase=liftState().phase;
                if(phase==cascade_home::Phase::TimedOut)finishRelease(cascade_bringup::ReleaseStatus::TimedOut);
                else if(phase==cascade_home::Phase::SensorFault)finishRelease(cascade_bringup::ReleaseStatus::SensorFault);
                else if(height<releaseHeight) {
                    finishRelease(cascade_bringup::ReleaseStatus::OpenCommanded);
                    const int saved=line;line=liftLine;manualClaw.open();line=saved;
                } else if(!liftState().active())finishRelease(cascade_bringup::ReleaseStatus::NotReached);
            }
            if((before.active() || requested) && !liftState().active()) {
                int saved=line; line=liftLine; event("lift-end","Cascade request ended",cascade_home::phaseName(liftState().phase)); line=saved;
            }
        }
        const int routeLine=line;
        if(motionWorker.active())line=motionLine;
        motionWorker.tick(now);
        line=routeLine;
        frame();
    }
}
void setPose(float x,float y,float h) {
    if(!std::isfinite(x)||!std::isfinite(y)||!std::isfinite(h)) throw std::runtime_error("Nonfinite start pose");
    pose={x,y,h};
    if(now==0) {
        // Optional placement fit affects only the seed, never route targets or odometry resets.
        pose.x+=startDx; pose.y+=startDy;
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
void Claw::open() {finishRelease(cascade_bringup::ReleaseStatus::Superseded);closed=false;event("claw","Open / release","OPEN");frame();}
void Claw::close() {finishRelease(cascade_bringup::ReleaseStatus::Superseded);closed=true;event("claw","Close / attempt grasp","CLOSED");frame();}
void Toggles::raise() { deployed=false;event("toggles","Raised","UP"); }
void Toggles::deploy() { deployed=true;event("toggles","Deployed at autonomous entry","DOWN"); }
[[noreturn]] void unsupported(const char* name) { event("unsupported",name,"ERROR"); throw std::runtime_error(name); }
void initialize(double scale,double up,double down,unsigned maxMs,double response,bool dockingEnabled,double dockX,double dockY) {
    driveScale=scale; upRate=up; downRate=down; liftVelocity=0; limit=maxMs;responseMs=response;
    dock.enabled=dockingEnabled&&!collision.enabled;dock.x=dockX;dock.y=dockY;
    chassis.drivetrain.horizontalDrift=drive_bringup::horizontalDrift;
    chassis.drivetrain.trackWidth=drive_bringup::trackWidthIn;
    std::cout<<std::fixed<<std::setprecision(5);
    std::cout<<"{\"record\":\"config\",\"trackWidthIn\":"<<drive_bringup::trackWidthIn
       <<",\"wheelDiameterIn\":"<<drive_bringup::wheelDiameterIn<<",\"wheelRpm\":"<<drive_bringup::wheelRpm
       <<",\"bottomHeightIn\":"<<cascade_bringup::bottomHeightIn<<",\"liftToleranceIn\":"<<cascade_bringup::autonomousHeightConfig.toleranceIn
       <<",\"driveSpeedScale\":"<<scale<<",\"driveResponseMs\":"<<response<<",\"liftUpIps\":"<<up<<",\"liftDownIps\":"<<down
       <<",\"liftRiseTauMs\":"<<riseTauMs<<",\"liftFallTauMs\":"<<fallTauMs
       <<",\"dockingEnabled\":"<<(dock.enabled?"true":"false")<<",\"dockX\":"<<dock.x<<",\"dockY\":"<<dock.y
       <<",\"dockHalfWidthIn\":"<<DockingStop::halfWidthIn<<",\"dockHeadingToleranceDeg\":"<<DockingStop::headingToleranceDeg
       <<",\"initialClawClosed\":true}\n";
    // Startup claw is closed in the current firmware; entry deploys G before route.
    togglePistons.deploy();frame();
}
void finishRun() {
    motiontest::waitForScriptMotions(); // The last async move outlives its route call, not the run.
    // The opt-in release must not fire after its route ends. Firmware also
    // cancels a pending/running switch return when the route ends.
    if(liftMode==LiftMode::ScoringDescent ||
       (liftMode==LiftMode::SwitchReturn && (liftPending || liftState().active())))
        cascade_bringup::stop();
    left=right=0; event("route-end","Auton function returned; 2 s of settling playback follows");
    // Preserve archived height-preview settling behavior.
    auto old=limit; limit=now+2000; advance(2000); limit=old;
}
void cancelMotion() { motionWorker.cancel(); }
}
namespace cascade_bringup {
static bool start(double target,unsigned timeout,int minMv,int maxMv) {
    if(!std::isfinite(target)||timeout==0||timeout>10000||minMv<0||minMv>maxMv||maxMv>12000) {
        sim::event("warning","Cascade request REJECTED (invalid); existing request retained","REJECTED"); return false;
    }
    if(sim::liftPending||sim::liftState().active())
        sim::event("lift-replace","Previous cascade target replaced by latest height command","REPLACED");
    sim::finishRelease(ReleaseStatus::Superseded);
    ++sim::liftEpoch;sim::liftMode=sim::LiftMode::Height;
    sim::scoringLift.cancel();sim::switchLift.cancel();sim::release=ReleaseStatus::None;
    auto c=autonomousHeightConfig; c.targetHeightIn=target; c.timeoutMs=timeout;
    c.minVoltageMv=minMv;c.maxVoltageMv=maxMv;
    sim::targetHeight=target;sim::lift=cascade_home::Controller(c); sim::liftPending=true;sim::liftLine=sim::line;
    sim::event("lift-start","Height target "+std::to_string(target)+" in","RUNNING"); return true;
}
bool moveToHeight(double h,uint32_t t,HeightMoveOptions o) {
    if(!std::isfinite(o.minVoltage)||!std::isfinite(o.maxVoltage)||o.minVoltage<0||o.minVoltage>o.maxVoltage||o.maxVoltage>12) {
        sim::event("warning","Invalid per-move cascade voltage limits","REJECTED");return false;
    }
    return start(h,t,std::lround(o.minVoltage*1000),std::lround(o.maxVoltage*1000));
}
bool returnToBottom(uint32_t timeout) {
    if(timeout==0||timeout>10000) {
        sim::event("warning","Invalid switch-return timeout; existing request retained","REJECTED");
        return false;
    }
    if(sim::liftPending||sim::liftState().active())
        sim::event("lift-replace","Previous cascade target replaced by switch return","REPLACED");
    sim::finishRelease(ReleaseStatus::Superseded);
    ++sim::liftEpoch;sim::lift.cancel();sim::scoringLift.cancel();
    sim::liftMode=sim::LiftMode::SwitchReturn;
    auto config=switchReturnConfig;config.timeoutMs=timeout;
    sim::switchLift=cascade_home::SwitchReturnController(config);
    sim::targetHeight=config.bottomIn;sim::release=ReleaseStatus::None;
    sim::liftPending=true;sim::liftLine=sim::line;
    sim::event("lift-start","Return to bottom (simulated switch)","RUNNING");
    return true;
}
bool startLowerToBottom(uint32_t timeout,LowerToBottomOptions options) {
    float threshold=static_cast<float>(options.openClawBelowIn);
    if(double(threshold)>options.openClawBelowIn)threshold=std::nextafter(threshold,-INFINITY);
    if(timeout==0||timeout>10000||!std::isfinite(options.openClawBelowIn)||!std::isfinite(threshold)||
       threshold<=scoringLowerConfig.targetHeightIn+scoringLowerConfig.toleranceIn) {
        sim::event("warning","Invalid height-release request; existing request retained","REJECTED");return false;
    }
    sim::finishRelease(ReleaseStatus::Superseded);
    if(sim::liftPending||sim::liftState().active())
        sim::event("lift-replace","Previous cascade target replaced by scoring descent","REPLACED");
    ++sim::liftEpoch;sim::lift.cancel();sim::switchLift.cancel();sim::liftMode=sim::LiftMode::ScoringDescent;
    auto config=scoringLowerConfig;config.timeoutMs=timeout;
    config.targetHeightIn=std::min(config.targetHeightIn,sim::height);
    sim::scoringLift=cascade_home::PidController(config);sim::targetHeight=config.targetHeightIn;
    sim::releaseHeight=threshold;sim::release=ReleaseStatus::Pending;
    sim::liftPending=true;sim::liftLine=sim::line;
    sim::event("lift-start","Scoring descent; open below "+std::to_string(threshold)+" in","RUNNING");return true;
}
ReleaseStatus clawReleaseStatus() {return sim::release;}
const char* releaseStatusName(ReleaseStatus state) {
    switch(state) {
        case ReleaseStatus::None:return "NONE";
        case ReleaseStatus::Pending:return "WAIT HEIGHT";
        case ReleaseStatus::OpenCommanded:return "OPEN COMMANDED";
        case ReleaseStatus::Superseded:return "SUPERSEDED";
        case ReleaseStatus::Cancelled:return "CANCELLED";
        case ReleaseStatus::TimedOut:return "TIMEOUT";
        case ReleaseStatus::SensorFault:return "SENSOR FAULT";
        case ReleaseStatus::NotReached:return "NOT REACHED";
    }
    return "UNKNOWN";
}
bool waitForClawRelease() {
    const unsigned epoch=sim::liftEpoch;
    while(epoch==sim::liftEpoch&&sim::release==ReleaseStatus::Pending)sim::advance(10);
    return epoch==sim::liftEpoch&&sim::release==ReleaseStatus::OpenCommanded;
}
void stop() {++sim::liftEpoch;sim::finishRelease(ReleaseStatus::Cancelled);sim::liftPending=false;sim::lift.cancel();sim::scoringLift.cancel();sim::switchLift.cancel();sim::event("lift-stop","Stop cascade request","CANCELLED");}
bool heightMotionHealthy() {return sim::liftPending||sim::liftState().active()||sim::liftState().phase==cascade_home::Phase::Completed;}
bool waitForHeight() {const unsigned epoch=sim::liftEpoch;while(epoch==sim::liftEpoch&&(sim::liftPending||sim::liftState().active()))sim::advance(10);return epoch==sim::liftEpoch&&sim::liftState().phase==cascade_home::Phase::Completed;}
Diagnostics status() { Diagnostics d;d.encoder=sim::feedback();d.bottomContact=sim::bottomContact();d.autonomousHeight=sim::liftState();d.autonomousTargetIn=sim::targetHeight;d.autonomousReturningToBottom=sim::liftMode!=sim::LiftMode::Height;return d; }
}
namespace motiontest {
bool directScriptCall() {return !sim::AsyncMotion::onWorker()&&(!sim::executingMotion||sim::motionWorker.active());}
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
    else if(r.kind==Kind::Path) chassis.follow(*r.path,r.lookaheadIn,r.timeoutMs,r.forwards,false);
    else chassis.turnToHeading(r.target.heading,r.timeoutMs,{.direction=direction,.maxSpeed=r.maxSpeed,.minSpeed=r.minSpeed,.earlyExitRange=r.earlyExitRange,.pidSelector=r.pidSelector,.aimAtPoint=r.aimAtPoint,.aimX=r.target.x,.aimY=r.target.y,.aimForwards=r.aimForwards},false);
    finishMotionOutput();
    result.exit=sim::exit;result.end={sim::pose.x,sim::pose.y,sim::pose.theta};result.elapsedMs=sim::now-result.startMs;
    sim::line=sim::motionLine;
    sim::event("motion-end",kindName(r.kind),exitName(result.exit));
    std::cout<<"{\"record\":\"motion\",\"id\":"<<sim::motionId<<",\"line\":"<<sim::motionLine
      <<",\"kind\":"<<sim::quote(kindName(r.kind))<<",\"start\":"<<result.startMs<<",\"end\":"<<sim::now
      <<",\"exit\":"<<sim::quote(exitName(result.exit))<<",\"target\":["<<r.target.x<<","<<r.target.y<<","<<r.target.heading
      <<"],\"forwards\":"<<(r.forwards?"true":"false")<<",\"lockedSide\":"<<r.lockedSide<<",\"pidSelector\":"<<r.pidSelector
      <<",\"maxSpeed\":"<<r.maxSpeed<<",\"minSpeed\":"<<r.minSpeed<<",\"timeoutMs\":"<<r.timeoutMs;
    if(r.kind==Kind::Path) std::cout<<",\"lookaheadIn\":"<<r.lookaheadIn<<",\"pathPointCount\":"<<(r.path?r.path->points.size():0);
    std::cout<<"}\n";
    sim::frame();completed=true;return result;
}
bool waitForScriptMotions() {while(sim::motionWorker.active())sim::advance(2);return true;}
void asyncMotions(bool enabled) {if(directScriptCall())sim::scriptAsync=enabled;}
void runScriptMotion(MotionRequest r) {
    r.chainToNext=sim::chainNext;sim::chainNext=false;
    waitForScriptMotions(); // A second request waits; never replaces an active chassis motion.
    if(sim::scriptAsync) {
        const int sourceLine=sim::line;
        chassis.distTraveled=0;
        sim::motionWorker.start([r,sourceLine]{sim::line=sourceLine;runMotion(r);});
        sim::line=sourceLine;
    }else runMotion(r);
}
bool runSequence(const char*,Pose seed,const MotionRequest* requests,int count,TimeoutPolicy policy) {
    const bool previous=sim::sequenceMode;sim::sequenceMode=true;
    auto restore=onExit([previous]{sim::sequenceMode=previous;});
    chassis.setPose(seed.x,seed.y,seed.heading);
    for(int i=0;i<count;++i) {auto r=runMotion(requests[i]);if(!validExit(r.exit)&&policy==TimeoutPolicy::Abort)return false;if(r.exit==Exit::TimedOut)sim::advance(500);}
    return true;
}
}
