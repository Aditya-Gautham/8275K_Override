// The real wall-localizer implementation with deterministic fake device reads.
// These are mathematical regressions, not measured sensor/field evidence.
#include <array>
#include <cassert>
#include <cmath>
#include <cstdio>
#include "main.h"
#include "pros/error.h"
#include "robot/wall_localizer.hpp"
lemlib::Chassis chassis;
namespace fixture {
std::uint32_t now=0;
bool healthy=true;
bool rejectedFrontJump=false;
std::array<pros::Distance,cfg::DS_COUNT> sensors;
void reset() { now=0; healthy=true; rejectedFrontJump=false; sensors={}; chassis={}; }
int mm(float inches) { return int(std::lround(inches*25.4f)); }
void reading(int index,float inches) { sensors[index].readings={mm(inches)}; }
// Wall ranges for a surveyed truth pose, independent from chassis.pose.
void loaderRanges(float x,float y,float heading) {
    const float theta=heading*float(M_PI/180.0),c=std::cos(theta),s=std::sin(theta);
    const auto& mount=cfg::DISTANCE_SENSORS[cfg::DS_RIGHT];
    const auto& rear=cfg::DISTANCE_SENSORS[cfg::DS_BACK];
    reading(cfg::DS_RIGHT,(field::HALF-x-mount.x*c-mount.y*s)/c);
    reading(cfg::DS_BACK,(field::HALF+y-rear.x*s+rear.y*c)/c);
}
}
namespace robot {
bool navigationReady() { return fixture::healthy; }
pros::Distance* distanceSensor(int i) { return &fixture::sensors.at(i); }
}
namespace motiontest { bool allowed() { return fixture::healthy; } }
namespace ui {
void reportDistanceReset(const wallloc::ResetReport& report, float beforeX, float beforeY,
                         float afterX, float afterY, bool useX, bool useY, bool, bool jumpY) {
    if (report.sensorMask==wallloc::maskOf(cfg::DS_RIGHT) && !useY) assert(beforeY==afterY);
    else {
        assert(report.sensorMask==wallloc::maskOf(cfg::DS_BACK) ||
               report.sensorMask==wallloc::maskOf(cfg::DS_FRONT) ||
               report.sensorMask==wallloc::maskOf(cfg::DS_RIGHT));
        if (report.sensorMask==wallloc::maskOf(cfg::DS_FRONT)) fixture::rejectedFrontJump=jumpY;
        assert(!useX && beforeX==afterX);
    }
}
}
#include "dock_resets_under_test.inc"

int main() {
    using namespace wallloc;
    constexpr auto loaderMask=maskOf(cfg::DS_BACK)|maskOf(cfg::DS_RIGHT);
    constexpr float x=59.5f,y=-59.3f,epsilon=.021f;
    fixture::reset(); fixture::loaderRanges(x,y,0);
    auto& back=fixture::sensors[cfg::DS_BACK]; auto& right=fixture::sensors[cfg::DS_RIGHT];
    auto& front=fixture::sensors[cfg::DS_FRONT];
    const auto& bm=cfg::DISTANCE_SENSORS[cfg::DS_BACK];
    const auto& rm=cfg::DISTANCE_SENSORS[cfg::DS_RIGHT];

    // South-wall start in the Skills coordinate frame. A range of roughly
    // 3.75 in from the front lens gives robot-center route Y of -15.5 in.
    fixture::reset();
    chassis.pose={5.625f,-14.f,180.f};
    front.readings={94,95,0,96,96}; // Invalid sample does not enter the mean.
    const float frontY=-field::HALF + 3.f + (381.f/4)/25.4f - ROUTE_FRAME_Y_OFFSET;
    assert(resetYFromFront() && chassis.writes==1);
    assert(chassis.pose.x==5.625f && chassis.pose.theta==180.f && std::fabs(chassis.pose.y-frontY)<epsilon);
    assert(front.reads==5 && fixture::now==80 && right.reads==0 && back.reads==0);

    fixture::reset(); chassis.pose={5.625f,-15.5f,180.f}; front.readings={260};
    assert(!resetYFromFront() && chassis.writes==0 && fixture::rejectedFrontJump);
    fixture::reset(); chassis.pose={5.625f,-15.5f,180.f}; front.readings={0,0,95,0,96};
    assert(!resetYFromFront() && chassis.writes==0 && !fixture::rejectedFrontJump);
    fixture::reset(); chassis.pose={5.625f,-15.5f,0.f}; front.readings={95};
    assert(!resetYFromFront() && chassis.writes==0);
    assert(observeFrontStartY(nullptr,5.625f,-63.5f,180.f,30.f).status==Status::Disabled);

    fixture::reset(); chassis.pose={5.625f,-14.f,90.f}; right.readings={43};
    const float rightY=-field::HALF + rm.x + 43.f/25.4f - ROUTE_FRAME_Y_OFFSET;
    assert(resetYFromRight() && chassis.writes==1);
    assert(chassis.pose.x==5.625f && chassis.pose.theta==90.f && std::fabs(chassis.pose.y-rightY)<epsilon);
    assert(right.reads==5 && front.reads==0 && back.reads==0);

    fixture::reset();
    chassis.pose={58.75f,-8.5f,0}; // The approach can stop short in odometry.
    back.readings={217,218,0,221,224}; // The four valid reads average 220 mm.
    assert(resetYFromBack());
    assert(chassis.pose.x==58.75f && std::fabs(chassis.pose.y+13)<epsilon && chassis.pose.theta==0);
    assert(right.reads==0 && back.reads==5 && fixture::now==80);

    fixture::reset(); chassis.pose={58.75f,-13.0f,20}; back.readings={245};
    const float tilt=20*M_PI/180;
    const float plane=-61+bm.y-220.f/25.4f;
    const float expectedRouteY=plane+bm.x*std::sin(tilt)-bm.y*std::cos(tilt)
                              +(245.f/25.4f)*std::cos(tilt)+48;
    assert(resetYFromBack() && std::fabs(chassis.pose.y-expectedRouteY)<epsilon);
    assert(chassis.pose.x==58.75f && chassis.pose.theta==20);

    fixture::reset(); chassis.pose={58.75f,-13.0f,180}; back.readings={220};
    assert(!resetYFromBack() && back.reads==0 && chassis.writes==0);
    fixture::reset(); chassis.pose={58.75f,-13.0f,0}; back.readings={220}; back.confidence=44;
    assert(!resetYFromBack() && chassis.writes==0);

    fixture::reset();
    chassis.pose={57.0f,-13.0f,0};
    right.readings={176,177,0,180,183}; // Arithmetic mean = 179 mm.
    right.confidence=10; // PROS does not score confidence at this distance.
    assert(resetXFromRight());
    assert(std::fabs(chassis.pose.x-58.75f)<epsilon && chassis.pose.y==-13.0f && chassis.pose.theta==0);
    assert(right.reads==5 && fixture::now==80 && chassis.writes==1);

    fixture::reset();
    chassis.pose={58,-13,20};
    const float c=std::cos(20*M_PI/180),s=std::sin(20*M_PI/180);
    const float calibratedPlane=58.75f+rm.x+179.f/25.4f;
    right.readings={180};
    assert(resetXFromRight());
    assert(std::fabs(chassis.pose.x-(calibratedPlane-(180.f/25.4f+rm.x)*c-rm.y*s))<epsilon);
    assert(chassis.pose.y==-13.0f && chassis.pose.theta==20);

    fixture::reset(); chassis.pose={58,-13,0}; right.readings={1000};
    assert(!resetXFromRight() && chassis.writes==0); // Too far to be the expected dock return.
    fixture::reset(); chassis.pose={58,-13,0}; right.readings={230}; right.confidence=44;
    assert(!resetXFromRight() && chassis.writes==0); // Confidence still applies above 200 mm.
    fixture::reset(); chassis.pose={58,-13,180}; right.readings={179};
    assert(!resetXFromRight() && chassis.writes==0 && right.reads==0); // Wrong-facing beam.
    if constexpr (!cfg::WALL_GEOMETRY_VALIDATED) {
        fixture::reset(); chassis.pose={58,8,0}; right.readings={179};
        assert(!resetXFromRight() && chassis.writes==0 && right.reads==0); // Not armed elsewhere.
        return 0;
    }

    fixture::reset(); fixture::loaderRanges(x,y,0);
    // Existing model rejection remains the default; clear-wall exceptions are explicit.
    assert(observe(bm,&back,x,y,0,30).status==Status::BlockedByGoal);
    assert(observe(rm,&right,x,y,0,30).status==Status::Obstructed);
    const auto b=observe(bm,&back,x,y,0,30,true),r=observe(rm,&right,x,y,0,30,true);
    assert(b.ok() && !b.isX && std::fabs(b.value-y)<epsilon);
    assert(r.ok() && r.isX && std::fabs(r.value-x)<epsilon);
    // Observation inversion does not merely echo the drifted prior position.
    const auto drift=observe(rm,&right,x+2,y+1,0,30,true);
    assert(drift.ok() && std::fabs(drift.value-x)<epsilon);

    // Verified-clear only bypasses modeled obstructions, not sensor validity.
    for(int raw : {0,-1,PROS_ERR,9999}) {
        right.readings={raw}; assert(observe(rm,&right,x,y,0,30,true).status==Status::NoReading);
    }
    for(float range : {1.f,79.f}) {
        fixture::reading(cfg::DS_RIGHT,range);
        assert(observe(rm,&right,x,y,0,30,true).status==Status::OutOfRange);
    }
    fixture::loaderRanges(x,y,0); right.confidence=44;
    assert(observe(rm,&right,x,y,0,30,true).status==Status::LowConfidence);
    right.confidence=63;
    assert(observe(rm,&right,x,y,35,30,true).status==Status::BadIncidence);
    assert(observe(rm,nullptr,x,y,0,30,true).status==Status::Disabled);
    assert(observe(rm,&right,500,0,0,30,true).status==Status::OffField);
    auto disabledMount=rm; disabledMount.port=0;
    assert(observe(disabledMount,&right,x,y,0,30,true).status==Status::Disabled);
    right.confidence=45;
    assert(observe(rm,&right,x,y,0,30,true).ok()); // Threshold itself is accepted.
    auto toggleMount=rm; toggleMount.height=6;
    fixture::reading(cfg::DS_RIGHT,field::HALF-rm.x);
    assert(observe(toggleMount,&right,0,0,0,30).status==Status::ToggleSpan);
    assert(observe(toggleMount,&right,0,0,0,30,true).ok());

    // Two good samples out of three are required; invalid reads are not votes.
    right.reads=0; right.readings={fixture::mm(5.5f),0,fixture::mm(5.6f)};
    assert(observeMedian(rm,&right,x,y,0,30,3,10,true).ok());
    assert(fixture::now==20 && right.reads==3);
    right.reads=0; right.readings={fixture::mm(5.5f),0,0};
    assert(!observeMedian(rm,&right,x,y,0,30,3,10,true).ok());

    // The accepted raw mean is 11 in (not the median of 12). A right-facing
    // sensor rotated 20 degrees projects that range and its lens offset.
    for (float heading : {20.f, 200.f}) {
        fixture::reset();
        const float sign = heading < 180.f ? 1.f : -1.f;
        chassis.pose={sign*58,8,heading}; // Route y=8 is field y=-40.
        right.readings={fixture::mm(8),fixture::mm(9),fixture::mm(12),0,fixture::mm(15)};
        const float expected = sign*(field::HALF-(11+rm.x)*std::cos(20*M_PI/180)
                                               -rm.y*std::sin(20*M_PI/180));
        assert(resetXFromRight(ROUTE_FRAME_Y_OFFSET,true));
        assert(std::fabs(chassis.pose.x-expected)<epsilon);
        assert(chassis.pose.y==8 && chassis.pose.theta==heading && chassis.writes==1);
        assert(right.reads==5 && fixture::now==80);
        for(int i=0;i<cfg::DS_COUNT;++i) if(i!=cfg::DS_RIGHT) assert(fixture::sensors[i].reads==0);
    }
    fixture::reset();
    chassis.pose={15,65,270}; // Right sensor faces north; never correct Y.
    right.readings={fixture::mm(53)};
    assert(!resetXFromRight(ROUTE_FRAME_Y_OFFSET,true) && chassis.writes==0);
    fixture::reset();
    chassis.pose={58,8,20};
    right.readings={fixture::mm(8),0,0,fixture::mm(10),PROS_ERR};
    assert(!resetXFromRight(ROUTE_FRAME_Y_OFFSET,true) && chassis.writes==0);

    // Explicit mask reads only B/R, preserves heading, and corrects a drifted XY.
    fixture::reset(); chassis.pose={x+2,y+1,3.5f}; fixture::loaderRanges(x,y,3.5f);
    ResetReport report;
    assert(resetFromWalls(loaderMask,30,3,10,true,&report)==2);
    assert(report.sensorMask==loaderMask);
    assert(report.observations[cfg::DS_BACK].ok() && report.observations[cfg::DS_RIGHT].ok());
    assert(std::fabs(report.observations[cfg::DS_BACK].value-y)<epsilon);
    assert(std::fabs(report.observations[cfg::DS_RIGHT].value-x)<epsilon);
    assert(std::fabs(chassis.pose.x-x)<epsilon && std::fabs(chassis.pose.y-y)<epsilon);
    assert(chassis.pose.theta==3.5f && chassis.writes==1 && fixture::now==40);
    assert(fixture::sensors[cfg::DS_FRONT].reads==0 && fixture::sensors[cfg::DS_LEFT].reads==0);
    assert(fixture::sensors[cfg::DS_BACK].reads==3 && fixture::sensors[cfg::DS_RIGHT].reads==3);
    // Skills now selects RIGHT only: even a valid back reading cannot change Y.
    fixture::reset(); chassis.pose={x+2,y+1,3.5f}; fixture::loaderRanges(x,y,3.5f);
    constexpr auto rightOnlyMask=maskOf(cfg::DS_RIGHT);
    assert(resetFromWalls(rightOnlyMask,30,3,10,true,&report)==1);
    assert(report.sensorMask==rightOnlyMask && report.observations[cfg::DS_RIGHT].ok());
    assert(std::fabs(chassis.pose.x-x)<epsilon && chassis.pose.y==y+1 && chassis.pose.theta==3.5f);
    assert(fixture::sensors[cfg::DS_RIGHT].reads==3 && fixture::now==20);
    for(int i=0;i<cfg::DS_COUNT;++i) if(i!=cfg::DS_RIGHT) assert(fixture::sensors[i].reads==0);
    // Default callers still reject at the loader, even after an opted-in reset.
    fixture::reset(); chassis.pose={x,y,0}; fixture::loaderRanges(x,y,0);
    assert(resetFromWalls(loaderMask,30,3,10)==0 && chassis.writes==0);
    // A missing back sensor cannot erase/correct Y; healthy right still observes X.
    fixture::reset(); chassis.pose={x+2,y+1,0}; fixture::loaderRanges(x,y,0);
    fixture::sensors[cfg::DS_BACK].readings={PROS_ERR};
    assert(resetFromWalls(loaderMask,30,3,10,true,&report)==1);
    assert(report.observations[cfg::DS_BACK].status==Status::NoReading);
    assert(report.observations[cfg::DS_RIGHT].ok());
    // Reporting uses the original decision even if feedback changes afterward;
    // no diagnostic reread is needed (exactly three reads per selected sensor).
    fixture::sensors[cfg::DS_BACK].readings={fixture::mm(8.7f)};
    assert(report.observations[cfg::DS_BACK].status==Status::NoReading);
    assert(fixture::sensors[cfg::DS_BACK].reads==3 && fixture::sensors[cfg::DS_RIGHT].reads==3);
    assert(std::fabs(chassis.pose.x-x)<epsilon && chassis.pose.y==y+1 && chassis.pose.theta==0);
    fixture::reset(); chassis.pose={x,y,7}; // Both selected sensors have invalid readings.
    assert(resetFromWalls(loaderMask,30,3,10,true,&report)==0 && chassis.writes==0);
    assert(!report.observations[cfg::DS_BACK].ok() && !report.observations[cfg::DS_RIGHT].ok());
    assert(chassis.pose.x==x && chassis.pose.y==y && chassis.pose.theta==7);
    fixture::reset(); chassis.pose={x,y,0}; fixture::loaderRanges(x,y,0); fixture::healthy=false;
    assert(resetFromWalls(loaderMask,30,3,10,true)==0 && chassis.writes==0);
    assert(fixture::sensors[cfg::DS_BACK].reads==0 && fixture::sensors[cfg::DS_RIGHT].reads==0);
    std::puts("Actual wall localizer: explicit clear-wall exception, masks, gates, medians and axes PASS");
}
