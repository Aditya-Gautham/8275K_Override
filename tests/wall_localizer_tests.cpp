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
std::array<pros::Distance,cfg::DS_COUNT> sensors;
void reset() { now=0; healthy=true; sensors={}; chassis={}; }
int mm(float inches) { return int(std::lround(inches*25.4f)); }
void reading(int index,float inches) { sensors[index].readings={mm(inches)}; }
// Wall ranges for a surveyed truth pose, independent from chassis.pose.
void loaderRanges(float x,float y,float heading) {
    const float theta=heading*float(M_PI/180.0),c=std::cos(theta);
    reading(cfg::DS_RIGHT,(field::HALF-x-5.25f*c)/c);
    reading(cfg::DS_BACK,(field::HALF+y-2.25f*c)/c);
}
}
namespace robot {
bool navigationReady() { return fixture::healthy; }
pros::Distance* distanceSensor(int i) { return &fixture::sensors.at(i); }
}
int main() {
    using namespace wallloc;
    constexpr auto loaderMask=maskOf(cfg::DS_BACK)|maskOf(cfg::DS_RIGHT);
    constexpr float x=59.5f,y=-59.3f,epsilon=.021f;
    fixture::reset(); fixture::loaderRanges(x,y,0);
    auto& back=fixture::sensors[cfg::DS_BACK]; auto& right=fixture::sensors[cfg::DS_RIGHT];
    const auto& bm=cfg::DISTANCE_SENSORS[cfg::DS_BACK];
    const auto& rm=cfg::DISTANCE_SENSORS[cfg::DS_RIGHT];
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
