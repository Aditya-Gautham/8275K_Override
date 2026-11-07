#pragma once

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include "robot/wall_localizer.hpp"

// Bounded reset history for the Brain RESULTS page. No controller IO,
// locks, heap allocation, device reads, or motor commands in this helper.
namespace distance_reset_notice {
enum class Reason : std::uint8_t {
    None, Disabled, NoReading, Range, Confidence, Angle, Toggle, Obstruction,
    Goal, OffField, Jump, Invalid
};
inline const char* label(Reason reason) {
    switch(reason) {
        case Reason::Disabled: return "--";
        case Reason::NoReading: return "N/A";
        case Reason::Range: return "RNG";
        case Reason::Confidence: return "CONF";
        case Reason::Angle: return "ANG";
        case Reason::Toggle: return "TOG";
        case Reason::Obstruction: return "OBS";
        case Reason::Goal: return "GOAL";
        case Reason::OffField: return "OFF";
        case Reason::Jump: return "JUMP>6";
        case Reason::Invalid: return "INVALID";
        default: return "";
    }
}
inline Reason reason(const wallloc::Observation& observation,bool rejectedAxis) {
    switch(observation.status) {
        case wallloc::Status::OK:
            if(!std::isfinite(observation.value)) return Reason::Invalid;
            return rejectedAxis ? Reason::Jump : Reason::None;
        case wallloc::Status::Disabled: return Reason::Disabled;
        case wallloc::Status::NoReading: return Reason::NoReading;
        case wallloc::Status::OutOfRange: return Reason::Range;
        case wallloc::Status::LowConfidence: return Reason::Confidence;
        case wallloc::Status::BadIncidence: return Reason::Angle;
        case wallloc::Status::ToggleSpan: return Reason::Toggle;
        case wallloc::Status::Obstructed: return Reason::Obstruction;
        case wallloc::Status::BlockedByGoal: return Reason::Goal;
        case wallloc::Status::OffField: return Reason::OffField;
    }
    return Reason::Invalid;
}
inline std::uint16_t encode(const wallloc::ResetReport& report,bool rejectX,bool rejectY) {
    static_assert(cfg::DS_COUNT==4,"Notice encoding reserves four sensor nibbles");
    std::uint16_t codes=0;
    for(int i=0;i<cfg::DS_COUNT;++i) {
        if(!(report.sensorMask & wallloc::maskOf(i))) continue;
        const auto& observation=report.observations[i];
        const auto code=reason(observation,observation.isX ? rejectX : rejectY);
        codes |= std::uint16_t(code) << (i*4);
    }
    return codes;
}
struct Event {
    std::uint32_t run=0;
    float x=0,y=0,dx=0,dy=0; // Applied route-frame XY and change, inches.
    std::uint16_t rejections=0;
    std::uint8_t acceptedAxes=0; // Bit 0: X changed; bit 1: Y changed.
};

// One producer (autonomous worker), one consumer (UI task). Never wait on UI.
class Queue {
public:
    static constexpr unsigned capacity=64;
    bool publish(const Event& event) {
        const auto w=write.load(std::memory_order_relaxed);
        if(w-read.load(std::memory_order_acquire)>=capacity) {
            lost.fetch_add(1,std::memory_order_relaxed); return false;
        }
        entries[w%capacity]=event;
        write.store(w+1,std::memory_order_release); return true;
    }
    bool pop(Event& event) {
        const auto r=read.load(std::memory_order_relaxed);
        if(r==write.load(std::memory_order_acquire)) return false;
        event=entries[r%capacity];
        read.store(r+1,std::memory_order_release); return true;
    }
    std::uint32_t dropped() const { return lost.load(std::memory_order_relaxed); }
private:
    static_assert(std::atomic<std::uint32_t>::is_always_lock_free,"Notice publishing must not block");
    Event entries[capacity]{};
    std::atomic<std::uint32_t> write{0},read{0},lost{0};
};

// UI-owned; retained through disable, cleared only at the next autonomous run.
class History {
public:
    static constexpr int capacity=64;
    void sync(std::uint32_t run) {
        if(run==run_) return;
        run_=run; count_=index_=head_=omitted_=0; follow_=true;
    }
    void append(const Event& event) {
        if(event.run!=run_) return;
        if(count_==capacity) {
            head_=(head_+1)%capacity; ++omitted_;
            index_=std::max(0,index_-1);
        } else ++count_;
        entries[(head_+count_-1)%capacity]=event;
        if(follow_) index_=count_-1;
    }
    void move(int delta) {
        if(!count_) return;
        index_=std::clamp(index_+delta,0,count_-1);
        follow_=index_==count_-1;
    }
    const Event* selected() const { return count_? &entries[(head_+index_)%capacity]:nullptr; }
    int index() const { return index_; }
    int count() const { return count_; }
    int omitted() const { return omitted_; }
private:
    Event entries[capacity]{};
    std::uint32_t run_=0;
    int count_=0,index_=0,head_=0,omitted_=0;
    bool follow_=true;
};

struct Row { char pairs[72]{},status[64]{}; };
inline Row format(const Event& event) {
    Row row;
    char values[4][16]{};
    const float numbers[]{event.x,event.y,event.dx,event.dy};
    for(int i=0;i<4;++i) {
        if(std::isfinite(numbers[i]))
            std::snprintf(values[i],sizeof(values[i]),i<2?"%.2f":"%+.2f",
                          numbers[i]==0?0:numbers[i]);
        else std::strcpy(values[i],"?");
    }
    std::snprintf(row.pairs,sizeof(row.pairs),"XY=(%s,%s) d=(%s,%s)",
                  values[0],values[1],values[2],values[3]);
    std::snprintf(row.status,sizeof(row.status),"%s",event.acceptedAxes==3?"XY":
        event.acceptedAxes==1?"X only":event.acceptedAxes==2?"Y only":
        event.rejections?"SKIPPED":"NO CHANGE");
    for(int i=0;i<cfg::DS_COUNT;++i) {
        const auto code=Reason((event.rejections>>(i*4))&15);
        if(code!=Reason::None) {
            const auto used=std::strlen(row.status);
            std::snprintf(row.status+used,sizeof(row.status)-used," %s:%s",
                          cfg::DISTANCE_SENSOR_NAMES[i],label(code));
        }
    }
    return row;
}
} // namespace distance_reset_notice
