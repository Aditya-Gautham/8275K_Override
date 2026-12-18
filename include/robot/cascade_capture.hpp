#pragma once
#include <array>
#include <cstdint>
#include <limits>
#include "cascade/breakaway.hpp"
#include "cascade/return_home.hpp"

// Passive capture only: these interfaces cannot command a mechanism.
namespace cascade_capture {
constexpr float unknown = std::numeric_limits<float>::quiet_NaN();
constexpr unsigned capacity = 3002, chunkMs = 30000;
struct Sample {
    uint32_t timeMs = 0, rotationReadMs = 0, diagMs = 0;
    int mode = 0; // 0 disabled, 1 driver, 2 autonomous
    cascade_home::Phase driverHome = cascade_home::Phase::Idle;
    cascade_home::BottomContact bottomContact = cascade_home::BottomContact::Unavailable;
    cascade_breakaway::State breakaway;
    int logicalCommandMv = 0;
    float height = unknown, speed = unknown, rawDegrees = unknown, relativeDegrees = unknown;
    std::array<float,3> motorDegrees{{unknown,unknown,unknown}}, motorRpm{{unknown,unknown,unknown}},
        motorMv{{unknown,unknown,unknown}}, currentMa{{unknown,unknown,unknown}}, temperatureC{{unknown,unknown,unknown}};
    std::array<int32_t,3> motorTicks{};
    std::array<uint32_t,3> motorStamp{};
    std::array<int,3> commandMv{};
    std::array<bool,3> connected{}, motorValid{};
    bool rotationValid = false, rotationRead = false, referenceValid = false;
    uint32_t samplerUs = 0, rotationReadStartUs = 0, rotationReadEndUs = 0;
    std::array<uint32_t,3> motorReadStartUs{}, motorReadEndUs{}, commandWriteUs{};
    std::array<bool,3> commandWriteOk{};
};

// Caller serializes access. Kept VEX-independent for rollover/identity tests.
struct Chunk {
    unsigned run = 0, count = 0, dropped = 0, replacements = 0;
    uint32_t startMs = 0;
    bool ended = false;
    std::array<Sample,capacity> samples;
};
class Store {
  public:
    void append(const Sample& sample, unsigned missed = 0) {
        if (!nextRun_) begin(sample.timeMs);
        chunks_[active_].dropped += missed;
        if (uint32_t(sample.timeMs - chunks_[active_].startMs) >= chunkMs) {
            chunks_[active_].ended = true;
            active_ ^= 1u;
            begin(sample.timeMs);
        }
        auto& c = chunks_[active_];
        if (c.count < capacity) c.samples[c.count++] = sample;
        else ++c.dropped;
    }
    const Chunk& chunk(unsigned index) const { return chunks_[index]; }
    unsigned active() const { return active_; }
  private:
    void begin(uint32_t now) {
        auto& c = chunks_[active_];
        if (c.run) ++replacements_;
        c.run = ++nextRun_; c.count = c.dropped = 0;
        c.startMs = now; c.ended = false; c.replacements = replacements_;
    }
    std::array<Chunk,2> chunks_;
    unsigned active_ = 0, nextRun_ = 0, replacements_ = 0;
};

struct Health { unsigned run=0, samples=0, dropped=0; bool allocated=false; };
void initialize(); // Allocate once and launch a low-priority USB writer.
void append(const Sample& sample); // Nonblocking bounded copy; no serial I/O.
Health health();
} // namespace cascade_capture
