#pragma once

#include <atomic>
#include <cstdint>
#include <limits>
#include <optional>

#include "pros/optical.hpp"
#include "pros/rtos.hpp"
#include "subsystems/active_toggle_config.hpp"

namespace robot::subsystems {
class ActiveToggle {
  public:
    enum class Result { Idle, Running, Matched, TimedOut, Cancelled, Busy,
                        SensorFault, MotorFault, SamplerFault, InvalidTimeout };
    struct Status {
        toggle_color::Color observed = toggle_color::Color::Unknown;
        toggle_color::Phase phase = toggle_color::Phase::Idle;
        double hueDeg = std::numeric_limits<double>::quiet_NaN();
        double saturation = std::numeric_limits<double>::quiet_NaN();
        int proximity = -1;
    };

    // Blocking route step. Matched means the shared motor's stop command was
    // accepted after two fresh target readings. Do not call from a sampler or
    // motion hook. The SELECT alliance is latched when this request starts.
    Result alignToAlliance(uint32_t timeoutMs = 1500);
    bool autonomousAlignmentActive() const;
    Status status() const;

    // Shared P20 transport: the cascade sampler remains its sole motor writer.
    struct SharedMotor {
        unsigned (*generation)();
        bool (*liftBusy)();
    };
    struct Command {
        int voltageMv = 0; // Logical sign before P20 reversal.
        unsigned autonToken = 0; // Zero for driver control or no request.
        Result result = Result::Running;
    };
    void initialize(SharedMotor motor);
    void pollOptical(uint32_t now);
    Command update(bool driverAllowed, bool liftOwnsMotor, bool motorConnected);
    void validateOutput(Command& command) const;
    void acknowledgeOutput(const Command& command, bool accepted);

  private:
    struct Reading {
        Status status;
        bool healthy = false, fresh = false, near = false;
        uint32_t sampledAt = 0;
    };
    struct Request {
        unsigned token = 0, generation = 0;
        uint32_t started = 0, timeout = 0;
        toggle_color::Color target = toggle_color::Color::Unknown;
    };
    static uint32_t record(unsigned token, Result result);
    bool finish(unsigned token, Result result);
    bool requestAllowed() const;

    SharedMotor sharedMotor_ {};
    std::optional<pros::Optical> optical_;
    bool opticalConfigured_ = false, opticalPolled_ = false;
    uint32_t lastPoll_ = 0;
    Reading reading_;
    toggle_color::Controller driverColor_{active_toggle_config::color};
    unsigned driverGeneration_ = 0; // Reset the driver seek on a shared motor handoff.
    toggle_color::Controller autonColor_{active_toggle_config::color, active_toggle_config::autonMatchSamples};
    pros::Mutex requestMutex_;
    unsigned nextToken_ = 0;
    Request pending_;
    Request active_; // Sampler-owned.
    std::atomic<uint32_t> job_{0}; // Token and result in one atomic word.
    mutable pros::Mutex statusMutex_;
    Status publishedStatus_;
};
} // namespace robot::subsystems
