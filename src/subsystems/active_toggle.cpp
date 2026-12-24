#include "subsystems/active_toggle.hpp"
#include "subsystems/cascade.hpp"

#include "robot/competition.hpp"
#include "robot/mode.hpp"

namespace robot::subsystems {
namespace {
bool autonEnabled() { return robot::autonomousEnabled() && !robot::driverEnabled(); }
toggle_color::Color allianceColor() {
    return AUTON_ALLIANCE_RED.load() ? toggle_color::Color::Red : toggle_color::Color::Blue;
}
}

void ActiveToggle::initialize(const Cascade& cascade) {
    cascade_ = &cascade;
    if constexpr (active_toggle_config::opticalPort != 0)
        optical_.emplace(active_toggle_config::opticalPort);
}

void ActiveToggle::pollOptical(uint32_t now) {
    using namespace active_toggle_config;
    reading_.fresh = false;
    if (!optical_ || !optical_->is_installed()) {
        opticalConfigured_ = false;
        reading_ = {};
        return;
    }
    if (opticalPolled_ && uint32_t(now - lastPoll_) < sampleMs) return;
    opticalPolled_ = true;
    lastPoll_ = now;
    if (!opticalConfigured_)
        opticalConfigured_ = optical_->disable_gesture() == 1 &&
                             optical_->set_integration_time(20) == 1 &&
                             optical_->set_led_pwm(35) == 1;
    if (!opticalConfigured_) return;
    const double hue = optical_->get_hue(), saturation = optical_->get_saturation();
    const int proximity = optical_->get_proximity();
    reading_ = {};
    reading_.healthy = toggle_color::validReading(hue, saturation, proximity);
    reading_.fresh = true;
    reading_.sampledAt = now;
    if (!reading_.healthy) return;
    reading_.near = proximity >= color.minimumSeekProximity;
    reading_.status.observed = toggle_color::classify(hue, saturation, proximity, color);
    reading_.status.hueDeg = hue;
    reading_.status.saturation = saturation;
    reading_.status.proximity = proximity;
}

uint32_t ActiveToggle::record(unsigned token, Result result) {
    static_assert(uint32_t(Result::InvalidTimeout) < 16);
    return (uint32_t(token) << 4) | uint32_t(result);
}

bool ActiveToggle::finish(unsigned token, Result result) {
    auto expected = record(token, Result::Running);
    return job_.compare_exchange_strong(expected, record(token, result));
}

bool ActiveToggle::requestAllowed() const {
    return autonEnabled() && cascade_->captureLiftGeneration() == active_.generation &&
           job_.load() == record(active_.token, Result::Running);
}

ActiveToggle::Command ActiveToggle::update(bool driverAllowed, bool liftOwnsMotor, bool motorConnected) {
    if (requestMutex_.take(0)) {
        if (pending_.token != active_.token && job_.load() == record(pending_.token, Result::Running)) {
            active_ = pending_;
            autonColor_ = toggle_color::Controller(active_toggle_config::color, active_toggle_config::autonMatchSamples);
        }
        requestMutex_.give();
    }

    const auto observed = reading_.status.observed;
    Command command;
    if (const auto generation = cascade_->captureLiftGeneration(); driverGeneration_ != generation) {
        driverGeneration_ = generation;
        driverColor_ = toggle_color::Controller(active_toggle_config::color);
    }
    command.voltageMv = driverColor_.update(optical_.has_value() && driverAllowed && !liftOwnsMotor && motorConnected,
        allianceColor(), reading_.healthy, reading_.fresh, observed, reading_.near);
    auto phase = driverColor_.phase();
    if (active_.token && job_.load() == record(active_.token, Result::Running)) {
        command.autonToken = active_.token;
        command.voltageMv = 0;
        if (!requestAllowed() || liftOwnsMotor) command.result = Result::Cancelled;
        else if (uint32_t(pros::millis() - active_.started) >= active_.timeout) command.result = Result::TimedOut;
        else if (!motorConnected) command.result = Result::MotorFault;
        else if (!reading_.healthy) command.result = Result::SensorFault;
        else {
            const bool fresh = reading_.fresh && int32_t(reading_.sampledAt - active_.started) > 0;
            command.voltageMv = autonColor_.update(true, active_.target, true, fresh, observed, reading_.near);
            if (autonColor_.phase() == toggle_color::Phase::Matched) command.result = Result::Matched;
        }
        phase = command.result == Result::SensorFault ? toggle_color::Phase::SensorFault : autonColor_.phase();
    }
    if (statusMutex_.take(0)) {
        publishedStatus_ = reading_.status;
        publishedStatus_.phase = phase;
        statusMutex_.give();
    }
    return command;
}

void ActiveToggle::validateOutput(Command& command) const {
    if (command.autonToken && !requestAllowed()) {
        command.voltageMv = 0;
        command.result = Result::Cancelled;
    }
}

void ActiveToggle::acknowledgeOutput(const Command& command, bool accepted) {
    if (!command.autonToken) return;
    const auto result = !accepted && command.result != Result::Cancelled ? Result::MotorFault : command.result;
    if (result != Result::Running) finish(command.autonToken, result);
}

ActiveToggle::Status ActiveToggle::status() const {
    if (!statusMutex_.take(10)) return {};
    const auto snapshot = publishedStatus_;
    statusMutex_.give();
    return snapshot;
}

bool ActiveToggle::autonomousAlignmentActive() const {
    const auto job = job_.load();
    return job != 0 && job == record(job >> 4, Result::Running);
}

ActiveToggle::Result ActiveToggle::alignToAlliance(uint32_t timeoutMs) {
    if (timeoutMs == 0 || timeoutMs > 10000) return Result::InvalidTimeout;
    if (!autonEnabled()) return Result::Cancelled;
    if (!optical_ || !cascade_) return Result::SensorFault;
    if (!requestMutex_.take(10)) return Result::Busy;
    const auto generation = cascade_->captureLiftGeneration();
    if (cascade_->routeOwnsLift() ||
        (job_.load() == record(pending_.token, Result::Running) && pending_.generation == generation)) {
        requestMutex_.give();
        return Result::Busy;
    }
    if (!autonEnabled() || cascade_->captureLiftGeneration() != generation) {
        requestMutex_.give();
        return Result::Cancelled;
    }
    // Four low bits hold Result. Keep zero reserved for "no request."
    nextToken_ = (nextToken_ % 0x0fffffffu) + 1;
    const auto token = nextToken_;
    const auto started = pros::millis();
    pending_ = {token, generation, started, timeoutMs, allianceColor()};
    job_.store(record(token, Result::Running));
    requestMutex_.give();
    while (true) {
        if (!autonEnabled() || cascade_->captureLiftGeneration() != generation) {
            finish(token, Result::Cancelled);
            return Result::Cancelled;
        }
        const auto word = job_.load();
        if ((word >> 4) != token) return Result::Cancelled;
        const auto result = static_cast<Result>(word & 15u);
        if (result != Result::Running) return result;
        if (uint32_t(pros::millis() - started) >= timeoutMs + 100 && finish(token, Result::SamplerFault))
            return Result::SamplerFault;
        pros::delay(10);
    }
}
} // namespace robot::subsystems
