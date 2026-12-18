#include "subsystems/claw.hpp"
#include "pros/rtos.h"
#include "robot/mode.hpp"

namespace robot::subsystems {
Claw::Claw(ClawConfig config) : config_(config) {
    if (config.enabled) valve_.emplace(config.port, config.closedValue);
}

void Claw::initialize() {
    if (!config_.enabled) return;
    if (initialized_.exchange(true)) return;
    close();
    if (!pros::c::task_create(outputTask, this, TASK_PRIORITY_DEFAULT,
                             TASK_STACK_DEPTH_DEFAULT, "claw-output"))
        initialized_.store(false); // A later initialize may retry task creation.
}
std::uint32_t Claw::nextRevision(std::uint32_t value) {
    const auto revision = (value + flagMask + 1) & ~flagMask;
    return revision == 0 ? flagMask + 1 : revision;
}
bool Claw::callerOwnsCommands() const {
    const auto owner = driverTask_.load();
    return config_.enabled && (!owner || owner == pros::c::task_get_current());
}
void Claw::command(ClawPosition position) {
    auto previous = intent_.load();
    do {
        if (!callerOwnsCommands()) return;
        const auto desired = nextRevision(previous) | (previous & bHeldBit) |
                             (position == ClawPosition::Open ? openBit : 0);
        if (intent_.compare_exchange_weak(previous, desired)) return;
    } while (true); // Lock-free CAS retry, never waits for another task to release a lock.
}
void Claw::open() { command(ClawPosition::Open); }
void Claw::close() { command(ClawPosition::Closed); }
void Claw::toggle() {
    auto previous = intent_.load();
    do {
        if (!callerOwnsCommands()) return;
        const auto desired = nextRevision(previous) | (previous & bHeldBit) | ((previous ^ openBit) & openBit);
        if (intent_.compare_exchange_weak(previous, desired)) return;
    } while (true);
}
ClawPosition Claw::position() const { return (intent_.load() & openBit) ? ClawPosition::Open : ClawPosition::Closed; }

void Claw::openIn(std::uint32_t delayMs) {
    if (!callerOwnsCommands()) return;
    cancelAutomaticRelease();
    scheduled_.store(0); scheduledDueMs_.store(0); scheduledDelayMs_.store(delayMs); scheduled_.store(1);
}
void Claw::closeIn(std::uint32_t delayMs) {
    if (!callerOwnsCommands()) return;
    cancelAutomaticRelease();
    scheduled_.store(0); scheduledDueMs_.store(0); scheduledDelayMs_.store(delayMs); scheduled_.store(2);
}
void Claw::cancelScheduled() { scheduled_.store(0); scheduledDueMs_.store(0); }
bool Claw::scheduledPending() const { return scheduled_.load() != 0; }
bool Claw::service(std::uint32_t nowMs) {
    const int what = scheduled_.load();
    if (what == 0) return false;
    std::uint32_t due = scheduledDueMs_.load();
    if (due == 0) { // first service after the call: the clock starts here (<= 5 ms late)
        due = nowMs + scheduledDelayMs_.load();
        if (due == 0) due = 1;
        scheduledDueMs_.store(due);
    }
    if (std::int32_t(nowMs - due) < 0) return false;
    scheduled_.store(0); scheduledDueMs_.store(0);
    command(what == 1 ? ClawPosition::Open : ClawPosition::Closed);
    return true;
}

void Claw::beginDriverControl(bool bHeld) {
    cancelScheduled();
    driverTask_.store(pros::c::task_get_current());
    auto previous = intent_.load();
    do {
        // A queued automatic open that has not reached the valve must not be
        // promoted to an ordinary command by driver takeover.
        const auto position = (previous & automaticBit) ?
            ((previous & previousOpenBit) ? openBit : 0) : (previous & openBit);
        const auto desired = nextRevision(previous) | position | (bHeld ? bHeldBit : 0);
        if (intent_.compare_exchange_weak(previous, desired)) return;
    } while (true);
}
void Claw::beginAutonomousControl() {
    cancelScheduled();
    driverTask_.store(nullptr);
    auto previous = intent_.load();
    do {
        const auto position = (previous & automaticBit) ?
            ((previous & previousOpenBit) ? openBit : 0) : (previous & openBit);
        const auto desired = nextRevision(previous) | position;
        if (intent_.compare_exchange_weak(previous, desired)) return;
    } while (true);
}
bool Claw::updateDriverInput(bool enabled, bool bHeld) {
    auto previous = intent_.load();
    do {
        if (!callerOwnsCommands()) return false;
        const bool pressed = bHeld && !(previous & bHeldBit);
        const bool toggle = enabled && pressed;
        auto desired = (previous & ~bHeldBit) | (bHeld ? bHeldBit : 0);
        if (toggle) desired = nextRevision(previous) | (desired & bHeldBit) | ((previous ^ openBit) & openBit);
        if (intent_.compare_exchange_weak(previous, desired)) return toggle;
    } while (true);
}
std::uint32_t Claw::armAutomaticRelease() {
    if (!config_.enabled) return 0;
    if (!robot::autonomousEnabled() || driverTask_.load()) return 0;
    cancelScheduled(); // This newer height event supersedes an older timed action.
    auto previous = intent_.load();
    do {
        if (!robot::autonomousEnabled() || driverTask_.load()) return 0;
        const auto position = (previous & automaticBit) ?
            ((previous & previousOpenBit) ? openBit : 0) : (previous & openBit);
        const auto desired = nextRevision(previous) | (previous & bHeldBit) | position | armedBit;
        if (intent_.compare_exchange_weak(previous, desired)) return desired;
    } while (true);
}
bool Claw::automaticReleaseCurrent(std::uint32_t ticket) const {
    return ticket != 0 && (ticket & armedBit) && intent_.load() == ticket &&
           !driverTask_.load() && robot::autonomousEnabled();
}
bool Claw::openAutomaticRelease(std::uint32_t ticket) {
    if (!automaticReleaseCurrent(ticket)) return false;
    const auto desired = nextRevision(ticket) | (ticket & bHeldBit) | openBit | automaticBit |
                         ((ticket & openBit) ? previousOpenBit : 0);
    return intent_.compare_exchange_strong(ticket, desired);
}
bool Claw::automaticReleaseQueued(std::uint32_t ticket) const {
    if (ticket == 0 || !(ticket & armedBit) || !robot::autonomousEnabled() || driverTask_.load()) return false;
    const auto queued = nextRevision(ticket) | (ticket & bHeldBit) | openBit | automaticBit |
                        ((ticket & openBit) ? previousOpenBit : 0);
    const auto current = intent_.load();
    // The writer retires cancellation before publishing its acknowledgement.
    // That exact same-revision intermediate state is still awaiting the ack,
    // not a superseding command. Explicit commands always advance the revision.
    return current == queued || current == (queued & ~(automaticBit | previousOpenBit));
}
bool Claw::automaticReleaseApplied(std::uint32_t ticket) const {
    if (ticket == 0 || !(ticket & armedBit)) return false;
    const auto queued = nextRevision(ticket) | (ticket & bHeldBit) | openBit | automaticBit |
                        ((ticket & openBit) ? previousOpenBit : 0);
    return appliedAutomaticIntent_.load() == queued;
}
void Claw::cancelAutomaticRelease(std::uint32_t ticket) {
    if (ticket == 0 || !(ticket & armedBit)) return;
    auto previous = ticket;
    const auto desired = nextRevision(ticket) | (ticket & (openBit | bHeldBit));
    if (intent_.compare_exchange_strong(previous, desired)) return;
    previous = nextRevision(ticket) | (ticket & bHeldBit) | openBit | automaticBit |
               ((ticket & openBit) ? previousOpenBit : 0);
    const auto cancelled = nextRevision(previous) | (ticket & (openBit | bHeldBit));
    intent_.compare_exchange_strong(previous, cancelled);
}
void Claw::cancelAutomaticRelease() {
    auto previous = intent_.load();
    while (previous & (armedBit | automaticBit)) {
        const auto position = (previous & automaticBit) ?
            ((previous & previousOpenBit) ? openBit : 0) : (previous & openBit);
        const auto desired = nextRevision(previous) | (previous & bHeldBit) | position;
        if (intent_.compare_exchange_weak(previous, desired)) return;
    }
}
void Claw::serviceOutput() {
    if (!valve_) return;
    auto command = intent_.load();
    if (command & (armedBit | automaticBit)) {
        // Recheck at the sole hardware writer, not merely when the sampler
        // publishes a release. Mode entry or explicit commands win by CAS.
        if (!robot::autonomousEnabled() || driverTask_.load()) {
            const auto position = (command & automaticBit) ?
                ((command & previousOpenBit) ? openBit : 0) : (command & openBit);
            const auto desired = nextRevision(command) | (command & bHeldBit) | position;
            intent_.compare_exchange_strong(command, desired);
            return;
        }
    }
    // Only this persistent task touches runtime valve output. If a newer
    // command arrives during the device call, its state remains queued and is
    // serviced on the next tick; callbacks cannot strand an output mutex.
    if (intent_.load() != command) return;
    const auto position = (command & openBit) ? ClawPosition::Open : ClawPosition::Closed;
    if (position != appliedPosition_) {
        if (valve_->set_value(position == ClawPosition::Closed ? config_.closedValue : !config_.closedValue) != 1)
            return;
        appliedPosition_ = position;
    }
    if (command & automaticBit) {
        const auto queued = command;
        const auto applied = command & ~(automaticBit | previousOpenBit);
        // Retire the cancellable flag BEFORE acknowledging. Once a waiter
        // succeeds, a following lift stop must not restore the old jaw state.
        if (intent_.compare_exchange_strong(command, applied)) appliedAutomaticIntent_.store(queued);
    }
}
void Claw::outputTask(void* context) {
    auto& claw = *static_cast<Claw*>(context);
    auto wake = pros::c::millis();
    while (true) {
        claw.serviceOutput();
        pros::c::task_delay_until(&wake, 10);
    }
}
} // namespace robot::subsystems
