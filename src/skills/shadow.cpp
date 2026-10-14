#include "skills/shadow.hpp"

#include <cmath>
#include "main.h"
#include "robot/field.hpp"
#include "robot/navigation_gate.hpp"
#include "robot/wall_localizer.hpp"
#include "pros/error.h"

namespace skills_localization::shadow {
namespace {
constexpr double pi = 3.14159265358979323846;
constexpr double radians = pi / 180;
constexpr std::uint32_t rangePeriodMs = 50; // no repeated 10 ms weighting
pros::Mutex mutex;
Snapshot published;
Pose requestedStart;
bool resetRequested = false;

void publish(const Snapshot& value) {
    mutex.take(TIMEOUT_MAX);
    published = value;
    mutex.give();
}

void task() {
    Ekf filter; // private, hardware-independent math object
    bool primed = false, fault = false, haveStart = false;
    double previousVertical = 0, previousHorizontal = 0, previousHeading = 0;
    std::uint32_t previousMs = 0, rangeMs = 0, wake = pros::millis();
    Snapshot output;
    while (true) {
        Pose start;
        bool explicitReset;
        mutex.take(TIMEOUT_MAX);
        explicitReset = resetRequested;
        start = requestedStart;
        resetRequested = false;
        mutex.give();
        if (explicitReset) {
            primed = false;
            fault = !filter.reset(start);
            haveStart = !fault;
        }
        if (!robot::odometryReady() || !cfg::PODS_INSTALLED) {
            if (primed) fault = true;
            output.status = fault ? Status::SensorFault : Status::WaitingForOdometry;
            output.usableRanges = 0;
            publish(output);
            pros::Task::delay_until(&wake, 10);
            continue;
        }
        // Read total pod displacement directly so PROS error sentinels are
        // checked before conversion. Same signed ports/diameter as LemLib.
        const auto verticalRaw = verticalEnc.get_position();
        const auto horizontalRaw = horizontalEnc.get_position();
        const double headingRaw = imu.get_rotation();
        const std::uint32_t now = pros::millis();
        const bool healthy = verticalRaw != PROS_ERR && horizontalRaw != PROS_ERR &&
            headingRaw != PROS_ERR_F && std::isfinite(headingRaw) &&
            verticalEnc.is_installed() && horizontalEnc.is_installed();
        if (!healthy || (primed && now - previousMs > 100)) fault = true;
        if (fault) {
            output.status = Status::SensorFault;
            output.usableRanges = 0;
            publish(output); // last estimate explicitly stale, never displayed as live
            pros::Task::delay_until(&wake, 10);
            continue;
        }
        const double vertical = verticalRaw * cfg::POD_WHEEL_DIAMETER * pi / 36000;
        const double horizontal = horizontalRaw * cfg::POD_WHEEL_DIAMETER * pi / 36000;
        const double heading = headingRaw * cfg::IMU_SCALE * radians;
        if (!primed) {
            if (!haveStart) {
                const auto raw = chassis.getPose(); // read once, never feed back
                fault = !filter.reset({raw.x, raw.y, raw.theta * radians});
                haveStart = !fault;
            }
            previousVertical = vertical;
            previousHorizontal = horizontal;
            previousHeading = heading;
            previousMs = now;
            rangeMs = now;
            primed = !fault;
        } else if (now != previousMs) {
            const double dt = (now - previousMs) / 1000.0;
            const Motion movement = podMotion(vertical - previousVertical,
                horizontal - previousHorizontal, heading - previousHeading,
                cfg::VERTICAL_POD_OFFSET, cfg::HORIZONTAL_POD_OFFSET, dt);
            // Reject implausible encoder resets/jumps, not ordinary driving.
            // These checks only fault shadow diagnostics; they cannot gate motors.
            if (std::hypot(movement.forward, movement.right) > 200 * dt ||
                std::fabs(movement.turn) > 20 * dt || !filter.predict(movement)) fault = true;
            previousVertical = vertical;
            previousHorizontal = horizontal;
            previousHeading = heading;
            previousMs = now;
        }
        output.status = fault ? Status::SensorFault : Status::Predicting;
        output.usableRanges = 0;
        if (!fault && now - rangeMs >= rangePeriodMs && robot::wallResetsConfigured()) {
            rangeMs = now; // no catch-up reads
            for (int i = 0; i < cfg::DS_COUNT; ++i) {
                const auto pose = filter.estimate().pose;
                const auto& mount = cfg::DISTANCE_SENSORS[i];
                auto* sensor = robot::distanceSensor(i);
                if (!sensor || !sensor->is_installed()) continue;
                const auto confidence = sensor->get_confidence();
                if (confidence == PROS_ERR || confidence < cfg::DISTANCE_MIN_CONFIDENCE) continue;
                // Keep existing confidence/incidence/field-obstruction checks.
                // Observe once; use its original range, NOT its inverted X/Y.
                const auto observation = wallloc::observe(mount, sensor,
                    pose.x, pose.y, pose.heading / radians, cfg::TRACK_MAX_INCIDENCE);
                if (!observation.ok()) continue;
                ++output.usableRanges;
                const auto result = filter.correctRange(observation.measured, observation.sigma,
                    {mount.x, mount.y, mount.angle * radians},
                    {-field::HALF, field::HALF, -field::HALF, field::HALF});
                if (result == RangeResult::Accepted) output.status = Status::Correcting;
            }
        }
        output.estimate = filter.estimate();
        if (!output.estimate.valid) { fault = true; output.status = Status::SensorFault; }
        if (!fault) output.updatedMs = now;
        publish(output);
        pros::Task::delay_until(&wake, 10);
    }
}
} // namespace

void start() { static pros::Task worker(task, "skills-ekf-shadow"); }
Snapshot snapshot() {
    mutex.take(TIMEOUT_MAX);
    const Snapshot copy = published;
    mutex.give();
    return copy;
}
void reset(Pose absoluteStart) {
    mutex.take(TIMEOUT_MAX);
    requestedStart = absoluteStart;
    resetRequested = true;
    mutex.give();
}
} // namespace skills_localization::shadow
