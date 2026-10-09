#include "robot/distance_odom.hpp"

#include <cmath>

#include "lemlib/chassis/odom.hpp"
#include "robot/navigation_gate.hpp"
#include "pros/error.h"
#include "pros/rtos.hpp"

namespace {
constexpr float DEG_TO_RAD = M_PI / 180.0f;
constexpr float STEP_S = cfg::kalman::UPDATE_PERIOD_MS / 1000.0f;
// stationary thresholds for isStationary()
constexpr float STATIONARY_SPEED = 1.0f; // in/s
constexpr float STATIONARY_OMEGA = 5.0f; // deg/s
} // namespace

DistanceOdom::DistanceOdom(pros::Imu* imu, pros::MotorGroup* leftMotors,
                           pros::MotorGroup* rightMotors,
                           pros::Distance* const sensorArr[cfg::DS_COUNT])
    : imu(imu),
      left(leftMotors),
      right(rightMotors) {
    for (int i = 0; i < cfg::DS_COUNT; i++) sensors[i] = sensorArr[i];
}

float DistanceOdom::motorGroupInches(pros::MotorGroup* group) const {
    // average every healthy encoder in the group, in output-wheel inches.
    // NOTE: these ports run in ROTATIONS mode — LemLib's motor TrackingWheel
    // constructor sets that device-wide on the tracking groups, and start()
    // re-asserts it so we never mix units.
    const std::vector<double> positions = group->get_position_all(); // motor rotations
    double sum = 0;
    int n = 0;
    for (double p : positions) {
        if (p == PROS_ERR_F || std::isinf(p) || std::isnan(p)) continue;
        sum += p;
        n++;
    }
    if (n == 0) return 0;
    const float motorRot = float(sum / n);
    const float gearRatio = cfg::DRIVE_WHEEL_RPM / cfg::MOTOR_CARTRIDGE_RPM;
    return motorRot * gearRatio * float(M_PI) * cfg::DRIVE_WHEEL_DIAMETER;
}

float DistanceOdom::rawHeading() const {
    const double rot = imu->get_rotation() * cfg::IMU_SCALE; // deg, clockwise positive (compass-style)
    if (rot == PROS_ERR_F || std::isinf(rot) || std::isnan(rot)) return prevHeadingDeg;
    return float(rot) + headingOffset;
}

void DistanceOdom::step() {
    // --- gather inputs outside the lock ------------------------------------
    const float leftIn = motorGroupInches(left);
    const float rightIn = motorGroupInches(right);

    mutex.take(TIMEOUT_MAX);
    const float heading = rawHeading();
    if (!primed) {
        prevLeftIn = leftIn;
        prevRightIn = rightIn;
        prevHeadingDeg = heading;
        primed = true;
        mutex.give();
        return;
    }

    // --- PREDICT: dead reckon from drive encoders + IMU ---------------------
    const float dL = leftIn - prevLeftIn;
    const float dR = rightIn - prevRightIn;
    const float dDist = (dL + dR) / 2.0f; // centerline arc length
    const float dHeadingDeg = heading - prevHeadingDeg;
    const float dHeading = dHeadingDeg * DEG_TO_RAD;
    prevLeftIn = leftIn;
    prevRightIn = rightIn;
    prevHeadingDeg = heading;

    // chord-length correction for arcs (same model LemLib odom uses)
    const float localY = (std::fabs(dHeading) < 1e-6f) ? dDist
                                                       : 2.0f * std::sin(dHeading / 2.0f) * (dDist / dHeading);
    const float avgHeading = (heading - dHeadingDeg / 2.0f) * DEG_TO_RAD;
    x += localY * std::sin(avgHeading);
    y += localY * std::cos(avgHeading);

    // grow uncertainty: driving slips, turning scrubs
    const float q = cfg::kalman::BASE_NOISE +
                    std::pow(cfg::kalman::DIST_NOISE * dDist, 2.0f) +
                    std::pow(cfg::kalman::TURN_NOISE * dHeadingDeg, 2.0f);
    px += q;
    py += q;

    // speed EMAs for the stationary check
    speedEma = 0.9f * speedEma + 0.1f * (dDist / STEP_S);
    omegaEma = 0.9f * omegaEma + 0.1f * (dHeadingDeg / STEP_S);

    // --- CORRECT: one 1-D Kalman update per validated wall reading ----------
    for (int i = 0; i < cfg::DS_COUNT; i++) {
        SensorDiag& sd = diag[i];
        sd.obs = wallloc::observe(cfg::DISTANCE_SENSORS[i], sensors[i], x, y, heading,
                                  cfg::TRACK_MAX_INCIDENCE);
        sd.accepted = false;
        sd.innovation = 0;
        if (sd.obs.status == wallloc::Status::Disabled) continue;
        sd.nAttempted++;
        if (!sd.obs.ok()) continue;

        float& axis = sd.obs.isX ? x : y;
        float& P = sd.obs.isX ? px : py;
        const float R = sd.obs.sigma * sd.obs.sigma;
        const float innov = sd.obs.value - axis;
        sd.innovation = innov;

        // innovation gate: reject wild disagreements (robot/Cup/Pin in the
        // beam). The sqrt term keeps the gate wide while P is unconverged.
        const float gate = std::fmax(cfg::kalman::GATE_FLOOR,
                                     cfg::kalman::GATE_SIGMA * std::sqrt(P + R));
        if (std::fabs(innov) > gate) continue;

        const float K = P / (P + R);
        axis += K * innov;
        P *= (1.0f - K);
        sd.accepted = true;
        sd.nAccepted++;
    }

    // --- divergence vs pod odometry ----------------------------------------
    const lemlib::Pose pods = lemlib::getPose();
    div.dx = x - pods.x;
    div.dy = y - pods.y;
    div.dist = std::sqrt(div.dx * div.dx + div.dy * div.dy);
    div.maxDist = std::fmax(div.maxDist, div.dist);
    divSumSq += double(div.dist) * double(div.dist);
    divN++;
    div.rms = float(std::sqrt(divSumSq / double(divN)));

    mutex.give();
}

void DistanceOdom::taskEntry(void* self) {
    DistanceOdom* odom = static_cast<DistanceOdom*>(self);
    while (true) {
        odom->step();
        pros::delay(cfg::kalman::UPDATE_PERIOD_MS);
    }
}

void DistanceOdom::start() {
    // pin the tracking encoders to rotations (see motorGroupInches)
    left->set_encoder_units_all(pros::E_MOTOR_ENCODER_ROTATIONS);
    right->set_encoder_units_all(pros::E_MOTOR_ENCODER_ROTATIONS);
    if (task == nullptr) task = new pros::Task(taskEntry, this, "distance-odom");
}

void DistanceOdom::setPose(float newX, float newY, float thetaDeg) {
    mutex.take(TIMEOUT_MAX);
    x = newX;
    y = newY;
    const double rot = imu->get_rotation() * cfg::IMU_SCALE; // same correction as LemLib odom
    if (rot != PROS_ERR_F && !std::isinf(rot) && !std::isnan(rot))
        headingOffset = thetaDeg - float(rot);
    prevHeadingDeg = thetaDeg;
    px = py = 0.25f; // trust a deliberate reset to ~0.5"
    mutex.give();
}

void DistanceOdom::syncToPods() {
    const lemlib::Pose pods = lemlib::getPose();
    setPose(pods.x, pods.y, pods.theta);
}

int DistanceOdom::snapToWalls(uint8_t mask) {
    if (!robot::wallResetsConfigured()) return 0;
    mutex.take(TIMEOUT_MAX);
    const float sx = x, sy = y, heading = prevHeadingDeg;
    mutex.give();

    float sumW[2] = {0, 0}, sumWV[2] = {0, 0};
    for (int i = 0; i < cfg::DS_COUNT; i++) {
        if (!(mask & wallloc::maskOf(i))) continue;
        wallloc::Observation o = wallloc::observeMedian(cfg::DISTANCE_SENSORS[i], sensors[i], sx,
                                                        sy, heading, cfg::RESET_MAX_INCIDENCE);
        if (!o.ok()) continue;
        const float w = 1.0f / (o.sigma * o.sigma);
        const int axis = o.isX ? 0 : 1;
        sumW[axis] += w;
        sumWV[axis] += w * o.value;
    }

    mutex.take(TIMEOUT_MAX);
    int corrected = 0;
    if (sumW[0] > 0) {
        x = sumWV[0] / sumW[0];
        px = 1.0f / sumW[0];
        corrected++;
    }
    if (sumW[1] > 0) {
        y = sumWV[1] / sumW[1];
        py = 1.0f / sumW[1];
        corrected++;
    }
    mutex.give();
    return corrected;
}

lemlib::Pose DistanceOdom::getPose() {
    mutex.take(TIMEOUT_MAX);
    const lemlib::Pose pose(x, y, prevHeadingDeg);
    mutex.give();
    return pose;
}

DistanceOdom::Divergence DistanceOdom::getDivergence() {
    mutex.take(TIMEOUT_MAX);
    const Divergence d = div;
    mutex.give();
    return d;
}

DistanceOdom::SensorDiag DistanceOdom::getDiag(int sensorId) {
    mutex.take(TIMEOUT_MAX);
    const SensorDiag d = diag[sensorId];
    mutex.give();
    return d;
}

float DistanceOdom::getVariance() {
    mutex.take(TIMEOUT_MAX);
    const float p = (px + py) / 2.0f;
    mutex.give();
    return p;
}

bool DistanceOdom::isStationary() {
    mutex.take(TIMEOUT_MAX);
    const bool still = std::fabs(speedEma) < STATIONARY_SPEED && std::fabs(omegaEma) < STATIONARY_OMEGA;
    mutex.give();
    return still;
}

void DistanceOdom::resetStats() {
    mutex.take(TIMEOUT_MAX);
    div = Divergence {};
    divSumSq = 0;
    divN = 0;
    for (SensorDiag& d : diag) {
        d.nAccepted = 0;
        d.nAttempted = 0;
    }
    mutex.give();
}
