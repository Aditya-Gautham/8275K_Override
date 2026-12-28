#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>

namespace drive_motor_bench {
inline constexpr int driveMv = 10500;
inline constexpr uint32_t rampMs = 400, holdMs = 5000, sampleMs = 100;
inline constexpr uint32_t totalMs = rampMs + holdMs;

enum class Status { None, Running, Complete, Cancelled, MotorFault, OutputFault };
inline const char* statusName(Status status) {
    switch (status) {
        case Status::Running: return "RUNNING";
        case Status::Complete: return "COMPLETE";
        case Status::Cancelled: return "CANCELLED";
        case Status::MotorFault: return "MOTOR FAULT";
        case Status::OutputFault: return "OUTPUT FAULT";
        default: return "NOT RUN";
    }
}

// Called by the output owner, not by the sampling/reporting code.
constexpr int commandMv(uint32_t elapsed, bool permitted) {
    if (!permitted || elapsed >= totalMs) return 0;
    if (elapsed >= rampMs) return driveMv;
    constexpr int startMv = 2500;
    return startMv + (driveMv - startMv) * int(elapsed) / int(rampMs);
}

struct Reading {
    float rpm, mA, volts, tempC;
    uint32_t faults;
    bool valid;
};
struct Motor {
    unsigned samples = 0;
    float rpmSum = 0, currentSum = 0, voltSum = 0, peakMa = 0;
    float startC = NAN, maxC = NAN;
    uint32_t faults = 0;
    bool readFailed = false;

    void observe(Reading sample, bool plateau) {
        faults |= sample.faults;
        if (!sample.valid) { readFailed = true; return; }
        if (!std::isfinite(startC)) startC = maxC = sample.tempC;
        maxC = std::max(maxC, sample.tempC);
        if (!plateau) return;
        ++samples;
        rpmSum += sample.rpm; currentSum += sample.mA; voltSum += sample.volts;
        peakMa = std::max(peakMa, sample.mA);
    }
    float meanRpm() const { return samples ? rpmSum / samples : NAN; }
    float meanMa() const { return samples ? currentSum / samples : NAN; }
    float meanV() const { return samples ? voltSum / samples : NAN; }
};
struct Report {
    Status status = Status::None;
    std::array<Motor, 6> motors{}; // Left F/M/B, right F/M/B.
    int batteryMv = 0;
};

constexpr bool middle(unsigned i) { return i % 3 == 1; }
// Relative screening only. Never mix the 5.5 W middle motors with the 11 W motors.
inline const char* hint(const Report& report, unsigned i) {
    const auto& motor = report.motors[i];
    if (motor.faults) return "FAULT";
    if (motor.readFailed) return "READ ERR";
    if (!motor.samples) return "--";
    if (motor.meanRpm() < 0) return "REVERSE";
    if (report.status != Status::Complete || motor.samples < 3) return "--";
    for (unsigned j = 0; j < report.motors.size(); ++j) {
        const auto& peer = report.motors[j];
        if (j == i || middle(j) != middle(i) || peer.samples < 3 || peer.faults || peer.readFailed) continue;
        if ((peer.meanRpm() > 20 && motor.meanRpm() < 0.7f * peer.meanRpm()) ||
            (motor.meanMa() > 1.75f * peer.meanMa() + 150) ||
            (peer.meanMa() >= 200 && motor.peakMa < 0.25f * peer.meanMa())) return "CHECK";
    }
    return "--";
}
} // namespace drive_motor_bench
