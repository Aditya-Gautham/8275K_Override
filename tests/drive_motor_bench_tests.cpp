#include <atomic>
#include <cassert>
#include <cstring>
#include "robot/drive_motor_bench.hpp"

namespace {
using BenchStatus = drive_motor_bench::Status;
constexpr int PROS_SUCCESS = 1;
uint32_t now = 0;
bool enabledAuton = true, fieldConnected = true;
std::atomic<bool> busy{true}, driverOwner{false}, handoffFault{false};
std::atomic<uint32_t> workerToken{1}, benchStartMs{0};
std::atomic<BenchStatus> benchOutput{BenchStatus::None};
struct {
    unsigned id = 1;
    bool matches(unsigned token) const { return token == id; }
} generation;
struct DriveSide {
    int mv = 0;
    bool reject = false;
    int move_voltage(int voltage) { mv = voltage; return reject ? -1 : PROS_SUCCESS; }
} leftMotors, rightMotors;
void zeroLocked() { leftMotors.mv = rightMotors.mv = 0; }
}
namespace robot { bool fieldAutonomousEnabled() { return enabledAuton; } }
namespace pros {
uint32_t millis() { return now; }
namespace competition { bool is_connected() { return fieldConnected; } }
}
namespace {
#include "motor_bench_output_under_test.inc"

void arm() {
    now = 1000;
    benchStartMs = now;
    benchOutput = BenchStatus::Running;
}
void verifyOutput() {
    using namespace drive_motor_bench;
    arm();
    assert(benchFieldEnabled() && driveBenchOutputTick());
    assert(leftMotors.mv == 2500 && rightMotors.mv == 2500);
    now += rampMs;
    assert(driveBenchOutputTick() && leftMotors.mv == 10500 && rightMotors.mv == 10500);
    now += holdMs - 1;
    assert(driveBenchOutputTick());
    ++now;
    assert(!driveBenchOutputTick() && benchOutput == BenchStatus::Complete);
    assert(leftMotors.mv == 0 && rightMotors.mv == 0);

    // Losing any gate cuts power, and restoring the gate does not rearm.
    const auto denied = [&] {
        assert(!driveBenchOutputTick() && benchOutput == BenchStatus::Cancelled);
        assert(leftMotors.mv == 0 && rightMotors.mv == 0);
    };
    arm(); assert(driveBenchOutputTick()); enabledAuton = false; denied();
    enabledAuton = true; denied();
    arm(); assert(driveBenchOutputTick()); fieldConnected = false; denied();
    fieldConnected = true; denied();
    arm(); assert(driveBenchOutputTick()); ++generation.id; denied();
    workerToken = generation.id; denied();
    arm(); assert(driveBenchOutputTick()); driverOwner = true; denied();
    driverOwner = false; denied();
    arm(); assert(driveBenchOutputTick()); handoffFault = true; denied();
    handoffFault = false; denied();

    arm();
    rightMotors.reject = true;
    assert(!driveBenchOutputTick() && benchOutput == BenchStatus::OutputFault);
    assert(leftMotors.mv == 0 && rightMotors.mv == 0);
}
void verifyReport() {
    using namespace drive_motor_bench;
    Report report;
    report.status = Status::Complete;
    for (unsigned i = 0; i < report.motors.size(); ++i) {
        auto& m = report.motors[i];
        m.observe({0, 0, 0, 21, 0, true}, false);
        m.observe({50, 900, 4, 25, 0, true}, false);
        for (float mA : {230, 250, 300})
            m.observe({middle(i) ? 210.f : 540.f, mA, 10, 26, 0, true}, true);
        assert(m.startC == 21 && m.maxC == 26 && m.peakMa == 300 && m.meanMa() == 260 && m.meanV() == 10);
    }
    assert(std::strcmp(hint(report, 1), "--") == 0); // 5.5 W RPM is not compared to 11 W RPM.
    auto& slow = report.motors[0];
    slow.rpmSum = slow.samples * 200;
    assert(std::strcmp(hint(report, 0), "CHECK") == 0);
    slow.observe({0, 0, 0, 0, 0, false}, true);
    assert(slow.samples == 3 && std::strcmp(hint(report, 0), "READ ERR") == 0);
    slow.observe({0, 0, 0, 23, 2, true}, false);
    assert(std::strcmp(hint(report, 0), "FAULT") == 0);
    // A gear-coupled motor can be spun at normal RPM by its neighbors.
    report.motors[2].peakMa = 10;
    report.motors[2].currentSum = 30;
    assert(std::strcmp(hint(report, 2), "CHECK") == 0);
}
}
int main() {
    verifyOutput();
    verifyReport();
}
