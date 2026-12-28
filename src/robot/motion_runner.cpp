#include "robot/motion_runner.hpp"
#include <algorithm>
#include <array>
#include <cstdio>
#include <cstring>
#include "main.h"
#include "robot/drive_motor_bench.hpp"
#include "robot/motion_log.hpp"
#include "robot/screen_ui.hpp"
#include "robot/auton_geometry.hpp"
#include "robot/motion_chaining.hpp"
#include "robot/superstructure.hpp"

namespace motiontest {
void executeScriptMotion(MotionRequest request); // Match the definition's namespace below.
namespace {
pros::Mutex stateLock; // acquired only by persistent tasks, never competition callbacks
Generation generation;
Activity busy;
std::atomic<bool> driverOwner{false}, handoffFault{false};
std::atomic<bool> runStopped{false}; // Accepted/zero-output acknowledgement, independent of accuracy.
std::atomic<std::uint32_t> workerToken{0};
std::atomic<unsigned> runStart{0};
std::atomic<int> driverThrottle{0}, driverTurn{0};
std::atomic<unsigned> driverUpdated{0};
std::atomic<bool> outputZero{true};
std::atomic<std::uint32_t> zeroGeneration{0};
std::atomic<unsigned> commandVersion{0}, zeroCommandAck{0};
pros::task_t workerHandle = nullptr;
Results table;
struct Job {
    char name[48]{};
    Pose seed{};
    MotionRequest steps[motion_config::maxSteps]{};
    int count = 0;
    TimeoutPolicy policy = TimeoutPolicy::Continue;
    std::uint32_t token = 0;
    void (*routine)() = nullptr;
    bool motorBench = false;
} job;
using BenchStatus = drive_motor_bench::Status;
std::atomic<BenchStatus> benchOutput{BenchStatus::None};
std::atomic<uint32_t> benchStartMs{0};
drive_motor_bench::Report benchReport; // stateLock-owned; copied after the motors stop.
bool executingRequest = false, scriptAborted = false; // worker-only, never callback-owned
// Direct-call routes run on their own task ("script"); the worker executes the
// motions it posts. One request slot: the script never posts while one is
// pending or executing, so the slot is stable while the worker copies it.
pros::task_t scriptHandle = nullptr;
std::atomic<bool> scriptFinished{false}, scriptPending{false}, scriptExecuting{false};
std::atomic<bool> scriptAsync{false}; // asyncMotions(true): motion calls return at once
MotionRequest scriptRequest;
bool chainNext = false; // One-shot script opt-in; reset for every autonomous job.
ChainHandoff chainHandoff; // stateLock-owned; output task enforces the handoff deadline.
struct Control {
    MotionRequest request{};
    float positionError = NAN, headingError = NAN, left = 0, right = 0;
    Exit exit = Exit::Running;
    int step = -1;
} control;
bool autonomousEnabled() { return robot::autonomousEnabled(); } // field or SELECT-tab test run
Pose pose() { const auto p = chassis.getPose(); return {p.x, p.y, p.theta}; }
bool workerThread() { return pros::c::task_get_current() == workerHandle; }
bool scriptThread() { return scriptHandle != nullptr && pros::c::task_get_current() == scriptHandle; }
bool onRunThread() { return workerThread() || scriptThread(); } // either side of a direct-call route
void zeroLocked() { leftMotors.move(0); rightMotors.move(0); }
bool benchFieldEnabled() { return robot::fieldAutonomousEnabled() && pros::competition::is_connected(); }
bool benchPermitted() {
    return benchFieldEnabled() && busy.load() && generation.matches(workerToken.load()) &&
           !driverOwner.load() && !handoffFault.load();
}
void finishBench(BenchStatus status) {
    auto expected = BenchStatus::Running;
    benchOutput.compare_exchange_strong(expected, status);
}
bool driveBenchOutputTick() {
    const bool permitted = benchPermitted();
    const int mv = drive_motor_bench::commandMv(pros::millis() - benchStartMs.load(), permitted);
    if (!mv || benchOutput.load() != BenchStatus::Running) {
        zeroLocked();
        finishBench(permitted ? BenchStatus::Complete : BenchStatus::Cancelled);
        return false;
    }
    const bool leftOk = leftMotors.move_voltage(mv) == PROS_SUCCESS;
    const bool rightOk = rightMotors.move_voltage(mv) == PROS_SUCCESS;
    if (leftOk && rightOk) return true;
    zeroLocked();
    finishBench(BenchStatus::OutputFault);
    return false;
}
int benchDrivePort(unsigned i) {
    return i < 3 ? cfg::LEFT_MOTOR_PORTS[i] : cfg::RIGHT_MOTOR_PORTS[i - 3];
}
bool sampleBench(drive_motor_bench::Report& report, bool plateau) {
    bool healthy = true;
    for (unsigned i = 0; i < report.motors.size(); ++i) {
        const auto port = std::abs(benchDrivePort(i));
        const int sign = benchDrivePort(i) < 0 ? -1 : 1;
        const auto rpm = pros::c::motor_get_actual_velocity(port);
        const auto mA = pros::c::motor_get_current_draw(port);
        const auto mV = pros::c::motor_get_voltage(port);
        const auto temp = pros::c::motor_get_temperature(port);
        const auto faults = pros::c::motor_get_faults(port);
        const bool valid = std::isfinite(rpm) && rpm != PROS_ERR && mA >= 0 && mA != PROS_ERR &&
                           mV != PROS_ERR && std::isfinite(temp) && temp != PROS_ERR && faults != PROS_ERR;
        report.motors[i].observe({float(sign * rpm), float(mA), (sign * float(mV)) / 1000.0f, float(temp),
                                 faults != PROS_ERR ? faults : 0u, valid}, plateau);
        constexpr auto severe = pros::E_MOTOR_FAULT_MOTOR_OVER_TEMP | pros::E_MOTOR_FAULT_DRIVER_FAULT |
                                pros::E_MOTOR_FAULT_DRV_OVER_CURRENT;
        healthy &= valid && !(faults & severe);
    }
    return healthy;
}
void runBenchJob() {
    using namespace drive_motor_bench;
    Report report;
    report.status = BenchStatus::Running;
    ui::publishMotorBench(report);
    ui::setTab(ui::TAB_MOTORS);
    stopOutput(); // Acknowledge zero before either side receives a bench command.
    report.batteryMv = pros::battery::get_voltage();
    if (!benchPermitted()) report.status = BenchStatus::Cancelled;
    else if (!sampleBench(report, false)) report.status = BenchStatus::MotorFault;
    else {
        const auto start = pros::millis();
        benchStartMs.store(start);
        benchOutput.store(BenchStatus::Running);
        auto sampledAt = start;
        while (benchOutput.load() == BenchStatus::Running) {
            const auto now = pros::millis();
            if (!benchPermitted()) finishBench(BenchStatus::Cancelled);
            else if (now - start >= totalMs + 50) finishBench(BenchStatus::OutputFault);
            else if (now - start < totalMs && now - sampledAt >= sampleMs) {
                sampledAt = now;
                // Exclude the first 100 ms after the ramp from steady readings.
                if (!sampleBench(report, now - start >= rampMs + sampleMs))
                    finishBench(BenchStatus::MotorFault);
            }
            pros::delay(10);
        }
        report.status = benchOutput.load();
    }
    stopOutput();
    if (handoffFault.load()) report.status = BenchStatus::OutputFault;
    stateLock.take(); benchReport = report; stateLock.give();
    ui::publishMotorBench(report);
    runStopped.store(!handoffFault.load() && outputZero.load());
}
void saveRow(int i, MotionResult row) {
    stateLock.take();
    table.rows[i] = row;
    stateLock.give();
    motionlog::result(table.run, i, row);
}
bool pause(unsigned ms) {
    const auto start = pros::millis();
    while (pros::millis() - start < ms) {
        if (!allowed()) return false;
        pros::delay(10);
    }
    return true;
}
bool publishAndWait(std::uint32_t token) {
    if (!autonomousEnabled() || !generation.matches(token)) return false;
    driverOwner.store(false);
    if (!busy.publish()) return false;
    while (busy.load() && autonomousEnabled()) pros::delay(10);
    if (!autonomousEnabled()) cancel();
    return runStopped.load() && autonomousEnabled() && generation.matches(token);
}
void scriptEntry(void*) { job.routine(); scriptFinished.store(true); }
void runRoutineScript() {
    scriptAsync.store(false); scriptPending.store(false); scriptExecuting.store(false); scriptFinished.store(false);
    scriptHandle = pros::c::task_create(scriptEntry, nullptr, TASK_PRIORITY_DEFAULT, TASK_STACK_DEPTH_DEFAULT, "auton-script");
    while (true) {
        // Read `finished` BEFORE `pending`: the route posts its last request
        // before it returns, so a finished route can never hide a pending one.
        const bool finished = scriptFinished.load();
        if (scriptPending.load()) {
            const MotionRequest request = scriptRequest; // script is parked until executing clears
            scriptExecuting.store(true); scriptPending.store(false);
            executeScriptMotion(request);
            scriptExecuting.store(false);
        } else if (finished) break;
        else if (!allowed()) break; // cancelled / disabled: take no more requests
        else pros::delay(2);
    }
    // The route must not outlive the run: a late claw, piston or lift command
    // would fire into disabled or driver. Brief grace, then delete it.
    for (int i = 0; i < 20 && !scriptFinished.load(); ++i) pros::delay(5);
    if (!scriptFinished.load() && scriptHandle) pros::c::task_delete(scriptHandle);
    scriptHandle = nullptr;
    chassis.markMotionInFlight(false); // nothing is in flight
}
void worker() {
    workerHandle = pros::c::task_get_current();
    while (true) {
        if (!busy.take()) { pros::delay(5); continue; }
        runStopped.store(false);
        executingRequest = scriptAborted = false;
        chainNext = false;
        // busy was set by the submitting thread before publishing pending.
        workerToken.store(job.token);
        if (job.motorBench) {
            // Keep the bench data separate from the previous motion's CSV run.
            stateLock.take(); table = {}; control = {}; chainHandoff.clear(); stateLock.give();
            runBenchJob();
            busy.release();
            continue;
        }
        stateLock.take();
        table = {}; control = {}; runStart.store(0);
        chainHandoff.clear();
        std::snprintf(table.name,sizeof(table.name),"%s",job.name);
        table.count = job.count; table.running = true;
        for(int i=0;i<job.count;++i) {
            auto& row=table.rows[i]; row.request=job.steps[i];
            row.gains=gainsFor(row.request.kind, row.request.pidSelector);
            row.steering=motion_config::steering(row.request.pidSelector);
        }
        stateLock.give();
        if (allowed() && !job.routine) chassis.setPose(job.seed.x, job.seed.y, job.seed.heading);
        const auto run = motionlog::begin(job.name, job.seed, job.steps, job.count);
        stateLock.take(); table.run = run; stateLock.give();
        ui::beginDistanceResetRun(run);
        ui::setTab(ui::TAB_RESULTS); // worker survives competition callback removal
        runStart.store(pros::millis());
        if (allowed() && job.routine) runRoutineScript();
        else if (allowed()) {
            for (int i = 0; i < job.count; ++i) {
                if (!allowed()) break;
                stateLock.take();
                table.active = i;
                control.step = i;
                stateLock.give();
                auto row = runMotion(job.steps[i]);
                saveRow(i, row);
                if (!continueAfter(row.exit, job.policy)) break;
                // Capture coast-down without requesting another motor command.
                if (!pause(row.exit == Exit::TimedOut ? motion_config::timeoutPauseMs : 300)) break;
            }
        }
        stopOutput();
        const bool confirmedStopped = !handoffFault.load() && outputZero.load();
        stateLock.take();
        for (int i = 0; i < table.count; ++i) {
            if (table.rows[i].exit == Exit::Pending) {
                table.rows[i].exit = Exit::Skipped;
                motionlog::result(table.run, i, table.rows[i]);
            }
        }
        runStopped.store(confirmedStopped);
        table.active = -1;
        table.running = false;
        control.step = -1;
        stateLock.give();
        motionlog::end(table.run);
        busy.release(); // no motor output or buffer mutation after this acknowledgement
    }
}
void outputs() {
    // Sole nonzero drivetrain writer. Callbacks publish requests, never hold a
    // motor-output mutex that the competition runtime could orphan.
    int heldSide = -1;
    std::array<pros::MotorBrake,3> originalBrake{};
    auto setHeldSide = [&](int wanted) {
        if (wanted == heldSide) return;
        if (heldSide >= 0) {
            auto& motors = heldSide == 0 ? leftMotors : rightMotors;
            for (unsigned i=0;i<originalBrake.size();++i) motors.set_brake_mode(originalBrake[i],i);
        }
        heldSide = wanted;
        if (wanted < 0) return;
        auto& motors = wanted == 0 ? leftMotors : rightMotors;
        for (unsigned i=0;i<originalBrake.size();++i) originalBrake[i] = motors.get_brake_mode(i);
        motors.set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
    };
    while(true) {
        const bool autoMode = autonomousEnabled();
        // Timed route actions run alongside the motion, never in driver.
        if (autoMode) serviceTimed(pros::millis());
        else clearTimed();
        superstructure.serviceClaw();
        bool driving = false;
        if (benchOutput.load() == BenchStatus::Running) {
            setHeldSide(-1);
            driving = driveBenchOutputTick();
        } else if (driverOwner.load() && !busy.load() && !handoffFault.load() && !autoMode &&
            !pros::competition::is_disabled() && pros::millis()-driverUpdated.load() <= 50) {
            setHeldSide(-1);
            if constexpr (DRIVER_SETUP_ALIGNMENT) zeroLocked(); // Enforced by the sole motor writer too.
            else {
                chassis.arcade(driverThrottle.load(),driverTurn.load());
                driving = true;
            }
        } else if (busy.load() && autoMode && generation.matches(workerToken.load()) &&
                   !handoffFault.load() && robot::navigationReady()) {
            float left=0,right=0;
            int lockedSide = -1;
            stateLock.take(); left=control.left; right=control.right;
            if (chainHandoff.expired(pros::millis())) {
                control.left = control.right = left = right = 0;
                chainHandoff.clear();
            }
            if (control.request.kind == Kind::Swing && control.exit == Exit::Running)
                lockedSide = control.request.lockedSide;
            stateLock.give();
            // Recheck after reading: a cancellation cannot publish another command.
            if (generation.matches(workerToken.load()) && autonomousEnabled()) {
                setHeldSide(lockedSide);
                if (lockedSide == 0) { leftMotors.brake(); rightMotors.move(right); }
                else if (lockedSide == 1) { leftMotors.move(left); rightMotors.brake(); }
                else { leftMotors.move(left); rightMotors.move(right); }
                driving = left!=0 || right!=0;
            } else { setHeldSide(-1); zeroLocked(); }
        } else { setHeldSide(-1); zeroLocked(); }
        outputZero.store(!driving);
        if (!driving && heldSide == -1) { // Stop acknowledgement includes brake-mode restoration.
            zeroGeneration.store(generation.current());
            zeroCommandAck.store(commandVersion.load());
        }
        pros::delay(5);
    }
}
void sampler() {
    std::uint32_t wake = pros::millis(), previous = wake, motorAt = wake;
    unsigned previousRun = 0, sequence = 0;
    while (true) {
        const auto now = pros::millis();
        stateLock.take(); const auto currentRun = table.run; stateLock.give();
        if (busy.load() && currentRun != 0) {
            motionlog::Sample s;
            s.ms = now; s.dtMs = now - previous;
            s.competition = pros::competition::get_status();
            stateLock.take();
            s.step = control.step < 0 ? 0 : static_cast<unsigned>(control.step + 1);
            s.target = control.request.target;
            s.selector = control.request.pidSelector; s.timeoutMs = control.request.timeoutMs;
            s.positionError = control.positionError; s.headingError = control.headingError;
            s.left = control.left; s.right = control.right;
            const auto run = table.run;
            stateLock.give();
            if (run != previousRun) { sequence = 0; previousRun = run; }
            s.seq = ++sequence;
            s.pose = pose();
            s.imu = imu.get_rotation();
            const auto v = verticalEnc.get_position(), h = horizontalEnc.get_position();
            s.vertical = v == PROS_ERR ? NAN : v / 100.0f;
            s.horizontal = h == PROS_ERR ? NAN : h / 100.0f;
            if (finitePose(s.pose) && robot::odometryReady()) s.valid |= 1;
            if (std::isfinite(s.imu) && s.imu != PROS_ERR_F) s.valid |= 2;
            else s.imu = NAN;
            if (v != PROS_ERR && verticalEnc.is_installed()) s.valid |= 4;
            if (h != PROS_ERR && horizontalEnc.is_installed()) s.valid |= 8;
            motionlog::sample(run, s);
            if (s.dtMs > 15) motionlog::overrun(run);
            if (now - motorAt >= motion_config::motorMs) {
                motorAt = now;
                motionlog::Motors m; m.ms = now; m.battery = pros::battery::get_capacity();
                for (int index = 0; index < 6; ++index) {
                    const int port = index < 3 ? cfg::LEFT_MOTOR_PORTS[index] : cfg::RIGHT_MOTOR_PORTS[index - 3];
                    const auto velocity = pros::c::motor_get_actual_velocity(port);
                    const auto voltage = pros::c::motor_get_voltage(port);
                    const auto current = pros::c::motor_get_current_draw(port);
                    const auto temperature = pros::c::motor_get_temperature(port);
                    auto valid = [](double x) { return std::isfinite(x) && x != PROS_ERR && x != PROS_ERR_F; };
                    const bool ok = valid(velocity) && valid(voltage) && valid(current) && valid(temperature);
                    m.velocity[index] = valid(velocity) ? velocity : NAN;
                    m.voltage[index] = valid(voltage) ? voltage / 1000.0f : NAN;
                    m.current[index] = valid(current) ? current / 1000.0f : NAN;
                    m.temperature[index] = valid(temperature) ? temperature : NAN;
                    if (ok) m.valid |= 1u << index;
                }
                motionlog::motors(run, m);
            }
        }
        previous = now;
        pros::Task::delay_until(&wake, motion_config::sampleMs);
    }
}
}
void initialize() {
    motionlog::initialize();
    static pros::Task work(worker, TASK_PRIORITY_DEFAULT, 32768, "motion-owner");
    if constexpr (motion_config::csvCaptureEnabled) {
        static pros::Task samples(sampler, "motion-samples");
    }
    static pros::Task output(outputs, TASK_PRIORITY_DEFAULT+1, TASK_STACK_DEPTH_DEFAULT, "drive-output-owner");
}
bool allowed() {
    if (workerThread() && busy.load() && runStart.load() && pros::millis()-runStart.load() >= motion_config::maxRunMs) {
        finish(Exit::ExecutionFault); return false;
    }
    const bool ok = onRunThread() && busy.load() && generation.matches(workerToken.load()) &&
        !driverOwner.load() && !handoffFault.load() && !scriptAborted && autonomousEnabled() && robot::navigationReady();
    return ok;
}
void finish(Exit reason) {
    stateLock.take();
    // Stop acknowledgement faults outrank an earlier nominal settle/timeout.
    control.exit = prioritizeExit(control.exit, reason);
    stateLock.give();
}
bool writeOutput(float left, float right, float error, float heading) {
    if (!std::isfinite(left) || !std::isfinite(right) || !std::isfinite(error) || !std::isfinite(heading)) {
        finish(Exit::ExecutionFault); return false;
    }
    bool ok = allowed();
    if (!ok) {
        finish(autonomousEnabled() && generation.matches(workerToken.load()) ? Exit::SensorFault : Exit::Cancelled);
        return false;
    }
    stateLock.take();
    control.left = left; control.right = right;
    chainHandoff.clear(); // The next controller has actually published a command.
    control.positionError = error; control.headingError = heading;
    ++commandVersion;
    stateLock.give();
    return true;
}
void stopOutput() {
    // Persistent output owner consumes the zero; no callback-held lock.
    stateLock.take(); control.left = control.right = 0; chainHandoff.clear(); stateLock.give();
    const auto version = ++commandVersion;
    const auto start = pros::millis();
    while (zeroCommandAck.load() < version && pros::millis()-start < motion_config::handoffMs) pros::delay(5);
    if (zeroCommandAck.load() < version) { handoffFault.store(true); finish(Exit::ExecutionFault); }
}
void finishMotionOutput() {
    if (allowed() && job.routine && executingRequest) { // Never carry into runSequence's inter-step pause.
        stateLock.take();
        const bool retain = chainingExit(control.request, control.exit);
        if (retain) chainHandoff.retain(pros::millis());
        stateLock.give();
        if (retain) return; // Sole output owner still enforces mode, sensors, generation and deadline.
    }
    stopOutput();
}
MotionResult runMotion(const MotionRequest& request) {
    MotionResult row; row.request = request; row.start = row.end = pose();
    row.startMs = pros::millis();
    row.gains = gainsFor(request.kind, request.pidSelector);
    row.steering = motion_config::steering(request.pidSelector);
    if (!allowed()) { row.exit = Exit::Cancelled; stopOutput(); return row; }
    if (!validRequest(request)) { row.exit = Exit::ExecutionFault; stopOutput(); return row; }
    const bool previousExecution = executingRequest;
    executingRequest = true;
    auto restore = onExit([previousExecution] { executingRequest = previousExecution; });
    stateLock.take();
    control.request = request; control.exit = Exit::Running;
    control.positionError = control.headingError = NAN;
    table.rows[table.active] = row; table.rows[table.active].exit = Exit::Running;
    const auto run = table.run; const auto index = table.active;
    stateLock.give();
    auto running = row; running.exit = Exit::Running;
    motionlog::result(run, index, running);
    if (request.kind == Kind::Point) {
        lemlib::MoveToPointParams p;
        p.forwards = request.forwards; p.maxSpeed = request.maxSpeed; p.minSpeed = request.minSpeed;
        p.earlyExitRange = request.earlyExitRange; p.pidSelector = request.pidSelector;
        p.chasePoint = request.chasePoint; p.clampDistance = request.clampDistance;
        if (request.holdHeading) p.lockedHeading = request.target.heading;
        chassis.moveToPoint(request.target.x, request.target.y, request.timeoutMs, p, false);
    } else if (request.kind == Kind::Path) {
        chassis.follow(*request.path, request.lookaheadIn, request.timeoutMs,
            {.forwards=request.forwards, .maxSpeed=request.maxSpeed, .minSpeed=request.minSpeed,
             .earlyExitRange=request.earlyExitRange}, false);
    } else if (request.kind == Kind::Pose) {
        lemlib::MoveToPoseParams p;
        p.forwards = request.forwards; p.maxSpeed = request.maxSpeed; p.minSpeed = request.minSpeed;
        p.earlyExitRange = request.earlyExitRange; p.pidSelector = request.pidSelector;
        p.lead = request.lead; p.horizontalDrift = request.horizontalDrift;
        chassis.moveToPose(request.target.x, request.target.y, request.target.heading, request.timeoutMs, p, false);
    } else if (request.kind == Kind::Swing) {
        lemlib::SwingToHeadingParams p;
        p.maxSpeed = request.maxSpeed; p.minSpeed = request.minSpeed;
        p.earlyExitRange = request.earlyExitRange;
        p.direction = request.direction == 1 ? lemlib::AngularDirection::CW_CLOCKWISE :
            request.direction == 2 ? lemlib::AngularDirection::CCW_COUNTERCLOCKWISE : lemlib::AngularDirection::AUTO;
        chassis.swingToHeading(request.target.heading, request.lockedSide == 0 ? lemlib::DriveSide::LEFT :
                               lemlib::DriveSide::RIGHT, request.timeoutMs, p, false);
    } else {
        lemlib::TurnToHeadingParams p;
        p.maxSpeed = request.maxSpeed; p.minSpeed = request.minSpeed;
        p.earlyExitRange = request.earlyExitRange; p.pidSelector = request.pidSelector;
        p.direction = request.direction == 1 ? lemlib::AngularDirection::CW_CLOCKWISE :
            request.direction == 2 ? lemlib::AngularDirection::CCW_COUNTERCLOCKWISE : lemlib::AngularDirection::AUTO;
        p.aimAtPoint = request.aimAtPoint; p.aimX = request.target.x; p.aimY = request.target.y;
        p.aimForwards = request.aimForwards;
        chassis.turnToHeading(request.target.heading, request.timeoutMs, p, false);
    }
    finishMotionOutput();
    row.end = pose(); row.elapsedMs = pros::millis() - row.startMs;
    stateLock.take(); row.exit = control.exit; stateLock.give();
    if (row.exit == Exit::Running) row.exit = Exit::ExecutionFault;
    row.positionError = !angularOnly(request.kind) ? std::hypot(request.target.x - row.end.x, request.target.y - row.end.y) : NAN;
    row.headingError = wrappedError(request.kind != Kind::Point || request.holdHeading ?
                                   request.target.heading : row.start.heading, row.end.heading);
    if (request.kind == Kind::Path) row.headingError = NAN; // Path speed samples do not specify final heading.
    // One human-readable line per motion over USB (`pros terminal`): what it
    // aimed at, where it ended (route frame), the errors and how it exited.
    std::printf("MOTION %02d %-5s target (%.1f, %.1f, %.0f)  end (%.1f, %.1f, %.0f)  err %.1f in %+.1f deg  %s %ums\n",
                request.id, kindName(request.kind), request.target.x, request.target.y, request.target.heading,
                row.end.x, row.end.y, row.end.heading, row.positionError, row.headingError,
                exitName(row.exit), row.elapsedMs);
    if (request.kind == Kind::Pose) {
        auton_geometry::reportClaw(row);
    }
    return row;
}
bool directScriptCall() { return scriptThread() && job.routine; } // only the route task posts requests
void chainNextMotion() {
    if (directScriptCall() && allowed()) chainNext = true;
}
bool stopped() {
    return workerThread() && busy.load() && autonomousEnabled() && generation.matches(workerToken.load()) &&
           !driverOwner.load() && !handoffFault.load() && !scriptAborted && outputZero.load();
}
bool waitForScriptMotions() {
    while (scriptPending.load() || scriptExecuting.load()) {
        if (!allowed()) return false;
        pros::delay(2);
    }
    return allowed();
}
void asyncMotions(bool enabled) { if (directScriptCall()) scriptAsync.store(enabled); }
void runScriptMotion(MotionRequest request) {
    if (!directScriptCall()) return;
    request.chainToNext = chainNext;
    chainNext = false; // Consumed even if the motion is rejected/skipped.
    if (!waitForScriptMotions()) return; // LemLib semantics: a new motion waits for the previous one
    chassis.markMotionInFlight(true); // in flight from the route's point of view (waitUntil / waitUntilDone)
    scriptRequest = request; scriptPending.store(true);
    if (!scriptAsync.load()) waitForScriptMotions(); // default: the call returns when the motion ends
}
// Worker side: bookkeeping + execution of one posted request.
void executeScriptMotion(MotionRequest request) {
    const bool canRun = allowed();
    stateLock.take();
    const int index = table.count;
    if (index >= motion_config::maxSteps) {
        auto overflow = table.rows[motion_config::maxSteps - 1]; overflow.exit = Exit::ExecutionFault;
        stateLock.give();
        saveRow(motion_config::maxSteps - 1,overflow);
        scriptAborted = true; finish(Exit::ExecutionFault); stopOutput(); return;
    }
    request.id = index + 1;
    if (!request.label[0]) {
        if (request.kind == Kind::Path) std::snprintf(request.label,sizeof(request.label),"Path %.2f,%.2f",request.target.x,request.target.y);
        else if (request.kind == Kind::Swing) std::snprintf(request.label,sizeof(request.label),"Swing %c %.2f deg",request.lockedSide == 0 ? 'L' : 'R',request.target.heading);
        else if (request.kind == Kind::Turn) std::snprintf(request.label,sizeof(request.label),"Turn %.2f deg",request.target.heading);
        else std::snprintf(request.label,sizeof(request.label),"Move %.2f,%.2f",request.target.x,request.target.y);
    }
    table.rows[index] = {}; table.rows[index].request = request;
    table.count = index + 1; table.active = index; control.step = index;
    stateLock.give();
    if (!canRun) {
        stopOutput();
        MotionResult row; row.request = request; row.start = row.end = pose();
        row.startMs = pros::millis(); row.exit = Exit::Skipped;
        row.gains = gainsFor(request.kind,request.pidSelector); row.steering = motion_config::steering(request.pidSelector);
        saveRow(index,row); chassis.markMotionInFlight(false); return;
    }
    saveRow(index, runMotion(request)); // Default: acknowledged zero; explicit EarlyExit: bounded handoff.
    // No automatic inter-step pauses in a direct-call route.
}
bool runSequence(const char* name, Pose seed, const MotionRequest* steps, int count, TimeoutPolicy policy) {
    if (!autonomousEnabled() || !robot::navigationReady() || !finitePose(seed) ||
        !name || !steps || count < 1 || count > motion_config::maxSteps || handoffFault.load()) return false;
    for (int i = 0; i < count; ++i) if (!validRequest(steps[i])) return false;
    if (busy.load()) return false;
    // Single producer: the registered autonomous callback. Publication happens
    // only after the full owned copy. If that callback is killed while copying,
    // no request is published and no lock/busy reservation is stranded.
    const auto token = generation.current();
    // Only the published count is consumed; overwrite its complete live range.
    // Avoid a large zero-initialized temporary on the competition callback stack.
    std::snprintf(job.name, sizeof(job.name), "%s", name);
    job.seed = seed; job.count = count; job.policy = policy;
    job.routine = nullptr;
    job.motorBench = false;
    job.token = token;
    for (int i = 0; i < count; ++i) {
        job.steps[i] = steps[i]; job.steps[i].id = i + 1;
        job.steps[i].label[sizeof(job.steps[i].label)-1] = 0;
    }
    return publishAndWait(token);
}
bool runAuton(const char* name, Pose seed, void (*routine)()) {
    if (!autonomousEnabled() || !robot::navigationReady() || !finitePose(seed) || !name || !routine ||
        busy.load() || handoffFault.load()) return false;
    const auto token = generation.current();
    std::snprintf(job.name,sizeof(job.name),"%s",name);
    job.seed = seed; job.count = 0; job.policy = TimeoutPolicy::Continue;
    job.token = token; job.routine = routine;
    job.motorBench = false;
    return publishAndWait(token);
}
bool runDriveMotorBench() {
    if (!benchFieldEnabled() || busy.load() || handoffFault.load()) return false;
    const auto token = generation.current();
    job.token = token;
    job.motorBench = true;
    if (!publishAndWait(token)) return false;
    stateLock.take(); const auto report = benchReport; stateLock.give();
    using namespace drive_motor_bench;
    std::printf("MOTOR BENCH %s, request %.1f V, battery %d mV\n", statusName(report.status),
                driveMv / 1000.0, report.batteryMv);
    std::printf("port,rpm,avg_mA,peak_mA,volts,start_C,max_C,fault_bits,samples,hint\n");
    for (unsigned i = 0; i < report.motors.size(); ++i) {
        const auto& m = report.motors[i];
        std::printf("P%d,%.1f,%.0f,%.0f,%.2f,%.1f,%.1f,%lu,%u,%s\n", std::abs(benchDrivePort(i)),
                    m.meanRpm(), m.meanMa(), m.samples ? m.peakMa : NAN, m.meanV(), m.startC, m.maxC,
                    static_cast<unsigned long>(m.faults), m.samples, hint(report, i));
    }
    std::printf("MOTOR BENCH END\n");
    return report.status == BenchStatus::Complete;
}
bool after(uint32_t delayMs, HookAction action) { return armAfter(pros::millis() + delayMs, action); }
void cancel() {
    generation.invalidate();
    // Output owner checks generation/mode every 5 ms. Callback never owns a lock.
    driverOwner.store(false);
}
bool prepareDriver() {
    const auto start = pros::millis();
    cancel();
    clearTimed(); clearHook(); // no route action may fire into driver control
    const auto cancelledGeneration = generation.current();
    while ((busy.load() || zeroGeneration.load() < cancelledGeneration) && pros::millis() - start < motion_config::handoffMs) pros::delay(5);
    bool ok = !busy.load() && zeroGeneration.load() >= cancelledGeneration && !handoffFault.load();
    if (!ok) handoffFault.store(true);
    driverThrottle.store(0); driverTurn.store(0); driverUpdated.store(pros::millis());
    driverOwner.store(ok);
    return ok;
}
void driverArcade(int throttle, int turn) {
    driverThrottle.store(throttle); driverTurn.store(turn); driverUpdated.store(pros::millis());
}
Results results() {
    stateLock.take(); auto value = table; stateLock.give();
    if (value.running && value.active >= 0 && value.rows[value.active].exit == Exit::Running &&
        value.rows[value.active].request.kind == Kind::Pose) {
        auto& row = value.rows[value.active];
        row.end = pose(); row.elapsedMs = pros::millis() - row.startMs;
        row.positionError = std::hypot(row.request.target.x - row.end.x, row.request.target.y - row.end.y);
        row.headingError = wrappedError(row.request.target.heading, row.end.heading);
        auton_geometry::reportClaw(row);
    }
    value.handoffFault = handoffFault.load(); return value;
}
}
