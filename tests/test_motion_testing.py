"""Host-only evidence tests; no USB, robot movement, or physical accuracy claims."""
import importlib.util
import csv
import json
import math
from pathlib import Path
import subprocess
import tempfile
import unittest
import zlib

ROOT=Path(__file__).resolve().parents[1]
spec=importlib.util.spec_from_file_location("motion_collector",ROOT/"tools/collect_motion_tests.py")
collector=importlib.util.module_from_spec(spec);spec.loader.exec_module(collector)

def frame(kind,value,record=0,session="boot-a",run=1):
    body=f"MT1|{session}|{run}|{record}|{kind}|"+json.dumps(value,separators=(",",":"))
    return body+f"|{zlib.crc32(body.encode()):08x}"

def sample(seq,x=0,y=0,heading=0,valid=15):
    return {"ms":100+seq*10,"seq":seq,"step":1,"valid":valid,"dt_ms":10,"pose":[x,y,heading],
            "target":[0,24,0],"imu":heading,"vertical":y*360/(math.pi*2),"horizontal":0,
            "position_error":24-y,"heading_error":0,"left":30,"right":30,"selector":0,"timeout_ms":5000}

def motion(exit="SMALL_SETTLE"):
    return {"id":1,"label":"Forward 24","kind":"POINT","exit":exit,"start_ms":100,"elapsed_ms":200,
            "start":[0,0,0],"end":[0,2,0],"target":[0,24,0],"gains":[4.1,0,4,0,1,100,3,300,15],
            "steering":[1,0,30,0,1,100,2,500,0],"selector":0,"timeout_ms":5000}

def manifest(records,ended=True,dropped=0):
    return {"schema":1,"firmware":"SYNTHETIC HOST FIXTURE","name":"Synthetic test, not robot evidence",
            "seed":[0,0,0],"start_ms":100,"steps":1,"records":records,"ended":ended,"dropped":dropped}

class MotionTests(unittest.TestCase):
    def test_final_controller_report_uses_shared_auton_lifecycle(self):
        source = (ROOT / "src/main.cpp").read_text()
        route = source[source.index("void runAutonomousRoutine("):source.index("void testAutonTask(")]
        self.assertLess(route.index("ui::beginAutonPoseReport();"), route.index("runRoutine(index);"))
        self.assertLess(route.rindex("stopAll();"), route.index("ui::freezeAutonPose();"))
        disabled = source[source.index("void disabled()"):source.index("void competition_initialize()")]
        self.assertLess(disabled.rindex("stopAll();"), disabled.index("ui::freezeAutonPose();"))

    def test_controller_holds_final_pose_while_idle(self):
        ui = (ROOT / "src/robot/screen_ui.cpp").read_text()
        tick = ui[ui.index("void controllerUiTick()"):ui.index("// PREMATCH tab")]
        lifecycle = ui[ui.index("void beginAutonPoseReport()"):ui.index("void beginDistanceResetRun(")]
        state = ui[ui.index("bool autonPoseReport"):ui.index("motion_results_view::Pagination")]
        fixture = r'''
            #include <cassert>
            #include <cmath>
            #include <cstdio>
            #include <string>
            namespace robot {
                bool driver = false, aut = true, ready = true;
                bool driverEnabled() { return driver; }
                bool autonomousEnabled() { return aut; }
                bool odometryReady() { return ready; }
            }
            namespace pros {
                enum Axis { E_CONTROLLER_ANALOG_LEFT_Y, E_CONTROLLER_ANALOG_RIGHT_X };
                namespace competition {
                    bool field = false;
                    bool is_connected() { return field; }
                }
            }
            namespace cfg {
                constexpr bool ODOMETRY_CALIBRATION_ENABLED = true;
                constexpr int IMU_PORT = 9, VERTICAL_POD_PORT = 12, HORIZONTAL_POD_PORT = 18;
            }
            namespace drive_bringup { constexpr int curveDeadband = 10; }
            constexpr bool DRIVER_SETUP_ALIGNMENT = false;
            constexpr int TIMEOUT_MAX = 100;
            struct { void take(int) {} void give() {} } uiMutex;
            namespace lemlib {
                struct Pose { float x, y, theta; };
                Pose getStartupPose() { return {1, -4, 5}; }
            }
            struct { lemlib::Pose pose{5, -13, 180}; lemlib::Pose getPose() { return pose; } } chassis;
            struct { bool is_installed() { return true; } } imu, verticalEnc, horizontalEnc;
            struct Lift {
                struct Status {
                    struct { bool heightValid = false, referenceValid = false; double heightIn = 0, externalDegrees = 0; } encoder;
                };
                Status status() { return {}; }
            };
            struct { Lift cascade() { return {}; } } superstructure;
            struct {
                std::string rows[3];
                int link = 2, stick = 0;
                int is_connected() { return link; }
                int get_analog(pros::Axis axis) { return axis == pros::E_CONTROLLER_ANALOG_LEFT_Y ? stick : 0; }
                void print(int line, int, const char* fmt, const char* value) {
                    char row[25]; std::snprintf(row, sizeof(row), fmt, value); rows[line] = row;
                }
            } controller;
            // CODE
            void refresh() { for (int i = 0; i < 3; ++i) controllerUiTick(); }
            int main() {
                beginAutonPoseReport();
                refresh(); assert(controller.rows[0].find("X+5.00 Y-13.00 in") == 0);
                freezeAutonPose();
                chassis.pose = {30, 30, 90};
                freezeAutonPose(); // A second stop or disable must not replace the snapshot.
                robot::aut = false; robot::driver = true; // Bench auton returned to idle.
                for (int i = 0; i < 20; ++i) refresh();
                assert(controller.rows[0].find("End H: 180.00 deg") == 0);
                assert(controller.rows[1].find("End X: 5.00 in") == 0);
                assert(controller.rows[2].find("End Y: -13.00 in") == 0);
                controller.stick = 35; refresh();
                assert(controller.rows[0].find("X+1.00 Y-4.00 in") == 0);
                robot::aut = true; robot::driver = false;
                beginAutonPoseReport(); refresh();
                assert(controller.rows[0].find("X+30.00 Y+30.00 in") == 0);
                freezeAutonPose();
                robot::aut = false; robot::driver = true; pros::competition::field = true;
                controller.stick = 0; refresh();
                assert(controller.rows[0].find("X+1.00 Y-4.00 in") == 0);
            }
        '''.replace("// CODE", state + tick + lifecycle)
        with tempfile.TemporaryDirectory(prefix="8275k-auton-pose-") as directory:
            executable = Path(directory) / "controller-pose"
            subprocess.run(["clang++", "-std=c++20", "-Wall", "-Wextra", "-Werror",
                            "-x", "c++", "-", "-o", str(executable)],
                           input=fixture, text=True, check=True, timeout=30)
            subprocess.run([str(executable)], check=True, timeout=10)

    def test_direct_script_ownership_and_dynamic_records(self):
        runner=(ROOT/"src/robot/motion_runner.cpp").read_text()
        # The worker's forward declaration must resolve to the outer definition.
        self.assertIn("void executeScriptMotion(MotionRequest request);",runner.split("namespace {",1)[0])
        self.assertIn("scriptThread() && job.routine",runner) # the route task posts, the worker executes
        self.assertIn("if (allowed() && job.routine) runRoutineScript();",runner)
        self.assertIn("if (!waitForScriptMotions()) return; // LemLib semantics",runner)
        self.assertIn("executingRequest = true",runner)
        self.assertIn("saveRow(index, runMotion(request))",runner)
        script=runner[runner.index("void runScriptMotion("):runner.index("bool runSequence(")]
        self.assertIn("row.exit = Exit::Skipped",script)
        self.assertIn("index >= motion_config::maxSteps",script)
        self.assertNotIn("pause(",script)
        for file in ("moveToPoint.cpp","turnToHeading.cpp"):
            body=(ROOT/"src/lemlib/chassis/motions"/file).read_text()
            self.assertLess(body.index("motiontest::directScriptCall()"),body.index("if (async ||"))
            self.assertIn("motiontest::runScriptMotion(request)",body)
        point=(ROOT/"src/lemlib/chassis/motions/moveToPoint.cpp").read_text()
        self.assertNotIn("params.maxSpeed =",point)
        logger=(ROOT/"src/robot/motion_log.cpp").read_text()
        self.assertIn("s->dynamic && !s->ended",logger)
        self.assertIn("s->count = index + 1",logger)
        empty=manifest(1);empty.update(steps=0,dynamic=True)
        self.assertEqual(collector.decode_frame(frame("META",empty))[4]["steps"],0)
        with tempfile.TemporaryDirectory() as directory:
            c=collector.Collector(directory);c.ingest(frame("META",empty));c.export()
            report=json.loads((Path(directory)/"boot-a-run-0001/run.json").read_text())
            self.assertTrue(report["complete"])
        empty["dynamic"]=False
        with self.assertRaises(ValueError):collector.decode_frame(frame("META",empty))

    def test_jerry_73_endpoint_and_reverse_bearing_regression(self):
        start=(-6.75,-63.75,180);mid=(-6.75,-60,180);claw=(-24,-48,90)
        center=(claw[0]+9,claw[1])
        reverse_nose=(math.degrees(math.atan2(center[0]-mid[0],center[1]-mid[1]))+180)%360
        self.assertAlmostEqual(reverse_nose,145.4915,places=4)
        self.assertEqual(mid[1]-start[1],3.75)
        self.assertEqual(center,(-15,-48))

    def test_autonomous_cascade_lift_ownership(self):
        adapter=(ROOT/"src/subsystems/cascade.cpp").read_text()
        wait=adapter[adapter.index("bool Cascade::heightMotionHealthy()"):adapter.index("void Cascade::stop()")]
        start=adapter[adapter.index("bool Cascade::startHeightRequest("):adapter.index("bool Cascade::runBreakawayTest()")]
        start+=adapter[adapter.index("bool Cascade::moveToHeight("):adapter.index("bool Cascade::heightMotionHealthy()")]
        self.assertIn("return robot::autonomousEnabled() &&",wait)
        self.assertIn("heightEpoch.load() == token",wait)
        self.assertIn("cascade_home::Phase::Completed",wait)
        self.assertIn("heightEpoch.compare_exchange_strong",wait)
        for forbidden in ("mutex.take", "move_voltage", "apply(", "rotation.reset_position", "estimator.initializeAtBottom"):
            self.assertNotIn(forbidden,wait)
        sample=adapter[adapter.index("void Cascade::sample()"):adapter.index("void Cascade::sampleTask()")]
        self.assertIn("auto config = autonomousRaiseConfig",sample)
        self.assertIn("config.targetHeightIn = std::max(bottomHeightIn, double(requestedHeight.load()))",sample)
        self.assertIn("config.maxVoltageMv = requestedMaxVoltageMv.load()",sample)
        self.assertIn("minVoltageMv < 0 || minVoltageMv > maxVoltageMv || maxVoltageMv > 12000",start)
        self.assertIn("return startHeightRequest(bottomHeightIn, timeoutMs, 0, 12000, HeightKind::ReturnToBottom);",start)
        self.assertIn("heightEnabled(activeKind) && activeHeightEpoch == heightEpoch.load()",sample)
        self.assertLess(sample.index("apply(diagnostics.control)"),
                        sample.index("heightPhase.store"))
        stop=adapter[adapter.index("void Cascade::stop()"):adapter.index("CascadeStatus Cascade::status()")]
        self.assertIn("heightEpoch.fetch_add(1)",stop)
        self.assertNotIn("mutex.take",stop)
        driver=adapter[adapter.index("void Cascade::updateDriverInputs("):adapter.index("bool Cascade::moveToHeightInDriver(")]
        self.assertNotIn("mutex.take",driver)
        self.assertNotIn("apply(",driver)
        self.assertEqual(adapter.count("motors[i].move_voltage"),1)
        self.assertNotIn("motors[i].move_velocity",adapter)
        self.assertIn("uint32_t(pros::millis() - lastDriverInputMs) <= 50",sample)
        self.assertIn("if (observedEpoch != epoch)",sample)
        self.assertLess(sample.index("autonomousHeight.cancel(); autonomousReturn.cancel(); returnHome.cancel(); control.stop();"),
                        sample.index("heightPending.exchange(false)"))
        main=(ROOT/"src/main.cpp").read_text()
        self.assertNotIn("superstructure.cascade().status()",main[main.index("void opcontrol() {"):])
        self.assertNotIn("pros::delay",start)
        self.assertIn("heightFeedbackHealthy.load()",wait)
        self.assertIn("pros::millis() - heightFeedbackAt.load()",wait)

    def test_pose_collector_schema_and_export(self):
        m=motion();m.update(kind="POSE",label="Reverse goal approach",start=[-6.75,-63.75,180],
                            end=[-15,-48,90],target=[-15,-48,90],forwards=False,lead=.6,
                            horizontal_drift=2,claw_target=[-24,-48,90],claw_end=[-24,-48,90],claw_error_in=0)
        self.assertEqual(collector.decode_frame(frame("MOTION",m,1))[4]["kind"],"POSE")
        bad=dict(m,claw_end=[1,2])
        with self.assertRaises(ValueError):collector.decode_frame(frame("MOTION",bad,1))
        s=sample(0,-15,-48,90);s["target"]=[-15,-48,90]
        rows=collector.derive([(2,s)],{1:m},100)
        self.assertEqual(rows[0]["target_heading_deg"],90)
        self.assertEqual(rows[0]["position_error_in"],0)
        with tempfile.TemporaryDirectory() as directory:
            c=collector.Collector(directory);c.ingest(frame("META",manifest(3)))
            c.ingest(frame("MOTION",m,1));c.ingest(frame("SAMPLE",s,2));c.export()
            with (Path(directory)/"boot-a-run-0001/motions.csv").open() as stream:
                row=next(csv.DictReader(stream))
            self.assertEqual(row["kind"],"POSE")
            self.assertEqual(row["heading_metric"],"TARGET_ERROR")
            self.assertEqual(float(row["claw_target_x_in"]),-24)
            self.assertEqual(float(row["claw_error_in"]),0)

    def test_retained_forward_48_without_csv_tasks(self):
        config=(ROOT/"include/robot/motion_config.hpp").read_text()
        self.assertIn("csvCaptureEnabled = false",config)
        runner=(ROOT/"src/robot/motion_runner.cpp").read_text()
        self.assertIn('if constexpr (motion_config::csvCaptureEnabled) {\n        static pros::Task samples',runner)
        logger=(ROOT/"src/robot/motion_log.cpp").read_text()
        initialization=logger[logger.index("void initialize() {"):logger.index("unsigned begin(")]
        self.assertLess(initialization.index("if (!motion_config::csvCaptureEnabled) return;"),initialization.index("new(std::nothrow)"))
        routes=(ROOT/"src/autons.cpp").read_text()
        routine=routes[routes.index("void forward48() {"):routes.index("void compareDrive() {")]
        self.assertIn('{1, "Forward 48", motiontest::Kind::Point, {0, 48, 0}, 5000}',routine)
        self.assertIn('"Forward 48", {0, 0, 0}, steps, 1',routine)
        self.assertNotIn("forwards = false",routine)
        self.assertIn('{"Forward 48", forward48, false}',routes) # runs its own sequence, not the worker

    def test_real_motion_sources(self):
        with tempfile.TemporaryDirectory() as directory:
            output=Path(directory)/"motion-tests"
            files=["tests/motion_control_tests.cpp","src/lemlib/chassis/motions/moveToPoint.cpp",
                   "src/lemlib/chassis/motions/turnToPoint.cpp",
                   "src/lemlib/chassis/motions/turnToHeading.cpp","src/lemlib/chassis/motions/swingToHeading.cpp","src/lemlib/chassis/motions/moveToPose.cpp","src/lemlib/pid.cpp","src/lemlib/util.cpp",
                   "src/lemlib/pose.cpp","src/lemlib/exitcondition.cpp","src/lemlib/timer.cpp"]
            subprocess.run(["clang++","-std=c++20","-Wall","-Wextra","-Werror","-Wno-unused-variable","-Wno-unused-but-set-variable",
                            "-fsanitize=address,undefined","-g","-I",str(ROOT/"tests/motion_fakes"),
                            "-I",str(ROOT/"include"),"-I",str(ROOT/"include/lemlib"),
                            *[str(ROOT/p) for p in files],"-o",str(output)],check=True,cwd=ROOT)
            subprocess.run([str(output)],check=True)

    def test_derivatives_stationary_forward_reverse_rotated_and_curved(self):
        for direction,heading in [(1,0),(-1,0),(1,90)]:
            data=[]
            for seq in range(31):
                distance=direction*seq*.1
                data.append((seq+2,sample(seq,distance*math.sin(math.radians(heading)),distance*math.cos(math.radians(heading)),heading)))
            m=motion();m["start"]=[0,0,heading]
            rows=collector.derive(data,{1:m},100)
            self.assertIsNone(rows[0]["vx_raw_ips"])
            self.assertIsNone(rows[9]["speed_100ms_ips"])
            self.assertAlmostEqual(rows[-1]["speed_100ms_ips"],10)
            self.assertAlmostEqual(rows[-1]["along_100ms_ips"],direction*10)
            self.assertAlmostEqual(rows[-1]["sideways_drift_in"],0,places=6)
            self.assertAlmostEqual(rows[-1]["along_accel_ips2"],0,places=5)
            self.assertIsNone(rows[-1]["target_heading_deg"])
        rows=collector.derive([(i+2,sample(i)) for i in range(30)],{1:motion()},100)
        self.assertEqual(rows[-1]["speed_100ms_ips"],0)
        curve=[(i+2,sample(i,10*math.sin(i*.01),10*(1-math.cos(i*.01)),i*.573)) for i in range(60)]
        rows=collector.derive(curve,{1:motion()},100)
        self.assertTrue(math.isfinite(rows[-1]["ax_ips2"]))

    def test_gaps_and_invalid_readings_remain_missing(self):
        data=[(i+2,sample(i,0,i*.1)) for i in range(40)]
        data[12][1]["valid"]=0
        data[25][1]["seq"]+=1
        data[30][1]["ms"]+=50
        rows=collector.derive(data,{1:motion()},100)
        invalid=next(r for r in rows if not r["valid"])
        self.assertIsNone(invalid["speed_100ms_ips"])
        self.assertIsNone(invalid["vx_raw_ips"])
        svg=collector.plot_svg(rows,["y_in"])
        self.assertGreater(svg.count("polyline"),2)

    def test_crc_corruption_and_schema(self):
        good=frame("META",manifest(2))
        self.assertEqual(collector.decode_frame(good)[3],"META")
        for bad in (good[:-1]+("0" if good[-1]!="0" else "1"),"MT1|garbage",frame("META",{"schema":1}),
                    frame("MOTOR",{"ms":1,"valid":1}),frame("SAMPLE",{"ms":1}),frame("MOTION",{"exit":"madeup"},1)):
            with self.assertRaises((ValueError,KeyError,TypeError)):collector.decode_frame(bad)

    def test_backfill_completeness_dedup_resume_and_csv(self):
        with tempfile.TemporaryDirectory() as directory:
            c=collector.Collector(directory)
            c.ingest(frame("META",manifest(4)));c.ingest(frame("MOTION",motion("TIMEOUT"),1))
            c.ingest(frame("SAMPLE",sample(0),2));c.export()
            self.assertEqual(c.replay_request("boot-a"),"MTGET 1 3 1\n")
            path=Path(directory)/"boot-a-run-0001"
            self.assertFalse(json.loads((path/"run.json").read_text())["complete"])
            c.ingest(frame("SAMPLE",sample(1,0,.1),3));c.ingest(frame("SAMPLE",sample(1,0,.1),3));c.export()
            self.assertTrue(json.loads((path/"run.json").read_text())["complete"])
            self.assertIn("TIMEOUT",(path/"motions.csv").read_text())
            self.assertIn("Odometry-derived",(path/"report.html").read_text())
            self.assertIsNone(c.replay_request("boot-a"))
            restored=collector.Collector(directory)
            self.assertEqual(len(restored.runs[("boot-a",1)]["records"]),4)
            c.ingest(frame("MOTION",motion("RUNNING"),1));c.export()
            self.assertEqual(c.runs[("boot-a",1)]["records"][1][1]["exit"],"TIMEOUT")

    def test_multiple_sessions_latest_overwrite_drops_and_missing_end(self):
        with tempfile.TemporaryDirectory() as directory:
            c=collector.Collector(directory)
            for session,run in [("a",1),("a",2),("b",1)]:
                c.ingest(frame("META",manifest(2),session=session,run=run))
                c.ingest(frame("MOTION",motion("CANCELLED"),1,session,run))
            c.export();latest=json.loads((Path(directory)/"latest.json").read_text())
            self.assertIn("b-run-0001",latest["directory"])
            c.ingest(frame("META",manifest(2,False),session="a",run=1)) # stale old session
            c.ingest(frame("LOST",{"overwritten":True},session="a",run=1));c.export()
            self.assertEqual(latest,json.loads((Path(directory)/"latest.json").read_text()))
            # Already complete laptop archive survives an overwritten robot buffer.
            self.assertTrue(json.loads((Path(directory)/"a-run-0001/run.json").read_text())["complete"])
            c.ingest(frame("META",manifest(2,False),session="c"));c.ingest(frame("MOTION",motion(),1,"c"));c.export()
            self.assertFalse(json.loads((Path(directory)/"c-run-0001/run.json").read_text())["complete"])
            c.ingest(frame("META",manifest(2,True,3),session="c"));c.export()
            self.assertFalse(json.loads((Path(directory)/"c-run-0001/run.json").read_text())["complete"])

    def test_motor_port_labels_come_from_firmware(self):
        with tempfile.TemporaryDirectory() as directory:
            c=collector.Collector(directory);meta=manifest(3);meta["drive_ports"]=[-2,-3,-4,5,6,7]
            c.ingest(frame("META",meta));c.ingest(frame("MOTION",motion(),1))
            diagnostic={"ms":100,"valid":63,"battery":90,**{k:[1]*6 for k in ("velocity_rpm","voltage_v","current_a","temperature_c")}}
            c.ingest(frame("MOTOR",diagnostic,2));c.export()
            with (Path(directory)/"boot-a-run-0001/motors.csv").open() as f: rows=list(csv.DictReader(f))
            self.assertEqual([int(r["port"]) for r in rows],[2,3,4,5,6,7])
            meta["drive_ports"]=[99]*6
            with self.assertRaises(ValueError):collector.decode_frame(frame("META",meta))

    def test_transport_cleanup_single_owner_and_receive_only_fallback(self):
        events=[]
        class Port:
            def __init__(self,name):events.append("open")
            def destroy(self):events.append("close")
        class Device:
            class DownloadChannel:
                def __init__(self,device):pass
                def __enter__(self):events.append("enter")
                def __exit__(self,*args):events.append("restore")
            def __init__(self,port):pass
            def user_fifo_write(self,data):
                # Not currently implemented
                return
            def user_fifo_read(self):return b"soutfixture\0"
        transport=collector.ControllerTransport("fake",Port,Device,lambda value:value)
        self.assertFalse(transport.can_write)
        self.assertFalse(transport.write("MTLIST\n"))
        self.assertEqual(transport.poll(),[(b"sout",b"fixture")])
        with self.assertRaises(ValueError):transport.write("MOVE 24\n")
        transport.destroy();self.assertEqual(events,["open","enter","restore","close"])

    def test_motion_ownership_source_contract(self):
        source=(ROOT/"src/robot/motion_runner.cpp").read_text()
        for function,next_function in [("bool runSequence(","void cancel()"),("void cancel()","bool prepareDriver()"),
                                      ("bool prepareDriver()","void driverArcade("),("void driverArcade(","Results results()")]:
            body=source[source.index(function):source.index(next_function)]
            self.assertNotIn(".take(",body,"Competition callbacks must not own locks")
        self.assertIn("zeroGeneration.load() >= cancelledGeneration",source)
        self.assertIn("zeroCommandAck.load() < version",source)
        self.assertIn("if (!busy.publish())",source)
        self.assertIn("!pros::competition::is_disabled()",source)
        main=(ROOT/"src/main.cpp").read_text();driver=main[main.index("void opcontrol()") :]
        self.assertLess(driver.index("cancelRoutine();"),driver.index("prepareDriver()"))
        self.assertNotIn("cancelRoutine();",driver[driver.index("prepareDriver()") :])
        log=(ROOT/"src/robot/motion_log.cpp").read_text()
        self.assertIn("cursors[i]++",log) # Full traces recover without wireless TX support.
        self.assertIn("new(std::nothrow) unsigned char[capacity]",log)
        self.assertIn("chunkBytes = 48, chunkPauseMs = 50",log)
        self.assertIn("::write(STDOUT_FILENO",log)
        self.assertNotIn("fwrite(",log)
        ui=(ROOT/"src/robot/screen_ui.cpp").read_text()
        for name in ("TAB_RESULTS","COL_GOOD","COL_WARN","COL_BAD","Exit::Skipped"):
            if name=="Exit::Skipped":self.assertIn(name,source)
            else:self.assertIn(name,ui)

    def test_paced_cobs_chunks_split_across_fifo_reads(self):
        line=(frame("META",manifest(2))+"\n").encode()
        chunks=[line[i:i+48] for i in range(0,len(line),48)]
        stream=b"".join(bytes([len(chunk)+5])+b"sout"+chunk+b"\0" for chunk in chunks)
        reads=[stream[i:i+17] for i in range(0,len(stream),17)]
        class Port:
            def __init__(self,name):pass
            def destroy(self):pass
        class Device:
            class DownloadChannel:
                def __init__(self,device):pass
                def __enter__(self):pass
                def __exit__(self,*args):pass
            def __init__(self,port):self.reads=iter(reads)
            def user_fifo_read(self):return next(self.reads,b"")
            def user_fifo_write(self,data):
                # Not currently implemented
                return
        def decode(packet):
            if packet[0]!=len(packet):raise ValueError("bad COBS fixture")
            return packet[1:]
        transport=collector.ControllerTransport("fake",Port,Device,decode)
        messages=[]
        for _ in reads:messages.extend(transport.poll())
        self.assertEqual(b"".join(data for topic,data in messages if topic==b"sout"),line)
        self.assertEqual(transport.cobs_errors,0)
        transport.destroy()

    def test_corrupt_prefix_resynchronizes_only_at_crc_valid_record(self):
        with tempfile.TemporaryDirectory() as directory:
            c=collector.Collector(directory)
            c.ingest(frame("META",manifest(2)))
            c.ingest("MT1|broken old frame"+frame("MOTION",motion(),1))
            c.export();self.assertEqual(c.bad,1)
            self.assertTrue(json.loads((Path(directory)/"boot-a-run-0001/run.json").read_text())["complete"])
            c.ingest(frame("MOTION",motion(),1)+"bad corruption");c.export()
            self.assertEqual(json.loads((Path(directory)/"boot-a-run-0001/run.json").read_text())["corrupt_records_seen"],2)
            c.framing_errors(3);c.export()
            self.assertEqual(json.loads((Path(directory)/"boot-a-run-0001/run.json").read_text())["framing_errors_seen"],3)
            restored=collector.Collector(directory)
            self.assertEqual(restored.bad,2);self.assertEqual(restored.framing_bad,3)

if __name__=="__main__": unittest.main()
