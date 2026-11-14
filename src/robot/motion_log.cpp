#include "robot/motion_log.hpp"
#include "robot/motion_protocol.hpp"
#include "main.h"
#include <algorithm>
#include <atomic>
#include <cstdarg>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <memory>
#include <new>
#include <unistd.h>

namespace motionlog {
namespace {
constexpr unsigned capacity = 4 * 1024 * 1024, maxRecords = 16000;
enum class RecordKind : unsigned { Sample, Motors };
struct Header { unsigned kind, size; };
constexpr unsigned worstSamples = motion_config::maxRunMs / motion_config::sampleMs + 2;
constexpr unsigned worstMotors = motion_config::maxRunMs / motion_config::motorMs + 2;
static_assert(worstSamples + worstMotors <= maxRecords, "Record index must cover a 120-second run");
static_assert(worstSamples * (sizeof(Header) + sizeof(Sample)) +
              worstMotors * (sizeof(Header) + sizeof(Motors)) <= capacity,
              "One fixed buffer must cover a full-rate 120-second run");
struct Store {
    // Hot/cold PROS reserves its heap separately; two 4 MiB static arrays would
    // overflow HOT_MEMORY. Allocate fixed capacities once, never in a loop/run.
    std::unique_ptr<unsigned char[]> bytes;
    unsigned offsets[maxRecords];
    std::atomic<unsigned> run{0}; // also read on the sampler's nonblocking drop path
    unsigned used = 0, records = 0, start = 0, count = 0;
    std::atomic<unsigned> dropped{0}, overruns{0};
    bool ended = false;
    bool dynamic = false; // Direct-call scripts discover rows while running.
    char name[48]{};
    motiontest::Pose seed{};
    motiontest::MotionResult motions[motion_config::maxSteps]{};
};
Store stores[2];
pros::Mutex lock, requestLock;
unsigned nextRun = 0;
char session[48];
ReplayRequest request;
bool requestPending = false;
Store* find(unsigned run) {
    for (auto& s : stores) if (s.run == run && run != 0) return &s;
    return nullptr;
}
// All formatting and serial writes belong to the writer, never the sampler.
struct Text {
    char data[4096]{};
    unsigned used = 0;
    void add(const char* format, ...) {
        va_list ap; va_start(ap, format);
        int n = vsnprintf(data + used, sizeof(data) - used, format, ap);
        va_end(ap);
        if (n > 0) used += std::min(unsigned(n), unsigned(sizeof(data) - used - 1));
    }
    void number(float value) {
        if (std::isfinite(value)) add("%.6g", double(value)); else add("null");
    }
    void pose(motiontest::Pose p) { add("["); number(p.x); add(","); number(p.y); add(","); number(p.heading); add("]"); }
    void gains(motion_config::Gains g) {
        add("[%.6g,%.6g,%.6g,%.6g,%.6g,%d,%.6g,%d,%.6g]",
            g.p,g.i,g.d,g.windup,g.smallError,g.smallMs,g.largeError,g.largeMs,g.slew);
    }
    void quoted(const char* value) {
        add("\"");
        for (const unsigned char* p = reinterpret_cast<const unsigned char*>(value); *p; ++p) {
            if (*p == '"' || *p == '\\') add("\\%c", *p);
            else if (*p < 32) add(" "); else add("%c", *p);
        }
        add("\"");
    }
};
void emit(unsigned run, unsigned id, const char* kind, const char* payload) {
    // The controller FIFO is much slower than RAM/Brain USB. Do not burst a
    // whole JSON line into it: short, paced driver writes also bound COBS frames.
    // This task owns no motion/storage lock while waiting for transport.
    Text body; body.add("MT1|%s|%u|%u|%s|%s", session, run, id, kind, payload);
    const auto checksum = crc32(body.data);
    body.add("|%08lx\n", static_cast<unsigned long>(checksum));
    constexpr unsigned chunkBytes = 48, chunkPauseMs = 50; // <=960 payload B/s
    unsigned sent = 0;
    while (sent < body.used) {
        const unsigned count = std::min(chunkBytes, body.used - sent);
        const auto written = ::write(STDOUT_FILENO, body.data + sent, count);
        if (written > 0) sent += std::min(count, static_cast<unsigned>(written));
        pros::delay(chunkPauseMs); // no serial formatting, writes, or waits in control tasks
    }
}
bool sendRecord(unsigned run, unsigned id) {
    Text t;
    char kind[16]{};
    Sample sample{}; Motors motor{}; motiontest::MotionResult row{};
    lock.take();
    Store* s = find(run);
    // Dynamic motion-row IDs are not stable until the script ends. Buffer now,
    // backfill later; never emit colliding IDs while more direct calls are added.
    if (s && s->dynamic && !s->ended) { lock.give(); return false; }
    if (!s) { lock.give(); emit(run, 0, "LOST", "{\"overwritten\":true}"); return false; }
    if (id == 0) {
        strcpy(kind, "META");
        t.add("{\"schema\":1,\"firmware\":\"8275K-motion-v1 %s %s\",\"name\":", __DATE__, __TIME__);
        t.quoted(s->name); t.add(",\"dynamic\":%s,\"start_ms\":%u,\"seed\":",s->dynamic?"true":"false", s->start); t.pose(s->seed);
        t.add(",\"steps\":%u,\"records\":%u,\"ended\":%s,\"dropped\":%u,\"overruns\":%u,\"buffer_allocated\":%s,\"buffer_bytes\":%u,",
            s->count, s->count + s->records + 1, s->ended ? "true":"false", s->dropped.load(), s->overruns.load(), s->bytes?"true":"false",capacity);
        t.add("\"sample_ms\":10,\"motor_ms\":100,\"geometry\":{\"pod_diameter_in\":%.6g,\"vertical_offset_in\":%.6g,\"horizontal_offset_in\":%.6g,\"vertical_port\":%d,\"horizontal_port\":%d,\"imu_port\":%d,\"imu_scale\":%.6g},\"gains\":{",
            cfg::POD_WHEEL_DIAMETER,cfg::VERTICAL_POD_OFFSET,cfg::HORIZONTAL_POD_OFFSET,
            cfg::VERTICAL_POD_PORT,cfg::HORIZONTAL_POD_PORT,cfg::IMU_PORT,cfg::IMU_SCALE);
        t.add("\"linear\":"); t.gains(motion_config::linear); t.add(",\"heading\":"); t.gains(motion_config::heading);
        t.add(",\"angular\":"); t.gains(motion_config::angular);
        t.add(",\"linear_curve\":"); t.gains(motion_config::linearCurve);
        t.add(",\"heading_curve\":"); t.gains(motion_config::headingCurve);
        t.add(",\"angular_short\":"); t.gains(motion_config::angularShort);
        t.add(",\"angular_135\":"); t.gains(motion_config::angular135);
        t.add(",\"angular_180\":"); t.gains(motion_config::angular180);
        t.add("},\"drive_ports\":[%d,%d,%d,%d,%d,%d]}",
            cfg::LEFT_MOTOR_PORTS[0],cfg::LEFT_MOTOR_PORTS[1],cfg::LEFT_MOTOR_PORTS[2],
            cfg::RIGHT_MOTOR_PORTS[0],cfg::RIGHT_MOTOR_PORTS[1],cfg::RIGHT_MOTOR_PORTS[2]);
    } else if (id <= s->count) {
        strcpy(kind, "MOTION"); row = s->motions[id - 1];
    } else {
        unsigned index = id - s->count - 1;
        if (index >= s->records) { lock.give(); return false; }
        Header header;
        memcpy(&header, s->bytes.get() + s->offsets[index], sizeof(header));
        const auto* value = s->bytes.get() + s->offsets[index] + sizeof(header);
        if (header.kind == unsigned(RecordKind::Sample)) { strcpy(kind, "SAMPLE"); memcpy(&sample, value, sizeof(sample)); }
        else { strcpy(kind, "MOTOR"); memcpy(&motor, value, sizeof(motor)); }
    }
    lock.give(); // NEVER hold the storage lock while serial writes can block.
    if (strcmp(kind, "MOTION") == 0) {
        t.add("{\"id\":%d,\"label\":", row.request.id); t.quoted(row.request.label);
        t.add(",\"kind\":\"%s\",\"exit\":\"%s\",\"start_ms\":%u,\"elapsed_ms\":%u,\"start\":",
            motiontest::kindName(row.request.kind), motiontest::exitName(row.exit), row.startMs,row.elapsedMs);
        t.pose(row.start); t.add(",\"end\":"); t.pose(row.end);
        t.add(",\"target\":"); t.pose(row.request.target);
        t.add(",\"position_error_in\":"); t.number(row.positionError);
        t.add(",\"heading_error_deg\":"); t.number(row.headingError);
        t.add(",\"selector\":%d,\"timeout_ms\":%d,\"max_speed\":%.6g,\"min_speed\":%.6g,\"early_exit_range\":%.6g,\"forwards\":%s,\"chase_point\":%s,\"clamp_distance\":%s,\"direction\":%d,\"gains\":",
            row.request.pidSelector,row.request.timeoutMs,row.request.maxSpeed,row.request.minSpeed,row.request.earlyExitRange,
            row.request.forwards?"true":"false", row.request.chasePoint?"true":"false",row.request.clampDistance?"true":"false",row.request.direction);
        t.gains(row.gains); t.add(",\"steering\":"); t.gains(row.steering);
        if (row.request.kind == motiontest::Kind::Swing) t.add(",\"locked_side\":%d",row.request.lockedSide);
        if (row.request.kind == motiontest::Kind::Path) {
            t.add(",\"lookahead_in\":%.6g,\"path_points\":%u",row.request.lookaheadIn,
                row.request.path ? unsigned(row.request.path->points.size()) : 0);
        }
        if (row.request.kind == motiontest::Kind::Pose) {
            t.add(",\"lead\":%.6g,\"horizontal_drift\":%.6g,\"claw_error_in\":",row.request.lead,row.request.horizontalDrift);
            t.number(row.clawError);
            if (std::isfinite(row.clawError)) {
                t.add(",\"claw_target\":"); t.pose(row.clawTarget);
                t.add(",\"claw_end\":"); t.pose(row.clawEnd);
            }
        }
        t.add("}");
    } else if (strcmp(kind, "SAMPLE") == 0) {
        t.add("{\"ms\":%u,\"seq\":%u,\"step\":%u,\"competition\":%u,\"valid\":%u,\"dt_ms\":%u,\"pose\":",
            sample.ms,sample.seq,sample.step,sample.competition,sample.valid,sample.dtMs);
        t.pose(sample.pose); t.add(",\"target\":"); t.pose(sample.target);
        t.add(",\"imu\":"); t.number(sample.imu); t.add(",\"vertical\":"); t.number(sample.vertical);
        t.add(",\"horizontal\":"); t.number(sample.horizontal);
        t.add(",\"position_error\":"); t.number(sample.positionError);
        t.add(",\"heading_error\":"); t.number(sample.headingError);
        t.add(",\"left\":"); t.number(sample.left); t.add(",\"right\":"); t.number(sample.right);
        t.add(",\"selector\":%d,\"timeout_ms\":%d}", sample.selector,sample.timeoutMs);
    } else if (strcmp(kind, "MOTOR") == 0) {
        t.add("{\"ms\":%u,\"valid\":%u,\"battery\":", motor.ms,motor.valid); t.number(motor.battery);
        const char* names[]{"velocity_rpm", "voltage_v", "current_a", "temperature_c"};
        const float* values[]{motor.velocity,motor.voltage,motor.current,motor.temperature};
        for (int j=0;j<4;++j) { t.add(",\"%s\":[",names[j]); for (int i=0;i<6;++i) { if(i)t.add(","); t.number(values[j][i]); } t.add("]"); }
        t.add("}");
    }
    emit(run, id, kind, t.data); return true;
}
void reader() {
    char line[128]; unsigned used = 0; bool overflow = false;
    while (true) {
        // PROS 4.2.2's serial read appends a NUL after the requested bytes.
        char input[2]{}; int n = ::read(STDIN_FILENO, input, 1);
        if (n <= 0) { pros::delay(20); continue; }
        const char ch = input[0];
        if (ch == '\r') continue;
        if (ch == '\n') {
            line[used] = 0; ReplayRequest parsed;
            if (!overflow && parseRequest(line, parsed)) {
                requestLock.take(); request = parsed; requestPending = true; requestLock.give();
            }
            used = 0; overflow = false;
        } else if (used + 1 < sizeof(line) && !overflow) line[used++] = ch;
        else overflow = true;
    }
}
void writer() {
    unsigned liveAt = 0;
    unsigned cursors[2]{1,1}, knownRuns[2]{};
    while (true) {
        ReplayRequest r; bool have;
        requestLock.take(); have = requestPending; r = request; requestPending = false; requestLock.give();
        if (have && !r.list) for (unsigned i=0;i<r.count;++i) if (!sendRecord(r.run,r.first+i)) break;
        if ((have && r.list) || pros::millis() - liveAt >= 30000) {
            liveAt = pros::millis();
            for (auto& s : stores) {
                lock.take(); unsigned run=s.run, count=s.count, records=s.records; lock.give();
                if (!run) continue;
                sendRecord(run,0);
                // Lightweight latest row; full trace is pulled/backfilled by ID.
                if (count) {
                    lock.take(); unsigned current=0;
                    for(unsigned j=0;j<count;++j) if(s.motions[j].exit != motiontest::Exit::Pending) current=j;
                    lock.give(); sendRecord(run,current+1);
                }
                if (records) sendRecord(run,count+records);
            }
        }
        // Unsolicited cyclic replay is essential: older installed PROS versions
        // have a stub wireless FIFO-write API. Full capture therefore works even
        // if host replay requests cannot reach stdin. New records are immutable;
        // metadata/outcome slots are refreshed each cycle and every 30 seconds.
        // Avoid spending the link repeatedly on a large manifest while samples
        // are waiting; full-rate evidence remains in RAM regardless of TX rate.
        for(unsigned i=0;i<2;++i) {
            lock.take(); auto& s=stores[i]; unsigned run=s.run,total=s.count+s.records+1; bool ended=s.ended,dynamic=s.dynamic; lock.give();
            if (!run) continue;
            if (knownRuns[i]!=run) { knownRuns[i]=run; cursors[i]=0; }
            if (dynamic && !ended) { cursors[i]=0; continue; }
            if (ended || pros::millis()%100 < 20) {
                if(cursors[i]>=total) cursors[i]=0;
                sendRecord(run,cursors[i]++);
            }
        }
        pros::delay(20);
    }
}
template<class T> void append(unsigned run, const T& record, RecordKind kind) {
    if (!lock.take(1)) { for(auto& s:stores) if(s.run==run) ++s.dropped; return; }
    Store* s=find(run);
    if (s && !s->ended) {
        const unsigned size=sizeof(Header)+sizeof(record);
        if (!s->bytes || record.ms - s->start > motion_config::maxRunMs || s->used + size > capacity || s->records >= maxRecords) ++s->dropped;
        else {
            s->offsets[s->records++] = s->used;
            Header h{unsigned(kind),sizeof(record)};
            memcpy(s->bytes.get()+s->used,&h,sizeof(h)); memcpy(s->bytes.get()+s->used+sizeof(h),&record,sizeof(record)); s->used+=size;
        }
    }
    lock.give();
}
}
void initialize() {
    if (!motion_config::csvCaptureEnabled) return;
    for(auto& s:stores) s.bytes.reset(new(std::nothrow) unsigned char[capacity]);
    snprintf(session,sizeof(session),"%llx-%llx",static_cast<unsigned long long>(std::time(nullptr)),static_cast<unsigned long long>(pros::micros()));
    static pros::Task rx(reader,TASK_PRIORITY_DEFAULT-2,TASK_STACK_DEPTH_DEFAULT,"motion-log-rx");
    static pros::Task tx(writer,TASK_PRIORITY_DEFAULT-2,24576,"motion-log-tx");
}
unsigned begin(const char* name, motiontest::Pose seed,const motiontest::MotionRequest* steps,int count) {
    if (!motion_config::csvCaptureEnabled) return ++nextRun; // still identify Brain results
    lock.take(); unsigned run=++nextRun; Store& s=stores[(run-1)%2];
    s.run=run; s.used=s.records=0; s.count=count; s.start=pros::millis(); s.seed=seed;
    s.dynamic = count == 0;
    s.ended=false; s.dropped.store(0); s.overruns.store(0); snprintf(s.name,sizeof(s.name),"%s",name);
    for(int i=0;i<count;++i) {
        s.motions[i]={}; s.motions[i].request=steps[i];
        s.motions[i].gains=motiontest::gainsFor(steps[i].kind,steps[i].pidSelector);
        s.motions[i].steering=motion_config::steering(steps[i].pidSelector);
    }
    lock.give(); return run;
}
void sample(unsigned run,const Sample& value) { if (motion_config::csvCaptureEnabled) append(run,value,RecordKind::Sample); }
void motors(unsigned run,const Motors& value) { if (motion_config::csvCaptureEnabled) append(run,value,RecordKind::Motors); }
void result(unsigned run,int index,const motiontest::MotionResult& value) {
    if (!motion_config::csvCaptureEnabled) return;
    lock.take();
    if(auto* s=find(run)) {
        if (s->dynamic && index >= 0 && index < motion_config::maxSteps && unsigned(index) >= s->count)
            s->count = index + 1;
        if(index>=0 && unsigned(index)<s->count) s->motions[index]=value;
    }
    lock.give();
}
void end(unsigned run) { if (!motion_config::csvCaptureEnabled) return; lock.take(); if(auto* s=find(run)) s->ended=true; lock.give(); }
void overrun(unsigned run) { if (!motion_config::csvCaptureEnabled) return; if(auto* s=find(run)) ++s->overruns; }
}
