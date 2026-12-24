#include "robot/cascade_capture.hpp"
#include "robot/motion_protocol.hpp"
#include "subsystems/cascade_config.hpp"
#include "pros/rtos.hpp"
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <ctime>
#include <memory>
#include <new>
#include <unistd.h>

namespace cascade_capture {
namespace {
std::unique_ptr<Store> storage;
pros::Mutex lock;
std::atomic<unsigned> missed{0};
char session[64]{};
struct Text {
    char data[4096]{}; unsigned used=0; bool valid=true;
    void add(const char* format,...) {
        va_list args; va_start(args,format);
        const int n=vsnprintf(data+used,sizeof(data)-used,format,args); va_end(args);
        if(n<0 || unsigned(n)>=sizeof(data)-used) {valid=false;return;}
        used+=unsigned(n);
    }
    void number(double value) { if(std::isfinite(value))add("%.9g",value);else add("null"); }
    template<class T> void array(const T& values) {
        add("[");for(unsigned i=0;i<values.size();++i){if(i)add(",");number(values[i]);}add("]");
    }
};
void transmit(Text& text) {
    if(!text.valid)return;
    text.add("|%08lx\n",static_cast<unsigned long>(motionlog::crc32(text.data)));
    if(!text.valid)return;
    unsigned offset=0;
    while(offset<text.used) {
        const auto n=::write(STDOUT_FILENO,text.data+offset,std::min(512u,text.used-offset));
        if(n>0)offset+=std::min(unsigned(n),text.used-offset);
        // USB may block/disconnect; this task owns no control/storage lock.
        pros::delay(n>0 ? 1 : 20);
    }
}
struct Cursor { unsigned run=0,next=0; uint32_t retryAt=0; };
void send(unsigned index, Cursor& cursor) {
    if(!storage || !lock.take(0))return;
    const auto& chunk=storage->chunk(index);
    const unsigned run=chunk.run,count=chunk.count,losses=chunk.dropped,replacements=chunk.replacements;
    const uint32_t start=chunk.startMs;
    const bool ended=chunk.ended;
    if(cursor.run!=run)cursor={run,0,0};
    const auto now=pros::millis();
    if(!run || (cursor.retryAt && int32_t(now-cursor.retryAt)<0)) {lock.give();return;}
    const unsigned id=cursor.next;
    if(id>count+(ended?1u:0u)) {
        cursor.next=0;cursor.retryAt=now+1000;lock.give();return;
    }
    Sample s;
    if(id>0 && id<=count)s=chunk.samples[id-1];
    lock.give();
    Text t;t.add("CL1|%s|%u|%u|",session,run,id);
    using namespace robot::subsystems::cascade_config;
    if(id==0) {
        t.add("META|{\"schema\":1,\"name\":\"Cascade Driver Test\",\"simulation\":false,"
              "\"firmware\":\"8275K-cascade-scope %s %s\",\"start_ms\":%u,"
              "\"calibration_valid\":true,\"height_reference\":\"P6 ruler fit with provisional compensation reduction; startup fully down\","
              "\"controller\":\"B 11 V to H then 8 V for 200 ms; manual L2 P20 only after H\","
              "\"upper_in\":null,\"bottom_in\":%.9g,\"scale_in_per_deg\":%.9g,\"sign\":%.0f,"
              "\"compensation_in\":%.9g,\"compensation_transition_deg\":%.9g,"
              "\"compensation_reduction_in\":%.9g,\"compensation_reduction_full_deg\":%.9g,"
              "\"slack_deg\":%.9g,\"sample_ms\":10,\"expected_motor_ms\":10,"
              "\"rotation_poll_ms\":10,\"diagnostic_poll_ms\":100,\"rotation_native_timestamp_available\":false,"
              "\"rotation_port\":%d,\"motor_ports\":",
              __DATE__,__TIME__,start,bottomHeightIn,inchesPerInputRevolution/360,encoderConfig.externalSign,
              extensionCompensationIn,encoderConfig.compensationTransitionDegrees,
              encoderConfig.compensationReductionIn,encoderConfig.compensationReductionFullDegrees,
              encoderConfig.slackDegrees,rotationPort);
        t.array(motorPorts);t.add(",\"motor_rpm_config\":");t.array(cartridgeRpm);
        t.add(",\"motor_watts\":");t.array(motorWatts);t.add(",\"motor_reversed\":");t.array(initialReversals);
        t.add(",\"capacity\":%u,\"chunk_ms\":%u,\"retained_runs\":2,\"buffer_replacements\":%u,"
              "\"timestamp_note\":\"read timestamps are software times, not guaranteed fresh native sensor samples; motors are diagnostic only\"}",
              capacity,chunkMs,replacements);
    } else if(id==count+1) {
        t.add("END|{\"samples\":%u,\"dropped\":%u,\"reason\":\"CHUNK_COMPLETE\"}",count,losses);
    } else {
        const bool returning=s.mode==1 && s.driverHome==cascade_home::Phase::Running;
        const bool breakaway=s.breakaway.phase != cascade_breakaway::Phase::Idle;
        const char* phase=breakaway?cascade_breakaway::phaseName(s.breakaway.phase):returning?"DRIVER_HOME":s.mode==1?
            (s.logicalCommandMv>0?"MANUAL_UP":s.logicalCommandMv<0?"MANUAL_DOWN":"MANUAL_IDLE"):
            s.mode==2?"AUTONOMOUS":"DISABLED";
        t.add("SAMPLE|{\"time_ms\":%u,\"t_ms\":%u,\"mode\":%d,\"phase\":\"%s\",\"target_in\":",
              s.timeMs,s.timeMs-start,s.mode,phase);
        t.number(breakaway?s.breakaway.targetIn:returning?switchReturnConfig.bottomIn:unknown);
        if (breakaway) {
            t.add(",\"breakaway_up_mv\":");t.number(s.breakaway.upMv?s.breakaway.upMv:unknown);
            t.add(",\"breakaway_down_mv\":");t.number(s.breakaway.downMv?s.breakaway.downMv:unknown);
            t.add(",\"breakaway_up_shaft_mv\":");t.number(s.breakaway.upShaftMv?s.breakaway.upShaftMv:unknown);
            t.add(",\"breakaway_down_shaft_mv\":");t.number(s.breakaway.downShaftMv?s.breakaway.downShaftMv:unknown);
        }
        if(s.mode==1) t.add(",\"controller_phase\":\"%s\"",cascade_home::phaseName(s.driverHome));
        t.add(",\"bottom_switch_pressed\":%s", s.bottomContact == cascade_home::BottomContact::Unavailable ?
              "null" : s.bottomContact == cascade_home::BottomContact::Pressed ? "true" : "false");
        t.add(",\"height_in\":");t.number(s.height);
        t.add(",\"speed_ips\":");t.number(s.speed);t.add(",\"raw_deg\":");t.number(s.rawDegrees);
        t.add(",\"relative_deg\":");t.number(s.relativeDegrees);
        t.add(",\"command_mv\":%d,\"motor_command_mv\":",s.logicalCommandMv);t.array(s.commandMv);
        t.add(",\"motor_deg\":");t.array(s.motorDegrees);
        t.add(",\"motor_ticks\":[");for(unsigned i=0;i<3;++i){if(i)t.add(",");if(s.motorValid[i])t.number(s.motorTicks[i]);else t.add("null");}t.add("]");
        t.add(",\"motor_stamp_ms\":[");for(unsigned i=0;i<3;++i){if(i)t.add(",");if(s.motorValid[i])t.number(s.motorStamp[i]);else t.add("null");}t.add("]");
        t.add(",\"motor_rpm\":");t.array(s.motorRpm);t.add(",\"motor_mv\":");t.array(s.motorMv);
        t.add(",\"motor_current_ma\":");t.array(s.currentMa);t.add(",\"motor_temp_c\":");t.array(s.temperatureC);
        t.add(",\"motor_connected\":");t.array(s.connected);
        t.add(",\"motor_read_start_us\":");t.array(s.motorReadStartUs);t.add(",\"motor_read_end_us\":");t.array(s.motorReadEndUs);
        t.add(",\"command_write_us\":");t.array(s.commandWriteUs);t.add(",\"command_write_ok\":");t.array(s.commandWriteOk);
        t.add(",\"rotation_read_start_us\":%u,\"rotation_read_end_us\":%u,\"rotation_valid\":%s,"
              "\"rotation_read\":%s,\"rotation_read_ms\":%u,\"diag_ms\":%u,\"reference_valid\":%s,\"sampler_us\":%u}",
              s.rotationReadStartUs,s.rotationReadEndUs,s.rotationValid?"true":"false",s.rotationRead?"true":"false",
              s.rotationReadMs,s.diagMs,s.referenceValid?"true":"false",s.samplerUs);
    }
    transmit(t);++cursor.next;
}
void writer() {
    std::array<Cursor,2> cursors;
    while(true){for(unsigned i=0;i<2;++i)send(i,cursors[i]);pros::delay(1);}
}
} // namespace
void initialize() {
    static bool initialized=false;if(initialized)return;initialized=true;
    storage.reset(new(std::nothrow) Store);
    snprintf(session,sizeof(session),"%llx-%llx",static_cast<unsigned long long>(std::time(nullptr)),
             static_cast<unsigned long long>(pros::micros()));
    if(storage) {static pros::Task task(writer,TASK_PRIORITY_DEFAULT-2,12288,"cascade-scope");}
}
void append(const Sample& sample) {
    if(!storage)return;
    if(!lock.take(0)){++missed;return;}
    storage->append(sample,missed.exchange(0));lock.give();
}
Health health() {
    if(!storage || !lock.take(0))return {};
    const auto& chunk=storage->chunk(storage->active());
    Health h{chunk.run,chunk.count,chunk.dropped+missed.load(),true};lock.give();return h;
}
} // namespace cascade_capture
