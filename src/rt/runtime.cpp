#include "rt/runtime.h"
#include "rt/bus_startup.h"
#include "rt/controller.h"
#include "rt/model.h"
#include "rt/params_store.h"
#include "rt/schedule.h"
#include "rt/telemetry.h"
#include "rt/serial_output.h"
#include "rt/usb_serial.h"
#include "servo_bus.h"
#include "stepper.h"
#include <Preferences.h>
#include <esp_timer.h>
#include <esp_system.h>
#include <driver/usb_serial_jtag.h>
#include <hal/usb_serial_jtag_ll.h>
#include <algorithm>
#include <atomic>
#include <cstdarg>
#include <cstdio>
#include <cstring>

#ifndef RT_ESTOP_ENABLED
#define RT_ESTOP_ENABLED 1
#endif
#ifndef RT_ESTOP_PIN
#define RT_ESTOP_PIN 4
#endif
#ifndef RT_LED_PIN
#define RT_LED_PIN 5
#endif

namespace rt {
namespace {
struct UsbDriver {
    portMUX_TYPE tx_mux=portMUX_INITIALIZER_UNLOCKED;
    void begin() {
        usb_serial_jtag_driver_config_t config={};
        config.rx_buffer_size=512;config.tx_buffer_size=256;
        ESP_ERROR_CHECK(usb_serial_jtag_driver_install(&config));
    }
    int read(uint8_t* bytes,size_t n) { return usb_serial_jtag_read_bytes(bytes,n,0); }
    int write(const uint8_t* bytes,size_t n) {
        const int sent=usb_serial_jtag_write_bytes(bytes,n,0);
        // IDF 4.4 clears IN_EMPTY when the TX ring becomes empty, but its
        // write_bytes() only enables the interrupt. If no event is latched,
        // submit an empty packet to generate the next completion. Do this even
        // after a full-ring return (sent==0); queued data still needs service.
        // Driver ISR and this task are on core 0, so this critical section
        // prevents flushing a packet while the ISR is still filling it.
        portENTER_CRITICAL(&tx_mux);
        if(usb_serial_jtag_ll_txfifo_writable() &&
           !(USB_SERIAL_JTAG.int_raw.val & USB_SERIAL_JTAG_INTR_SERIAL_IN_EMPTY))
            usb_serial_jtag_ll_txfifo_flush();
        portEXIT_CRITICAL(&tx_mux);
        return sent;
    }
};
UsbDriver usb_driver;
UsbSerialPort<UsbDriver> host_serial(usb_driver);
uint64_t clockUs() { return static_cast<uint64_t>(esp_timer_get_time()); }
bool emergencyOpen() {
#if RT_ESTOP_ENABLED
    return digitalRead(RT_ESTOP_PIN)==HIGH;
#else
    return false;
#endif
}

class Nvs : public ParamStorage {
public:
    bool open() { return prefs_.begin("rcm_rt_v2",false); }
    size_t read(uint8_t key,void* out,size_t cap) override {
        const char* name=keyName(key);
        if (!prefs_.isKey(name)) return 0;
        size_t n=prefs_.getBytesLength(name);
        return n && n<=cap ? prefs_.getBytes(name,out,n) : 0;
    }
    bool write(uint8_t key,const void* bytes,size_t n) override {
        return prefs_.putBytes(keyName(key),bytes,n)==n;
    }
private:
    static const char* keyName(uint8_t key) { return key==0?"params_a":key==1?"params_b":"active"; }
    Preferences prefs_;
};

struct Published {
    Snapshot view;
    Params params;
    Zero zero;
    CalibrationData cal;
    FaultRecord fault;
};
struct Request { Command cmd; uint32_t stop_epoch; };
struct Message {
    uint32_t seq=0;
    bool complete=false, ready_cal=false;
    char line[160]={};
};
struct Heartbeat { uint32_t seq=0,session=0; uint64_t time=0; };
Nvs storage;
ServoBus bus;
Controller controller;
Schedule schedule;
TargetMailbox targets;
portMUX_TYPE mux=portMUX_INITIALIZER_UNLOCKED;
portMUX_TYPE reply_mux=portMUX_INITIALIZER_UNLOCKED;
ReplyCache cache;
Published published;
Heartbeat hb;
bool pending_hb=false;
uint32_t received_seq=0;
bool pending_stop=false;
uint32_t stop_seq=0,stop_epoch=0;
std::atomic<uint32_t> event_drop{0}, telemetry_drop{0};
enum class DebugPort : uint8_t { Normal, Released, Raw, Return };
std::atomic<DebugPort> debug_port{DebugPort::Normal};
std::atomic<bool> debug_abort{false};
QueueHandle_t requests, messages, step_events;
TaskHandle_t motion_handle;
esp_timer_handle_t timer;
bool store_open=false;
uint32_t start_seq=0,feed_seq=0,ending_seq=0,debug_seq=0;
uint32_t hal_misses=0;

void message(uint32_t seq,bool complete,bool cal,const char* fmt,...) {
    Message m;m.seq=seq;m.complete=complete;m.ready_cal=cal;
    va_list args;va_start(args,fmt);int n=vsnprintf(m.line,sizeof(m.line),fmt,args);va_end(args);
    if(n<0 || size_t(n)>=sizeof(m.line)) {++event_drop;return;}
    // Completion is durable in RAM before the lossy notification queue.
    if(complete) {portENTER_CRITICAL(&reply_mux);cache.complete(seq,m.line);portEXIT_CRITICAL(&reply_mux);}
    if(xQueueSend(messages,&m,0)!=pdTRUE) ++event_drop;
}
void wake(void*) { xTaskNotifyGive(motion_handle); }
void lamp(State s,uint64_t now) {
    const uint32_t ms=now/1000;
    bool on=s==State::RUN || (s==State::FAULT && ms%250<125) ||
        ((s==State::PAUSED || s==State::HOLD) && ms%1000<150) ||
        ((s==State::HOMING || s==State::CALIBRATING) && ms%1000<500);
    digitalWrite(RT_LED_PIN,on?HIGH:LOW);
}
Feedback feedback() {
    Feedback f;
    for(unsigned i=0;i<4;i++) {
        const auto& a=bus.samples[i];
        if(bus.axisFresh(i)) f.fresh_mask|=1u<<i;
        f.pos[i]=a.position;f.speed[i]=a.speed;f.signed_load[i]=a.signed_load;f.abs_load[i]=a.load;
        f.voltage[i]=a.voltage;f.temp[i]=a.temperature;f.moving[i]=a.moving;f.status[i]=a.status;
        f.sample_us[i]=bus.sample_us[i];
    }
    return f;
}
Published latest() {
    portENTER_CRITICAL(&mux);
    Published result=published;
    portEXIT_CRITICAL(&mux);
    return result;
}
void publish(Snapshot s) {
    s.step_position=Stepper::getPosition();s.step_running=Stepper::isRunning();
    s.telemetry_drop=telemetry_drop.load();s.event_drop=event_drop.load()+Stepper::droppedEvents();
    portENTER_CRITICAL(&mux);
    s.rx_seq=received_seq;s.superseded=targets.superseded();
    published={s,controller.params(),controller.zero(),controller.calibration(),controller.faultRecord()};
    portEXIT_CRITICAL(&mux);
}
void reply(const Command& c,const char* error) {
    if(error) { message(c.seq,true,false,"ERR,%u,%s,%s",unsigned(c.seq),c.name,error);return; }
    if(c.kind==Kind::PARAM_SET || c.kind==Kind::PARAM_SAVE) {
        message(c.seq,true,false,"ACK,%u,%s,APPLIED,rev=%u",unsigned(c.seq),c.name,unsigned(controller.params().revision));return;
    }
    const char* action=c.kind==Kind::START || c.kind==Kind::FEED || c.kind==Kind::DEBUG?"ACCEPTED":"APPLIED";
    message(c.seq,true,false,"ACK,%u,%s,%s",unsigned(c.seq),c.name,action);
}
void phaseEvents(State before,uint32_t prev_session,const Snapshot& s,bool did_stop) {
    if(s.state==State::CALIBRATING && before!=State::CALIBRATING)
        message(start_seq,false,false,"EVT,%u,PHASE,name=CALIBRATING",unsigned(start_seq));
    if(s.state==State::RUN && before==State::CALIBRATING)
        message(start_seq,false,true,"EVT,%u,READY,session=%u",unsigned(start_seq),unsigned(s.session));
    if(s.state==State::FAULT && before!=State::FAULT)
        message(0,false,false,"EVT,%u,FAULT,reason=%s,axis=%u",
                (before==State::HOMING || before==State::CALIBRATING)?unsigned(start_seq):0u,
                faultName(s.fault),controller.faultRecord().axis==255?0u:unsigned(controller.faultRecord().axis)+1);
    if((did_stop || prev_session || before==State::STOPPING) && s.state==State::HOLD)
        message(ending_seq,false,false,"EVT,%u,STOPPED,reason=%s",unsigned(ending_seq),s.pause_reason[0]?s.pause_reason:"USER");
}
void motion(void*) {
    bool bus_ready=initializeBusAtBoot(bus,clockUs,[](uint32_t ms){vTaskDelay(pdMS_TO_TICKS(ms));});
    if(busInitializationFault(bus,bus_ready)) controller.externalFault(Fault::BUS_CONFIG);
    uint32_t hz=controller.params().control_hz;
    schedule.reset(clockUs(),hz);
    Timing timing;
    bool last_overrun=false;
    uint64_t previous_begin=0,previous_deadline=0;
    uint32_t previous_period=1000000/hz;
    for(;;) {
        // Include publication and the previous loop tail in the completed cycle.
        if(previous_begin) {
            uint32_t full=clockUs()-previous_begin;
            timing.cycle_us=full;timing.max_cycle_us=std::max(timing.max_cycle_us,full);
            last_overrun=clockUs()>=previous_deadline+previous_period;
            schedule.finish(std::max(full,uint32_t(clockUs()-previous_deadline)));
            timing.deadline_miss=schedule.misses()+hal_misses;
            portENTER_CRITICAL(&mux);published.view.timing=timing;portEXIT_CRITICAL(&mux);
            previous_begin=0;
        }
        const uint64_t deadline=schedule.next(), arm=clockUs();
        if(deadline>arm) {
            ESP_ERROR_CHECK(esp_timer_start_once(timer,deadline-arm));
            ulTaskNotifyTake(pdTRUE,portMAX_DELAY);
        }
        const uint64_t began=clockUs();
        if(!schedule.due(began)) continue;
        const bool on_time=schedule.begin(began);
        TickInput in;in.estop=emergencyOpen();
        bool stop;uint32_t epoch;
        portENTER_CRITICAL(&mux);
        stop=pending_stop;pending_stop=false;
        if(stop) ending_seq=stop_seq;
        epoch=stop_epoch;
        portEXIT_CRITICAL(&mux);
        if(in.estop || stop) Stepper::stop();
        auto port=debug_port.load();
        if(port!=DebugPort::Normal) {
            if(in.estop) debug_abort.store(true);
            if(port!=DebugPort::Return) {lamp(in.estop?State::FAULT:State::DEBUG,began);continue;}
            bus_ready=bus.initRealtime();
            controller.debugExited();
            if(busInitializationFault(bus,bus_ready)) controller.externalFault(Fault::BUS_CONFIG);
            if(debug_abort.exchange(false)) controller.externalFault(Fault::ESTOP);
            debug_port.store(DebugPort::Normal);
            message(0,false,false,"EVT,0,DEBUG_EXITED");
            schedule.reset(clockUs(),hz);
            continue;
        }
        const uint64_t reading=clockUs();
        bus.syncFeedback();
        in.feedback=feedback();
        const uint64_t calculated=clockUs();
        in.now_us=calculated;
        in.bus_ready=bus_ready;
        in.step_running=Stepper::isRunning();in.step_position=Stepper::getPosition();
        in.deadline_missed=!on_time || last_overrun || calculated>=deadline+1000000/hz;
        Request req; bool has_request=!stop && xQueueReceive(requests,&req,0)==pdTRUE;
        if(has_request && req.stop_epoch!=epoch) {reply(req.cmd,"NOT_RUNNING");has_request=false;}
        // STOP may arrive during the read. Check the independent flag again before any output.
        Heartbeat beat;bool have_hb;
        portENTER_CRITICAL(&mux);
        if(pending_stop) {stop=true;ending_seq=stop_seq;pending_stop=false;}
        have_hb=pending_hb;beat=hb;pending_hb=false;
        if(stop) targets.clear(); else in.has_target=targets.take(in.target);
        portEXIT_CRITICAL(&mux);
        in.stop_requested=stop;
        if(have_hb) {
            const char* e=controller.heartbeat(beat.session,beat.time);
            if(e) message(beat.seq,false,false,"ERR,%u,HB,%s",unsigned(beat.seq),e);
        }
        const State before=controller.snapshot().state;
        const uint32_t prev_session=controller.snapshot().session;
        if(!stop && prev_session && calculated>=beat.time && !have_hb && before!=State::STOPPING) ending_seq=0;
        const uint64_t old_est=controller.snapshot().estimate.time_us;
        // Work on a private candidate. Overdue or cancelled work never commits a
        // reference which was not actually eligible to be sent this cycle.
        const bool got_target=in.has_target;
        const uint32_t got_target_seq=in.target.seq;
        Controller candidate=controller;
        TickOutput out=candidate.tick(in,has_request?&req.cmd:nullptr);
        const uint64_t computed=clockUs();
        bool cancel;
        portENTER_CRITICAL(&mux);
        cancel=pending_stop || stop_epoch!=epoch;
        if(pending_stop){stop=true;ending_seq=stop_seq;pending_stop=false;targets.clear();}
        portEXIT_CRITICAL(&mux);
        const bool emergency_now=emergencyOpen();
        const bool compute_late=computed>=deadline+1000000/hz;
        const bool discarded=cancel || emergency_now || compute_late;
        if(discarded) {
            in.now_us=computed;in.stop_requested|=cancel;in.estop|=emergency_now;
            in.deadline_missed|=compute_late;in.has_target=false;
            out=controller.tick(in,nullptr);
        } else controller=candidate;
        const uint64_t writing=clockUs();
        bool io_ok=true;
        if(out.stop_stepper) Stepper::stop();
        if(out.write) io_ok=bus.syncWritePos(out.goal,out.speed,out.acceleration);
        portENTER_CRITICAL(&mux);const bool cancelled_torque=pending_stop || stop_epoch!=epoch;portEXIT_CRITICAL(&mux);
        if(out.torque==0 || (out.torque==1 && out.write && io_ok && !cancelled_torque && !emergencyOpen())) io_ok=bus.setTorqueAll(out.torque==1) && io_ok;
        else if(out.torque==1) io_ok=false;
        // A concurrent STOP must win even if it arrived after controller.tick().
        portENTER_CRITICAL(&mux);
        bool stop_after_tick=pending_stop || stop_epoch!=epoch;
        // FEED and Core0 STOP use this same lock, so STOP cannot be overtaken by
        // a previously approved FEED between checking the flag and starting it.
        if(out.start_feed && !out.stop_stepper && io_ok && !stop_after_tick && !emergencyOpen()) {
            feed_seq=req.cmd.seq;Stepper::feed(out.feed_steps);
        }
        portEXIT_CRITICAL(&mux);
        if(!io_ok) { Stepper::stop(); controller.externalFault(Fault::WRITE_FAILED); }
        const uint64_t written=clockUs();
        const char* error=discarded?(compute_late?"BUSY":"NOT_RUNNING"):controller.commandError();
        if(!io_ok && !error) error="NOT_READY";
        if(has_request && req.cmd.kind==Kind::PARAM_SAVE && !error)
            if(!store_open || !saveParams(storage,controller.params())) error="SAVE_FAILED";
        if(has_request && req.cmd.kind==Kind::DEBUG && !error) {
            Stepper::stop();bus.shutdown();debug_seq=req.cmd.seq;
        }
        if(has_request) reply(req.cmd,error);
        if(discarded && got_target)
            message(got_target_seq,false,false,"ERR,%u,TARGET,NOT_READY",unsigned(got_target_seq));
        if(in.has_target && (controller.targetError() || out.snapshot.state==State::FAULT))
            message(in.target.seq,false,false,"ERR,%u,TARGET,%s",unsigned(in.target.seq),controller.targetError()?controller.targetError():"FAULT_LATCHED");
        if(has_request && !error && req.cmd.kind==Kind::START) {
            start_seq=req.cmd.seq;ending_seq=0;
            message(start_seq,false,false,"EVT,%u,STARTING,session=%u",unsigned(start_seq),unsigned(out.snapshot.session));
            if(out.snapshot.state==State::HOMING)
                message(start_seq,false,false,"EVT,%u,PHASE,name=HOMING",unsigned(start_seq));
            else if(out.snapshot.state==State::RUN)
                message(start_seq,false,true,"EVT,%u,READY,session=%u",unsigned(start_seq),unsigned(out.snapshot.session));
        }
        if(has_request && !error && req.cmd.kind==Kind::TORQUE && req.cmd.value==0) ending_seq=req.cmd.seq;
        phaseEvents(before,prev_session,out.snapshot,stop);
        StepEventMsg m;
        while(xQueueReceive(step_events,&m,0)==pdTRUE)
            message(feed_seq,false,false,"EVT,%u,%s,pos=%ld",unsigned(feed_seq),m.type==StepEvent::FEED_DONE?"FEED_DONE":"FEED_ABORTED",long(m.pos));
        timing.read_us=calculated-reading;timing.calc_us=writing-calculated;timing.write_us=written-writing;
        timing.lateness_us=began-deadline;
        if(out.snapshot.estimate.time_us!=old_est) {
            timing.estimator_us=timing.calc_us;
            timing.max_estimator_us=std::max(timing.max_estimator_us,timing.calc_us);
        }
        lamp(out.snapshot.state,clockUs());
        timing.cycle_us=clockUs()-began;
        out.snapshot.timing=timing;publish(out.snapshot);
        if(has_request && !error && req.cmd.kind==Kind::DEBUG) debug_port.store(DebugPort::Released);
        if(controller.params().control_hz!=hz) {
            hz=controller.params().control_hz;schedule.reset(clockUs(),hz);last_overrun=false;
        }
        if(!bus_ready && (stoppedState(out.snapshot.state) || out.snapshot.state==State::FAULT) && out.snapshot.sample_id%(hz*2)==0) {
            bus_ready=bus.initRealtime();
            if(busInitializationFault(bus,bus_ready))controller.externalFault(Fault::BUS_CONFIG);
        }
        previous_begin=began;previous_deadline=deadline;previous_period=1000000/hz;
    }
}


SerialOutput output;
LineReader reader;
struct Export {
    bool active=false;size_t index=0;
    Kind kind=Kind::UNKNOWN;uint32_t seq=0;
    Published data;
} export_job;
void snapshotLines(const Snapshot& s) {
    char a[TxMax+1],b[TxMax+1];
    if(!stateLine(s,a,sizeof(a)) || !cableLine(s,b,sizeof(b)) ||
       !output.canSnapshot(strlen(a)+strlen(b)+2)) {++telemetry_drop;return;}
    output.line(a);output.line(b);
}
void snapshotCal(uint32_t seq,const CalibrationData& cal) {
    char line[180];
    for(unsigned i=0;i<4;i++) if(calLine(seq,cal,i,line,sizeof(line))) {
        if(!output.line(line)) ++event_drop;
    }
}
void runExport() {
    if(!export_job.active || output.available()<512) return;
    auto& j=export_job;
    if(j.kind==Kind::CAL_GET) {
        if(j.index<4) {
            char line[180];
            if(calLine(j.seq,j.data.cal,j.index,line,sizeof(line))) output.line(line);
            j.index++;return;
        }
    } else {
        const auto& p=j.data.params;
        if(j.index<paramCount()) {
            char field[96],line[480];size_t used=snprintf(line,sizeof(line),"PARAM,%u,rev=%u",unsigned(j.seq),unsigned(p.revision));
            while(j.index<paramCount() && formatParam(p,j.index,field,sizeof(field)) && used+strlen(field)+2<sizeof(line)) {
                line[used++]=',';strcpy(line+used,field);used+=strlen(field);++j.index;
            }
            output.line(line);return;
        }
        if(j.index++==paramCount()) {
            output.fmt("PARAM,%u,rev=%u,workspace_side_mm=85,voltage_min=%u,voltage_max=%u,temperature_max=%u,firmware_version=2",unsigned(j.seq),unsigned(p.revision),VoltageMin,VoltageMax,TemperatureMax);
            return;
        }
        if(j.index==paramCount()+2) {
            const auto& z=j.data.zero;
            if(z.valid) {
                int lo[4],hi[4];for(unsigned i=0;i<4;i++) {
                    lo[i]=std::max(-SERVO_MULTI_MAX_COUNTS,int(z.pos[i])-SERVO_TRAVEL_LIMIT_COUNTS);
                    hi[i]=std::min(SERVO_MULTI_MAX_COUNTS,int(z.pos[i])+SERVO_TRAVEL_LIMIT_COUNTS);
                }
                output.fmt("PARAM,%u,rev=%u,mechanical_min=%d/%d/%d/%d,mechanical_max=%d/%d/%d/%d",unsigned(j.seq),unsigned(p.revision),lo[0],lo[1],lo[2],lo[3],hi[0],hi[1],hi[2],hi[3]);
            } else output.fmt("PARAM,%u,rev=%u,mechanical_min=?,mechanical_max=?",unsigned(j.seq),unsigned(p.revision));
            return;
        }
    }
    output.fmt("END,%u",unsigned(j.seq));j.active=false;
}
void directError(const Command& c,const char* code,bool cached=false) {
    char err[120];
    snprintf(err,sizeof(err),"ERR,%u,%s,%s",unsigned(c.seq),c.name,code);
    if(cached) {portENTER_CRITICAL(&reply_mux);cache.complete(c.seq,err);portEXIT_CRITICAL(&reply_mux);}
    if(!output.line(err)) ++event_drop;
}
void dispatch(const char* raw) {
    Command c;
    if(const char* error=parseCommand(raw,c)) { directError(c,error);return; }
    const bool cached=discrete(c.kind);
    ReplyCache::Match match=ReplyCache::Match::New;
    if(cached) {
        const char* response=nullptr;
        portENTER_CRITICAL(&reply_mux);match=cache.reserve(c.seq,raw,response);portEXIT_CRITICAL(&reply_mux);
        if(match==ReplyCache::Match::Conflict) {directError(c,"SEQ_CONFLICT");return;}
        if(match==ReplyCache::Match::Replay) {if(!output.line(response))++event_drop;return;}
        if(match==ReplyCache::Match::Pending)return;
        if(match==ReplyCache::Match::Full && c.kind!=Kind::STOP) {directError(c,"BUSY");return;}
    }
    if(c.kind==Kind::STOP) {
        // The lock invalidates queued actions and targets atomically. STOP never waits
        // for queue capacity, reply bandwidth or the motion owner's next sync read.
        portENTER_CRITICAL(&mux);
        ++stop_epoch;pending_stop=true;stop_seq=c.seq;targets.clear();pending_hb=false;
        Stepper::stop();
        portEXIT_CRITICAL(&mux);
        char ack[64];snprintf(ack,sizeof(ack),"ACK,%u,STOP,ACCEPTED",unsigned(c.seq));
        if(match==ReplyCache::Match::New) {portENTER_CRITICAL(&reply_mux);cache.complete(c.seq,ack);portEXIT_CRITICAL(&reply_mux);}
        if(!output.line(ack))++event_drop;
        return;
    }
    const Published p=latest();
    const auto& s=p.view;
    if(c.kind==Kind::HELLO) {
        if(!output.fmt("INFO,%u,proto=2,boot=%u,session=%u,state=%s,cap=TARGET|CAL_GET|PARAM|DEBUG|FEED|TORQUE|HB|STOP",unsigned(c.seq),unsigned(s.boot),unsigned(s.session),stateName(s.state)))++event_drop;
        return;
    }
    if(c.kind==Kind::STATUS) {
        if(!output.fmt("ACK,%u,STATUS,APPLIED",unsigned(c.seq))) ++event_drop;
        snapshotLines(s);return;
    }
    if(c.kind==Kind::CAL_GET || c.kind==Kind::PARAM_GET) {
        if(export_job.active) {directError(c,"BUSY");return;}
        if(c.kind==Kind::CAL_GET && !p.cal.valid) {directError(c,"NOT_CALIBRATED");return;}
        export_job={true,0,c.kind,c.seq,p};return;
    }
    if(c.kind==Kind::HB || c.kind==Kind::TARGET) {
        if(!c.session || c.session!=s.session || !sessionState(s.state)) {directError(c,"NOT_RUNNING");return;}
        const uint64_t now=clockUs();
        if(c.kind==Kind::HB) {
            portENTER_CRITICAL(&mux);
            bool accepted=!pending_stop;
            if(accepted){hb={c.seq,c.session,now};pending_hb=true;}
            portEXIT_CRITICAL(&mux);
            if(!accepted)directError(c,"NOT_RUNNING");
        } else {
            if(s.state!=State::PAUSED && s.state!=State::RUN) { directError(c,"NOT_RUNNING");return; }
            if(!insideWorkspace(p.params,c.pose)) {directError(c,"OUT_OF_RANGE");return;}
            portENTER_CRITICAL(&mux);
            bool accepted=!pending_stop && targets.put({c.seq,c.session,now,c.ttl_ms,c.pose});
            if(accepted)received_seq=c.seq;
            portEXIT_CRITICAL(&mux);
            if(accepted) { if(!output.fmt("ACK,%u,TARGET,RECEIVED",unsigned(c.seq))) ++event_drop; }
            else directError(c,"NOT_READY");
        }
        return;
    }
    Request r;r.cmd=c;
    portENTER_CRITICAL(&mux);
    r.stop_epoch=stop_epoch;bool blocked=pending_stop;
    portEXIT_CRITICAL(&mux);
    if(blocked || xQueueSend(requests,&r,0)!=pdTRUE) directError(c,"BUSY",cached);
}
void rawBridge() {
    // Defer prefix bytes until we can distinguish an escape from raw traffic.
    static unsigned prefix=0;static uint64_t prefix_us=0;
    static constexpr uint8_t escape[]={'+','+','+','\n'};
    bool done=debug_abort.load() || emergencyOpen();
    if(prefix && clockUs()-prefix_us>100000 && Serial1.availableForWrite()>=int(prefix)) {
        Serial1.write(escape,prefix);prefix=0;
    }
    for(unsigned i=0;!done && i<96 && host_serial.available() && Serial1.availableForWrite()>=6;i++) {
        const int c=host_serial.read();
        if(c==escape[prefix]) {
            prefix_us=clockUs();if(++prefix==sizeof(escape)) {prefix=0;done=true;}
        } else {
            if(prefix) Serial1.write(escape,prefix);
            prefix=0;
            if(c=='+') {prefix=1;prefix_us=clockUs();}
            else Serial1.write(uint8_t(c));
        }
    }
    for(unsigned i=0;!done && i<96 && Serial1.available();i++) {
        // Consume a bus byte only after USB accepts it; a full USB TX ring
        // must not silently discard raw debug responses.
        if(host_serial.write(uint8_t(Serial1.peek()))!=1)break;
        Serial1.read();
    }
    if(done) {prefix=0;Serial1.end();debug_port.store(DebugPort::Return);}
}
void usb(void*) {
    // Install on the USB task's core. Only the IDF driver owns the peripheral;
    // do not also call Arduino HWCDC Serial.begin()/write()/flush().
    usb_driver.begin();
    bool ready_line=false;
    uint64_t next_telemetry=0;
    for(;;) {
        auto port=debug_port.load();
        if(port==DebugPort::Raw) {rawBridge();vTaskDelay(1);continue;}
        if(port==DebugPort::Return) {vTaskDelay(1);continue;}
        const uint64_t now=clockUs();output.pump(now,host_serial);
        // Consume completion records even when the host is congested, so retries
        // remain idempotent and can retrieve a lost ACK.
        Message m;
        for(int i=0;i<16 && xQueueReceive(messages,&m,0)==pdTRUE;i++) {
            if(!output.line(m.line))++event_drop;
            if(m.ready_cal) snapshotCal(m.seq,latest().cal);
        }
        if(port==DebugPort::Released) {
            if(debug_abort.load() || emergencyOpen()) {
                ready_line=false;export_job.active=false;debug_port.store(DebugPort::Return);
                vTaskDelay(1);continue;
            }
            if(!ready_line) {export_job.active=false;ready_line=output.fmt("EVT,%u,DEBUG_READY",unsigned(debug_seq));}
            else if(output.empty()) {
                ready_line=false;
                if(debug_abort.load() || emergencyOpen()) debug_port.store(DebugPort::Return);
                else {Serial1.begin(SERVO_UART_BAUD,SERIAL_8N1,SERVO_UART_RX_PIN,SERVO_UART_TX_PIN);debug_port.store(DebugPort::Raw);}
            }
            vTaskDelay(1);continue;
        }
        for(unsigned i=0;i<256 && host_serial.available()>0;i++) {
            auto result=reader.push(char(host_serial.read()));
            if(result==LineReader::Result::Line) dispatch(reader.line());
            else if(result==LineReader::Result::TooLong) output.line("ERR,0,?,LINE_TOO_LONG");
            else if(result==LineReader::Result::Malformed) output.line("ERR,0,?,PARSE");
        }
        runExport();
        if(now>=next_telemetry) {
            auto p=latest();
            next_telemetry=now+1000000/std::max(1u,p.params.telemetry_hz);
            if(p.view.sample_id)snapshotLines(p.view);
        }
        vTaskDelay(1);
    }
}
} // namespace

void startRuntime() {
#if RT_ESTOP_ENABLED
    pinMode(RT_ESTOP_PIN,INPUT_PULLUP);
#endif
    pinMode(RT_LED_PIN,OUTPUT);
    requests=xQueueCreate(8,sizeof(Request));messages=xQueueCreate(40,sizeof(Message));
    step_events=xQueueCreate(8,sizeof(StepEventMsg));
    if(!requests || !messages || !step_events) abort();
    Stepper::init(step_events);Stepper::stop();
    Params params;
    store_open=storage.open();
    bool loaded=store_open && loadParams(storage,params);
#ifndef RT_ALLOW_200HZ
    if(params.control_hz==200) {params=Params{};loaded=false;}
#endif
    controller=Controller(params,esp_random(),&benchStartupProfile);
    publish(controller.snapshot());
    if(!loaded)message(0,false,false,"EVT,0,PARAM_DEFAULTS");
    esp_timer_create_args_t args={};args.callback=&wake;args.name="rcm_tick";
    ESP_ERROR_CHECK(esp_timer_create(&args,&timer));
    if(xTaskCreatePinnedToCore(motion,"rcm_motion",12288,nullptr,4,&motion_handle,1)!=pdPASS ||
       xTaskCreatePinnedToCore(usb,"rcm_usb",16384,nullptr,2,nullptr,0)!=pdPASS) abort();
}
} // namespace rt
