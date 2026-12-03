#include <unity.h>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>
#include "rt/controller.h"
#include "rt/schedule.h"

using namespace rt;
void setUp() {} void tearDown() {}

// Host adapters exercise the production parser, mailbox, controller and retry
// cache together. They do not emulate UART timing, GPIO or FreeRTOS races.
struct Session {
    Controller controller;
    TargetMailbox targets;
    ReplyCache cache;
    LineReader reader;
    TickInput in;
    TickOutput out;
    Command pending;
    bool has_command=false, stop=false, feeding=false;
    int32_t remaining=0, step_position=0;
    float position[4]={2000,2000,2000,2000};
    int32_t goal[4]={2000,2000,2000,2000};
    uint16_t load[4]={60,60,60,60};
    unsigned parsed=0, starts=0, zeros=0, writes=0, ready_events=0;
    uint32_t heartbeat_seq=100000;
    std::string error, replay;

    void bytes(const char* text) {
        for(const char* p=text;*p;++p) {
            const auto result=reader.push(*p);
            TEST_ASSERT_FALSE(result==LineReader::Result::Malformed);
            TEST_ASSERT_FALSE(result==LineReader::Result::TooLong);
            if(result!=LineReader::Result::Line) continue;
            Command cmd; error.clear(); replay.clear();
            const char* e=parseCommand(reader.line(),cmd);
            if(e) {error=e;continue;}
            ++parsed;
            if(discrete(cmd.kind)) {
                const char* previous=nullptr;
                const auto match=cache.reserve(cmd.seq,reader.line(),previous);
                if(match==ReplyCache::Match::Replay) {replay=previous;continue;}
                if(match==ReplyCache::Match::Pending) continue;
                TEST_ASSERT_TRUE(match==ReplyCache::Match::New);
            }
            if(cmd.kind==Kind::HB) {
                e=controller.heartbeat(cmd.session,in.now_us);
                if(e) error=e;
            } else if(cmd.kind==Kind::TARGET) {
                if(!targets.put({cmd.seq,cmd.session,in.now_us,cmd.ttl_ms,cmd.pose})) error="NOT_READY";
            } else if(cmd.kind==Kind::STOP) {
                stop=true;feeding=false;targets.clear();
                char reply[80];std::snprintf(reply,sizeof(reply),"ACK,%u,STOP,ACCEPTED",unsigned(cmd.seq));
                cache.complete(cmd.seq,reply);
            } else {
                TEST_ASSERT_FALSE(has_command);
                pending=cmd;has_command=true;
            }
        }
    }
    void tick(bool heartbeat=true) {
        in.now_us+=10000;
        if(heartbeat && controller.snapshot().session) {
            char line[80];std::snprintf(line,sizeof(line),"HB,%u,%u\n",unsigned(++heartbeat_seq),unsigned(controller.snapshot().session));
            bytes(line);TEST_ASSERT_TRUE(error.empty());
        }
        in.feedback.fresh_mask=15;
        for(unsigned i=0;i<4;i++) {
            const float delta=std::clamp((goal[i]-position[i])*.4f,-10.f,10.f);
            position[i]+=std::abs(goal[i]-position[i])<.5f?0:delta;
            in.feedback.pos[i]=int32_t(std::lround(position[i]));
            in.feedback.speed[i]=int16_t(std::lround(delta*100));
            in.feedback.abs_load[i]=load[i];in.feedback.signed_load[i]=int16_t(load[i]);
            in.feedback.voltage[i]=120;in.feedback.temp[i]=25;in.feedback.sample_us[i]=in.now_us;
        }
        if(feeding) {
            const int direction=remaining<0?-1:1;
            step_position+=direction;
            if(remaining && !(remaining-=direction))feeding=false;
        }
        in.step_running=feeding;in.step_position=step_position;
        in.stop_requested=stop;in.has_target=targets.take(in.target);
        const auto before=controller.snapshot().state;
        out=controller.tick(in,has_command?&pending:nullptr);
        if(out.stop_stepper)feeding=false;
        if(out.start_feed && !out.stop_stepper) {feeding=true;remaining=out.feed_steps;}
        if(out.write) {++writes;for(unsigned i=0;i<4;i++)goal[i]=out.goal[i];}
        if(before==State::CALIBRATING && out.snapshot.state==State::RUN)++ready_events;
        if(has_command) {
            const char* e=controller.commandError();error=e?e:"";
            if(!e) {starts+=pending.kind==Kind::START;zeros+=pending.kind==Kind::ZERO;}
            char reply[160];
            std::snprintf(reply,sizeof(reply),"%s,%u,%s,%s",e?"ERR":"ACK",unsigned(pending.seq),pending.name,
                          e?e:(pending.kind==Kind::START?"ACCEPTED":"APPLIED"));
            if(discrete(pending.kind))cache.complete(pending.seq,reply);
        }
        has_command=false;stop=false;
    }
    void command(const char* line) {bytes(line);tick();TEST_ASSERT_TRUE_MESSAGE(error.empty(),error.c_str());}
    void ready() {
        bytes("HEL");bytes("LO,1\r\n");tick();
        TEST_ASSERT_EQUAL(int(State::IDLE),int(controller.snapshot().state));
        for(int i=0;i<12;i++)tick();
        const auto before=writes;
        command("ZERO,2\n");TEST_ASSERT_EQUAL(before,writes);
        command("START,3\n");TEST_ASSERT_EQUAL(int(State::HOMING),int(controller.snapshot().state));
        TEST_ASSERT_NOT_EQUAL(0,controller.snapshot().session);
        for(int i=0;i<120 && controller.snapshot().state!=State::RUN;i++)tick();
        TEST_ASSERT_EQUAL(int(State::RUN),int(controller.snapshot().state));
        TEST_ASSERT_EQUAL(1,ready_events);
    }
    void target(uint32_t seq,float x=1,unsigned ttl=50,uint32_t session=0) {
        char line[128];std::snprintf(line,sizeof(line),"TARGET,%u,%u,%.3f,0,0,%u\n",unsigned(seq),
                                   unsigned(session?session:controller.snapshot().session),double(x),ttl);
        bytes(line);
    }
};

void full_session_latest_target_pause_feed_and_stop() {
    Session s;s.ready();const auto session=s.controller.snapshot().session;
    for(unsigned i=0;i<1000;i++)s.target(100+i,float(i%50)*.02f);
    TEST_ASSERT_EQUAL(999,s.targets.superseded());
    s.tick();TEST_ASSERT_EQUAL(1099,s.controller.snapshot().applied_seq);
    for(int i=0;i<7;i++)s.tick();
    TEST_ASSERT_EQUAL(int(State::PAUSED),int(s.controller.snapshot().state));
    TEST_ASSERT_EQUAL(session,s.controller.snapshot().session);
    const Pose paused=s.controller.snapshot().q_ref;
    for(int i=0;i<5;i++)s.tick();
    TEST_ASSERT_FLOAT_WITHIN(.00001f,paused.x_mm,s.controller.snapshot().q_ref.x_mm);
    s.target(1100);s.tick();TEST_ASSERT_EQUAL(int(State::RUN),int(s.controller.snapshot().state));
    s.command("FEED,2000,0\n");TEST_ASSERT_TRUE(s.feeding);
    s.bytes("STOP,2001\n");TEST_ASSERT_FALSE(s.feeding);s.tick();
    TEST_ASSERT_EQUAL(0,s.controller.snapshot().session);
    s.target(1101,1,250,session);s.tick();
    TEST_ASSERT_EQUAL_STRING("NOT_RUNNING",s.controller.targetError());
    for(int i=0;i<150;i++)s.tick();
    TEST_ASSERT_EQUAL(int(State::HOLD),int(s.controller.snapshot().state));
    TEST_ASSERT_FALSE(s.feeding);
}
void retry_does_not_repeat_zero_or_start() {
    Session s;s.ready();const auto session=s.controller.snapshot().session;
    s.bytes("ZERO,2\n");TEST_ASSERT_EQUAL_STRING("ACK,2,ZERO,APPLIED",s.replay.c_str());
    s.bytes("START,3\n");TEST_ASSERT_EQUAL_STRING("ACK,3,START,ACCEPTED",s.replay.c_str());
    s.tick();TEST_ASSERT_EQUAL(1,s.zeros);TEST_ASSERT_EQUAL(1,s.starts);
    TEST_ASSERT_EQUAL(session,s.controller.snapshot().session);TEST_ASSERT_EQUAL(1,s.ready_events);
}
void fault_stops_continuous_feed_and_reset_does_not_restart() {
    Session s;s.ready();s.command("FEED,200,0\n");s.tick();TEST_ASSERT_TRUE(s.feeding);
    s.load[1]=600;s.tick();TEST_ASSERT_EQUAL(int(State::FAULT),int(s.controller.snapshot().state));
    TEST_ASSERT_FALSE(s.feeding);TEST_ASSERT_EQUAL(0,s.controller.snapshot().session);
    s.load[1]=60;for(int i=0;i<15;i++)s.tick();
    s.command("RESET,201\n");TEST_ASSERT_EQUAL(int(State::HOLD),int(s.controller.snapshot().state));
    TEST_ASSERT_FALSE(s.out.write);TEST_ASSERT_FALSE(s.feeding);
}
void debug_return_requires_new_zero() {
    Session s;s.ready();s.command("STOP,200\n");for(int i=0;i<15;i++)s.tick();
    s.command("DEBUG,201\n");TEST_ASSERT_EQUAL(int(State::DEBUG),int(s.controller.snapshot().state));
    TEST_ASSERT_FALSE(s.out.write);TEST_ASSERT_FALSE(s.feeding);
    s.controller.debugExited();for(int i=0;i<15;i++)s.tick();
    TEST_ASSERT_FALSE(s.controller.zero().valid);TEST_ASSERT_FALSE(s.controller.calibration().valid);
    s.bytes("START,202\n");s.tick();TEST_ASSERT_EQUAL_STRING("NOT_READY",s.error.c_str());
    TEST_ASSERT_FALSE(s.out.write);TEST_ASSERT_EQUAL(0,s.controller.snapshot().session);
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(full_session_latest_target_pause_feed_and_stop);
    RUN_TEST(retry_does_not_repeat_zero_or_start);
    RUN_TEST(fault_stops_continuous_feed_and_reset_does_not_restart);
    RUN_TEST(debug_return_requires_new_zero);
    return UNITY_END();
}
