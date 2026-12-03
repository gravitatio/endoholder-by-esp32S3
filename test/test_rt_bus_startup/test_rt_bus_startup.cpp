#include <unity.h>
#include <cstdint>
#include "rt/bus_startup.h"
#include "rt/controller.h"
#include "servo_configuration.h"
using namespace rt;
void setUp() {} void tearDown() {}

struct BootBus {
    uint64_t now=0, ready_at=0;
    uint32_t probe_us=0, attempts=0, waits=0;
    bool config_ok=true;
    bool realtimeConfigMismatch() const { return !config_ok; }
    bool initRealtime() {
        ++attempts;now+=probe_us;
        return config_ok && now>=ready_at;
    }
    bool boot() {
        return initializeBusAtBoot(*this,[&]{return now;},[&](uint32_t ms){
            ++waits;now+=uint64_t(ms)*1000;
        });
    }
};

void ready_bus_has_no_startup_delay() {
    BootBus bus;
    TEST_ASSERT_TRUE(bus.boot());
    TEST_ASSERT_EQUAL_UINT32(1,bus.attempts);
    TEST_ASSERT_EQUAL_UINT32(0,bus.waits);
}
void delayed_power_up_retries_before_latching_fault() {
    BootBus bus;bus.ready_at=450000;
    const bool ready=bus.boot();
    Controller controller;
    if(!ready)controller.externalFault(Fault::BUS_CONFIG);
    TickInput in;in.now_us=bus.now+10000;in.bus_ready=ready;
    const auto out=controller.tick(in);
    TEST_ASSERT_EQUAL_INT(int(State::IDLE),int(out.snapshot.state));
    TEST_ASSERT_EQUAL_INT(int(Fault::NONE),int(out.snapshot.fault));
    TEST_ASSERT_TRUE(ready);
    TEST_ASSERT_EQUAL_UINT32(6,bus.attempts);
    TEST_ASSERT_EQUAL_UINT64(500000,bus.now);
    TEST_ASSERT_FALSE(out.write);TEST_ASSERT_FALSE(out.start_feed);
    TEST_ASSERT_EQUAL_INT(-1,out.torque);
}
void missing_bus_exhausts_bounded_startup_window() {
    BootBus bus;bus.ready_at=3000000;
    TEST_ASSERT_FALSE(bus.boot());
    TEST_ASSERT_EQUAL_UINT64(2000000,bus.now);
    TEST_ASSERT_EQUAL_UINT32(21,bus.attempts);
}
void probe_time_counts_toward_startup_deadline() {
    BootBus bus;bus.config_ok=false;bus.probe_us=73000;
    TEST_ASSERT_FALSE(bus.boot());
    TEST_ASSERT_TRUE(bus.now>=2000000 && bus.now<=2073000);
    TEST_ASSERT_TRUE(bus.attempts<21);
}
void bus_ready_on_final_attempt_is_accepted() {
    BootBus bus;bus.ready_at=2000000;
    TEST_ASSERT_TRUE(bus.boot());
    TEST_ASSERT_EQUAL_UINT64(2000000,bus.now);
}
void persistent_config_fault_stays_latched_after_late_recovery() {
    BootBus bus;bus.config_ok=false;
    const bool ready=bus.boot();
    Controller controller;
    if(!ready)controller.externalFault(Fault::BUS_CONFIG);
    TickInput in;in.now_us=bus.now+10000;in.bus_ready=ready;
    auto out=controller.tick(in);
    TEST_ASSERT_EQUAL_INT(int(Fault::BUS_CONFIG),int(out.snapshot.fault));
    TEST_ASSERT_FALSE(out.snapshot.reset_allowed);TEST_ASSERT_FALSE(out.write);
    in.bus_ready=true;in.feedback.fresh_mask=15;
    for(int tick=0;tick<12;++tick) {
        in.now_us+=10000;
        for(int i=0;i<4;++i){in.feedback.sample_us[i]=in.now_us;in.feedback.voltage[i]=120;}
        out=controller.tick(in);
    }
    TEST_ASSERT_EQUAL_INT(int(State::FAULT),int(out.snapshot.state));
    TEST_ASSERT_TRUE(out.snapshot.reset_allowed);
    TEST_ASSERT_FALSE(out.write);TEST_ASSERT_EQUAL_INT(-1,out.torque);
    Command reset;TEST_ASSERT_NULL(parseCommand("RESET,1",reset));
    in.now_us+=10000;
    for(auto& t:in.feedback.sample_us)t=in.now_us;
    out=controller.tick(in,&reset);
    TEST_ASSERT_NULL(controller.commandError());
    TEST_ASSERT_EQUAL_INT(int(State::HOLD),int(out.snapshot.state));
    TEST_ASSERT_FALSE(out.write);TEST_ASSERT_EQUAL_INT(-1,out.torque);
}
void late_power_after_boot_window_is_waiting_not_configuration_fault() {
    BootBus bus;bus.ready_at=5000000;
    bool ready=bus.boot();TEST_ASSERT_FALSE(ready);
    Controller controller;
    if(busInitializationFault(bus,ready))controller.externalFault(Fault::BUS_CONFIG);
    TickInput in;in.now_us=bus.now+10000;in.bus_ready=ready;
    auto out=controller.tick(in);
    TEST_ASSERT_EQUAL_INT(int(State::IDLE),int(out.snapshot.state));
    TEST_ASSERT_EQUAL_INT(int(Fault::NONE),int(out.snapshot.fault));
    TEST_ASSERT_FALSE(out.write);TEST_ASSERT_EQUAL_INT(-1,out.torque);
    // Retry later without RESET; there is still no automatic motor output.
    bus.now=6000000;ready=bus.initRealtime();TEST_ASSERT_TRUE(ready);
    in.now_us=bus.now;in.bus_ready=ready;in.feedback.fresh_mask=15;
    for(int i=0;i<4;i++){in.feedback.sample_us[i]=in.now_us;in.feedback.voltage[i]=120;}
    out=controller.tick(in);TEST_ASSERT_EQUAL_INT(int(State::IDLE),int(out.snapshot.state));
    TEST_ASSERT_FALSE(out.write);TEST_ASSERT_EQUAL_INT(-1,out.torque);
}
void absent_register_replies_are_not_evidence_of_wrong_configuration() {
    TEST_ASSERT_FALSE(servo_config::mismatch(-1,-1,-1,-1));
    TEST_ASSERT_FALSE(servo_config::mismatch(0,-1,0x7D,0));
    TEST_ASSERT_FALSE(servo_config::ready(false,0,0,0x7D,0));
    TEST_ASSERT_FALSE(servo_config::ready(true,0,0,-1,0));
    TEST_ASSERT_TRUE(servo_config::ready(true,0,0,0x7D,0));
}
void observed_wrong_configuration_is_still_latched() {
    TEST_ASSERT_TRUE(servo_config::mismatch(1,0,0x7D,0));
    TEST_ASSERT_TRUE(servo_config::mismatch(0,4095,0x7D,0));
    TEST_ASSERT_TRUE(servo_config::mismatch(0,0,0x79,0));
    TEST_ASSERT_TRUE(servo_config::mismatch(-1,-1,-1,1));
    BootBus bus;bus.config_ok=false;
    TEST_ASSERT_TRUE(busInitializationFault(bus,false));
}
int main() {
    UNITY_BEGIN();
    RUN_TEST(ready_bus_has_no_startup_delay);
    RUN_TEST(delayed_power_up_retries_before_latching_fault);
    RUN_TEST(missing_bus_exhausts_bounded_startup_window);
    RUN_TEST(probe_time_counts_toward_startup_deadline);
    RUN_TEST(bus_ready_on_final_attempt_is_accepted);
    RUN_TEST(persistent_config_fault_stays_latched_after_late_recovery);
    RUN_TEST(late_power_after_boot_window_is_waiting_not_configuration_fault);
    RUN_TEST(absent_register_replies_are_not_evidence_of_wrong_configuration);
    RUN_TEST(observed_wrong_configuration_is_still_latched);
    return UNITY_END();
}
