#include <unity.h>
#include <string>
#include "rt/serial_output.h"
#include "rt/telemetry.h"
using namespace rt;
void setUp() {} void tearDown() {}
struct Sink {
    std::string bytes;
    int availableForWrite() const { return 256; }
    size_t write(const uint8_t* p,size_t n) { bytes.append(reinterpret_cast<const char*>(p),n);return n; }
};
void saturated_telemetry_does_not_delay_starting_past_heartbeat() {
    SerialOutput output;Sink sink;Snapshot s;
    s.boot=3809344972;s.feedback.fresh_mask=15;s.zero_valid=true;s.estimate.valid=true;
    s.sample_id=7000;s.estimate.pose={.1067f,0,.42341f};
    s.timing.read_us=1742;s.timing.calc_us=522;s.timing.write_us=11;
    s.timing.cycle_us=2342;s.timing.max_cycle_us=4422;s.timing.lateness_us=40;
    for(int i=0;i<4;i++){s.feedback.pos[i]=s.goal[i]=2000;s.feedback.voltage[i]=122;}
    uint64_t event_at=0,received_at=0;
    for(uint64_t now=1000;now<=8000000;now+=1000) {
        output.pump(now,sink);
        if(now==6001000) { event_at=now;TEST_ASSERT_TRUE(output.line("EVT,9,STARTING,session=1")); }
        if(event_at && !received_at && sink.bytes.find("EVT,9,STARTING,session=1\n")!=std::string::npos) received_at=now;
        if(now%100000==0) {
            s.time_us=now;++s.sample_id;
            char a[TxMax+1],b[TxMax+1];
            TEST_ASSERT_TRUE(stateLine(s,a,sizeof(a)));TEST_ASSERT_TRUE(cableLine(s,b,sizeof(b)));
            // The GUI also polls STATUS every two seconds.
            if(now%2000000==0) {
                TEST_ASSERT_TRUE(output.line("ACK,8,STATUS,APPLIED"));
                if(output.canSnapshot(strlen(a)+strlen(b)+2)) {TEST_ASSERT_TRUE(output.line(a));TEST_ASSERT_TRUE(output.line(b));}
            }
            if(output.canSnapshot(strlen(a)+strlen(b)+2)) {TEST_ASSERT_TRUE(output.line(a));TEST_ASSERT_TRUE(output.line(b));}
        }
    }
    TEST_ASSERT_NOT_EQUAL(0,received_at);
    TEST_ASSERT_LESS_THAN_UINT64_MESSAGE(100000,received_at-event_at,"STARTING must arrive well before the 250 ms heartbeat deadline");
}
void solicited_snapshots_cannot_build_a_reply_backlog() {
    SerialOutput output;Sink sink;
    const std::string a(600,'a'),b(600,'b');
    TEST_ASSERT_TRUE(output.canSnapshot(a.size()+b.size()+2));
    TEST_ASSERT_TRUE(output.line(a.c_str()));TEST_ASSERT_TRUE(output.line(b.c_str()));
    TEST_ASSERT_FALSE(output.canSnapshot(a.size()+b.size()+2));
    TEST_ASSERT_TRUE(output.line("ACK,9,STATUS,APPLIED"));
    for(uint64_t now=1000;now<=300000;now+=1000)output.pump(now,sink);
    TEST_ASSERT_EQUAL_STRING((a+"\n"+b+"\nACK,9,STATUS,APPLIED\n").c_str(),sink.bytes.c_str());
}
int main(){UNITY_BEGIN();RUN_TEST(saturated_telemetry_does_not_delay_starting_past_heartbeat);RUN_TEST(solicited_snapshots_cannot_build_a_reply_backlog);return UNITY_END();}
