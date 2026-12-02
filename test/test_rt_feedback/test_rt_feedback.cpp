#include <unity.h>
#include <cstdint>
// Match Arduino.h's function-like macro. Native tests previously omitted it,
// hiding the firmware-only collision with a local decoder named word.
static inline uint16_t makeWord(uint16_t value) { return value; }
#define word(...) makeWord(__VA_ARGS__)
#include "servo_feedback.h"
#undef word
void setUp() {} void tearDown() {}
void decode_full_block() {
    const uint8_t bytes[11]={0x00,0x90,0x64,0x80,0x3c,0x04,120,31,0,4,1};
    ServoSample s=decodeServoFeedback(bytes);
    TEST_ASSERT_EQUAL(-4096,s.position); TEST_ASSERT_EQUAL(-100,s.speed);
    TEST_ASSERT_EQUAL(-60,s.signed_load); TEST_ASSERT_EQUAL(60,s.load);
    TEST_ASSERT_EQUAL(120,s.voltage); TEST_ASSERT_EQUAL(31,s.temperature);
    TEST_ASSERT_EQUAL(4,s.status); TEST_ASSERT_EQUAL(1,s.moving);
}
void decode_positive_feedback_reads_bytes_not_offsets() {
    const uint8_t bytes[11]={0x34,0x12,0x78,0x00,0x64,0x00,123,35,0,0,0};
    ServoSample s=decodeServoFeedback(bytes);
    TEST_ASSERT_EQUAL(0x1234,s.position);
    TEST_ASSERT_EQUAL(120,s.speed);
    TEST_ASSERT_EQUAL(100,s.signed_load);
    TEST_ASSERT_EQUAL(100,s.load);
}
int main() {
    UNITY_BEGIN();
    RUN_TEST(decode_full_block);
    RUN_TEST(decode_positive_feedback_reads_bytes_not_offsets);
    return UNITY_END();
}
