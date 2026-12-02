#include <unity.h>
#include "load_hold.h"

using moveaux::HoldResult;
void setUp(void) {}
void tearDown(void) {}

static const int16_t stopped[4] = {};
static const uint8_t flags[4] = {};
static const int16_t low[4] = {29, 29, 29, 29};
static const int16_t loaded[4] = {MOVE_LOAD_TENSION, MOVE_LOAD_TENSION, MOVE_LOAD_TENSION, MOVE_LOAD_TENSION};
static const int16_t start[4] = {1000, -1000, 0, 4000};

static HoldResult tick(moveaux::LoadHold& hold, const int16_t pos[4], const int16_t load[4],
                       uint32_t now, uint8_t freshMask = 0x0F) {
    return hold.update(pos, load, stopped, flags, freshMask, now, SERVO_CABLE_LENGTH_SIGN);
}

static HoldResult settle(moveaux::LoadHold& hold, const int16_t pos[4], const int16_t load[4], uint32_t since) {
    HoldResult result = HoldResult::NONE;
    for (uint32_t elapsed = 0; elapsed <= MOVE_LOAD_SETTLE_MS + 40; elapsed += 20)
        result = tick(hold, pos, load, since + elapsed);
    return result;
}

void test_unarmed_and_stopped_monitor_never_moves() {
    moveaux::LoadHold hold;
    TEST_ASSERT_EQUAL_INT((int)HoldResult::NONE, (int)settle(hold, start, low, 0));
    hold.arm(start);
    TEST_ASSERT_TRUE(hold.enabled());
    hold.stop();
    TEST_ASSERT_FALSE(hold.enabled());
    TEST_ASSERT_EQUAL_INT((int)HoldResult::NONE, (int)settle(hold, start, low, 200));
}

void test_load_30_does_not_trigger_but_three_settled_samples_below_30_do() {
    moveaux::LoadHold hold;
    const int16_t minimum[4] = {30, 30, 30, 30};
    hold.arm(start);
    TEST_ASSERT_EQUAL_INT((int)HoldResult::NONE, (int)settle(hold, start, minimum, 0));
    TEST_ASSERT_FALSE(hold.adjusting());
    TEST_ASSERT_EQUAL_INT((int)HoldResult::NONE, (int)tick(hold, start, low, 160));
    TEST_ASSERT_EQUAL_INT((int)HoldResult::NONE, (int)tick(hold, start, low, 180));
    TEST_ASSERT_EQUAL_INT((int)HoldResult::TARGET_CHANGED, (int)tick(hold, start, low, 200));
    const int16_t expected[4] = {1020, -980, 20, 4020};
    TEST_ASSERT_EQUAL_INT16_ARRAY(expected, hold.goal(), 4);
    TEST_ASSERT_TRUE(hold.adjusting());
}

void test_low_samples_from_different_axes_do_not_accumulate() {
    moveaux::LoadHold hold;
    hold.arm(start);
    settle(hold, start, loaded, 0);
    for (int t = 0; t < 12; ++t) {
        int16_t load[4] = {30, 30, 30, 30};
        load[t % 4] = 29;
        TEST_ASSERT_EQUAL_INT((int)HoldResult::NONE, (int)tick(hold, start, load, 160 + t * 20));
    }
    TEST_ASSERT_FALSE(hold.adjusting());
}

void test_moving_or_missing_feedback_cannot_trigger_tightening() {
    moveaux::LoadHold hold;
    hold.arm(start);
    const int16_t speed[4] = {MOVE_STILL_SPEED_REG + 1, 0, 0, 0};
    for (uint32_t t = 0; t <= 200; t += 20) {
        TEST_ASSERT_EQUAL_INT((int)HoldResult::NONE,
            (int)hold.update(start, low, speed, flags, 0x0F, t, SERVO_CABLE_LENGTH_SIGN));
    }
    settle(hold, start, loaded, 220);
    tick(hold, start, low, 380); // 低载样本 1/3
    tick(hold, start, low, 400); // 2/3
    // 单拍丢包只暂停：已确认的低载样本保留，恢复后立即凑满连续 3 次。
    TEST_ASSERT_EQUAL_INT((int)HoldResult::NONE, (int)tick(hold, start, low, 420, 0x07));
    TEST_ASSERT_EQUAL_INT((int)HoldResult::TARGET_CHANGED, (int)tick(hold, start, low, 440));
}

void test_long_missing_feedback_restarts_low_load_count() {
    moveaux::LoadHold hold;
    hold.arm(start);
    settle(hold, start, loaded, 0);
    tick(hold, start, low, 160); // 1/3
    tick(hold, start, low, 180); // 2/3
    uint32_t now = 200;
    for (int k = 0; k < MOVE_SETTLE_GAP_TICKS + 1; ++k, now += 20)
        TEST_ASSERT_EQUAL_INT((int)HoldResult::NONE, (int)tick(hold, start, low, now, 0x07));
    // 数据未知太久：静止与低载证据都作废，恢复后必须重新攒满 100 ms + 连续 3 次低载。
    TEST_ASSERT_EQUAL_INT((int)HoldResult::TARGET_CHANGED, (int)settle(hold, start, low, now));
}

void test_restoration_requires_50_and_preserves_preloaded_goals() {
    moveaux::LoadHold hold;
    const int16_t goals[4] = {1007, -993, 7, 4007};
    const int16_t mixed[4] = {29, MOVE_LOAD_TENSION, MOVE_LOAD_TENSION, MOVE_LOAD_TENSION};
    hold.arm(start, goals);
    TEST_ASSERT_EQUAL_INT((int)HoldResult::TARGET_CHANGED, (int)settle(hold, start, mixed, 0));
    TEST_ASSERT_EQUAL_INT16(1020, hold.goal()[0]);
    for (int i = 1; i < 4; ++i) TEST_ASSERT_EQUAL_INT16(goals[i], hold.goal()[i]);
    const int16_t moved[4] = {1020, -1000, 0, 4000};
    const int16_t partial[4] = {40, MOVE_LOAD_TENSION, MOVE_LOAD_TENSION, MOVE_LOAD_TENSION};
    TEST_ASSERT_EQUAL_INT((int)HoldResult::NONE, (int)tick(hold, moved, partial, 160));
    for (uint32_t t = 180; t < 260; t += 20) tick(hold, moved, partial, t);
    TEST_ASSERT_EQUAL_INT((int)HoldResult::TARGET_CHANGED, (int)tick(hold, moved, partial, 260));
    const int16_t finalPos[4] = {1035, -1000, 0, 4000};
    HoldResult result = HoldResult::NONE;
    for (uint32_t t = 280; t <= 380; t += 20) result = tick(hold, finalPos, loaded, t);
    TEST_ASSERT_EQUAL_INT((int)HoldResult::RESTORED, (int)result);
    TEST_ASSERT_EQUAL_INT16(1040, hold.goal()[0]);
    TEST_ASSERT_TRUE(hold.enabled());
    TEST_ASSERT_FALSE(hold.adjusting());
    const int16_t inBand[4] = {30, 35, 40, 49};
    for (uint32_t t = 400; t <= 600; t += 20)
        TEST_ASSERT_EQUAL_INT((int)HoldResult::NONE, (int)tick(hold, finalPos, inBand, t));
}

void test_missing_feedback_during_adjustment_times_out_and_disarms() {
    moveaux::LoadHold hold;
    hold.arm(start);
    const uint32_t begin = UINT32_MAX - 100;
    TEST_ASSERT_EQUAL_INT((int)HoldResult::TARGET_CHANGED, (int)settle(hold, start, low, begin));
    const uint32_t deadline = begin + MOVE_LOAD_SETTLE_MS + 40 + moveaux::scaledTimeout(MOVE_AUX_TIMEOUT_MS);
    TEST_ASSERT_EQUAL_INT((int)HoldResult::NONE, (int)tick(hold, start, low, deadline, 0));
    TEST_ASSERT_EQUAL_INT((int)HoldResult::TIMEOUT, (int)tick(hold, start, low, deadline + 1, 0));
    TEST_ASSERT_FALSE(hold.enabled());
    TEST_ASSERT_EQUAL_INT((int)HoldResult::NONE, (int)settle(hold, start, low, deadline + 20));
}

void test_budget_is_shared_across_repeated_restorations() {
    moveaux::LoadHold hold;
    int16_t pos[4] = {1000, -1000, 0, 4000};
    hold.arm(pos);
    uint32_t now = 0;
    for (int step = 0; step < (MOVE_TENSION_MAX_COUNTS + MOVE_TENSION_COUNTS - 1) / MOVE_TENSION_COUNTS; ++step) {
        // 每轮重新低载，但不重新 arm；不能重置累计收绳预算。
        TEST_ASSERT_EQUAL_INT((int)HoldResult::TARGET_CHANGED, (int)settle(hold, pos, low, now));
        for (int i = 0; i < 4; ++i) pos[i] = hold.goal()[i];
        now += 160;
        for (uint32_t t = 0; t < MOVE_LOAD_SETTLE_MS; t += 20) tick(hold, pos, loaded, now + t);
        TEST_ASSERT_EQUAL_INT((int)HoldResult::RESTORED,
                             (int)tick(hold, pos, loaded, now + MOVE_LOAD_SETTLE_MS));
        now += MOVE_LOAD_SETTLE_MS + 60; // 大于反馈间隔，重新确认停稳。
    }
    // A pose correction shifts the loaded goals, but must not replenish the
    // exhausted tightening allowance.
    for (int i = 0; i < 4; ++i) pos[i] += (i % 2 ? -100 : 100);
    TEST_ASSERT_TRUE(hold.retarget(pos, now));
    for (uint32_t t = 0; t < MOVE_LOAD_SETTLE_MS; t += 20) tick(hold, pos, loaded, now + t);
    TEST_ASSERT_EQUAL_INT((int)HoldResult::RESTORED,
                         (int)tick(hold, pos, loaded, now + MOVE_LOAD_SETTLE_MS));
    now += MOVE_LOAD_SETTLE_MS + 60;
    TEST_ASSERT_EQUAL_INT((int)HoldResult::LIMIT, (int)settle(hold, pos, low, now));
    TEST_ASSERT_EQUAL_UINT8(0x0F, hold.limitMask());
    TEST_ASSERT_FALSE(hold.enabled());
    TEST_ASSERT_EQUAL_INT16_ARRAY(pos, hold.goal(), 4);
}

void test_multi_turn_limit_rejects_whole_update_without_partial_write() {
    moveaux::LoadHold hold;
    const int16_t pos[4] = {1000, SERVO_MULTI_MAX_COUNTS, 1000, 1000};
    hold.arm(pos);
    TEST_ASSERT_EQUAL_INT((int)HoldResult::LIMIT, (int)settle(hold, pos, low, 0));
    TEST_ASSERT_EQUAL_UINT8(0x02, hold.limitMask());
    TEST_ASSERT_EQUAL_INT16_ARRAY(pos, hold.goal(), 4);
    TEST_ASSERT_FALSE(hold.enabled());
}

void test_static_overload_prevents_tightening_and_disarms_on_third_sample() {
    moveaux::LoadHold hold;
    const int16_t load[4] = {29, MOVE_LOAD_OVERLOAD, 29, 29};
    hold.arm(start);
    for (uint32_t t = 0; t <= 120; t += 20)
        TEST_ASSERT_EQUAL_INT((int)HoldResult::NONE, (int)tick(hold, start, load, t));
    TEST_ASSERT_EQUAL_INT((int)HoldResult::OVERLOAD, (int)tick(hold, start, load, 140));
    TEST_ASSERT_EQUAL_INT(1, hold.overloadedAxis());
    TEST_ASSERT_FALSE(hold.enabled());
    TEST_ASSERT_EQUAL_INT16_ARRAY(start, hold.goal(), 4);
}

void test_stop_cancels_active_correction_until_explicit_rearm() {
    moveaux::LoadHold hold;
    hold.arm(start);
    TEST_ASSERT_EQUAL_INT((int)HoldResult::TARGET_CHANGED, (int)settle(hold, start, low, 0));
    hold.stop();
    TEST_ASSERT_FALSE(hold.adjusting());
    TEST_ASSERT_EQUAL_INT((int)HoldResult::NONE, (int)settle(hold, start, low, 200));
    TEST_ASSERT_EQUAL_INT((int)HoldResult::NONE, (int)tick(hold, start, low, 5000));
    const int16_t newPos[4] = {2000, 1000, 500, 3000};
    hold.arm(newPos); // START或成功MOVE显式重启，使用新的位置基准。
    TEST_ASSERT_EQUAL_INT((int)HoldResult::TARGET_CHANGED, (int)settle(hold, newPos, low, 5020));
    const int16_t expected[4] = {2020, 1020, 520, 3020};
    TEST_ASSERT_EQUAL_INT16_ARRAY(expected, hold.goal(), 4);
    TEST_ASSERT_EQUAL_UINT32(1, hold.stepIndex());
}

void test_continued_position_drift_cannot_be_treated_as_static_load() {
    moveaux::LoadHold hold;
    int16_t pos[4] = {1000, -1000, 0, 4000};
    hold.arm(pos);
    for (uint32_t t = 0; t <= 500; t += 20) {
        ++pos[0];
        TEST_ASSERT_EQUAL_INT((int)HoldResult::NONE, (int)tick(hold, pos, low, t));
    }
    TEST_ASSERT_FALSE(hold.adjusting());
    TEST_ASSERT_EQUAL_INT16_ARRAY(start, hold.goal(), 4);
}

int main(int, char**) {
    UNITY_BEGIN();
    RUN_TEST(test_unarmed_and_stopped_monitor_never_moves);
    RUN_TEST(test_load_30_does_not_trigger_but_three_settled_samples_below_30_do);
    RUN_TEST(test_low_samples_from_different_axes_do_not_accumulate);
    RUN_TEST(test_moving_or_missing_feedback_cannot_trigger_tightening);
    RUN_TEST(test_long_missing_feedback_restarts_low_load_count);
    RUN_TEST(test_restoration_requires_50_and_preserves_preloaded_goals);
    RUN_TEST(test_missing_feedback_during_adjustment_times_out_and_disarms);
    RUN_TEST(test_budget_is_shared_across_repeated_restorations);
    RUN_TEST(test_multi_turn_limit_rejects_whole_update_without_partial_write);
    RUN_TEST(test_static_overload_prevents_tightening_and_disarms_on_third_sample);
    RUN_TEST(test_stop_cancels_active_correction_until_explicit_rearm);
    RUN_TEST(test_continued_position_drift_cannot_be_treated_as_static_load);
    return UNITY_END();
}
