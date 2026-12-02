// MOVE 起步放绳与终点张紧：不依赖串口，用位置/Load 反馈验证动作顺序。
#include <unity.h>
#include "move_aux.h"

void setUp(void) {}
void tearDown(void) {}

static const int8_t kLengthSign[4] = {+1, -1, +1, -1};

void test_configured_release_decreases_raw_counts_on_all_axes(void) {
    moveaux::Adjustment aux;
    const int16_t pos[4] = {1000, -1000, 20, -20};
    const int16_t expected[4] = {970, -1030, -10, -50};
    TEST_ASSERT_TRUE(aux.beginRelax(pos, SERVO_CABLE_LENGTH_SIGN));
    TEST_ASSERT_EQUAL_INT16_ARRAY(expected, aux.goal, 4);
}

void test_configured_tension_increases_raw_counts_on_all_axes(void) {
    moveaux::Adjustment aux;
    const int16_t pos[4] = {1000, -1000, -20, 20};
    const int16_t load[4] = {0, 0, 0, 0};
    const int16_t expected[4] = {1020, -980, 0, 40};
    aux.beginTension(pos);
    TEST_ASSERT_FALSE(aux.advanceTension(pos, load, SERVO_CABLE_LENGTH_SIGN, 0x0F));
    TEST_ASSERT_EQUAL_INT16_ARRAY(expected, aux.goal, 4);
}

void test_single_static_high_load_sample_does_not_abort(void) {
    moveaux::OverloadGuard guard;
    const int16_t recorded[4] = {244, 228, 204, 252};
    const int16_t recovered[4] = {0, 0, 0, 0};
    TEST_ASSERT_EQUAL_INT(-1, guard.update(recorded, 0x0F));
    for (int tick = 0; tick < MOVE_OVERLOAD_TICKS; ++tick)
        TEST_ASSERT_EQUAL_INT(-1, guard.update(recovered, 0x0F));
}

void test_sustained_load_trips_on_third_sample_at_threshold(void) {
    moveaux::OverloadGuard guard;
    const int16_t load[4] = {0, 0, MOVE_LOAD_OVERLOAD, 0};
    for (int tick = 1; tick < MOVE_OVERLOAD_TICKS; ++tick)
        TEST_ASSERT_EQUAL_INT(-1, guard.update(load, 0x0F));
    TEST_ASSERT_EQUAL_INT(2, guard.update(load, 0x0F));
}

void test_alternating_overloaded_axes_do_not_share_a_counter(void) {
    moveaux::OverloadGuard guard;
    for (int tick = 0; tick < 12; ++tick) {
        int16_t load[4] = {0, 0, 0, 0};
        load[tick % 4] = MOVE_LOAD_OVERLOAD;
        TEST_ASSERT_EQUAL_INT(-1, guard.update(load, 0x0F));
    }
}

void test_load_below_threshold_breaks_consecutive_samples(void) {
    moveaux::OverloadGuard guard;
    const int16_t high[4] = {MOVE_LOAD_OVERLOAD, 0, 0, 0};
    const int16_t low[4] = {MOVE_LOAD_OVERLOAD - 1, 0, 0, 0};
    for (int tick = 1; tick < MOVE_OVERLOAD_TICKS; ++tick)
        TEST_ASSERT_EQUAL_INT(-1, guard.update(high, 0x0F));
    TEST_ASSERT_EQUAL_INT(-1, guard.update(low, 0x0F));
    TEST_ASSERT_EQUAL_INT(-1, guard.update(high, 0x0F));
}

void test_missing_feedback_cannot_reuse_stale_load(void) {
    moveaux::OverloadGuard guard;
    const int16_t high[4] = {MOVE_LOAD_OVERLOAD, 0, 0, 0};
    for (int tick = 1; tick < MOVE_OVERLOAD_TICKS; ++tick)
        TEST_ASSERT_EQUAL_INT(-1, guard.update(high, 0x0F));
    for (int tick = 0; tick < 4; ++tick)
        TEST_ASSERT_EQUAL_INT(-1, guard.update(high, 0x0E));
    TEST_ASSERT_EQUAL_INT(-1, guard.update(high, 0x0F));
}

void test_other_missing_axis_does_not_mask_fresh_axis_overload(void) {
    moveaux::OverloadGuard guard;
    const int16_t high[4] = {0, MOVE_LOAD_OVERLOAD, 0, 0};
    for (int tick = 1; tick < MOVE_OVERLOAD_TICKS; ++tick)
        TEST_ASSERT_EQUAL_INT(-1, guard.update(high, 0x0E));
    TEST_ASSERT_EQUAL_INT(1, guard.update(high, 0x0E));
}

void test_new_target_resets_overload_history(void) {
    moveaux::OverloadGuard guard;
    const int16_t high[4] = {MOVE_LOAD_OVERLOAD, 0, 0, 0};
    for (int tick = 1; tick < MOVE_OVERLOAD_TICKS; ++tick)
        TEST_ASSERT_EQUAL_INT(-1, guard.update(high, 0x0F));
    guard.reset();
    TEST_ASSERT_EQUAL_INT(-1, guard.update(high, 0x0F));
}

// 单拍丢包不应抹掉已经累计的超限证据，否则偶发丢包会让过载判定永远凑不满。
void test_short_feedback_gap_keeps_overload_history(void) {
    moveaux::OverloadGuard guard;
    const int16_t high[4] = {MOVE_LOAD_OVERLOAD, 0, 0, 0};
    for (int tick = 1; tick < MOVE_OVERLOAD_TICKS; ++tick)
        TEST_ASSERT_EQUAL_INT(-1, guard.update(high, 0x0F));
    TEST_ASSERT_EQUAL_INT(-1, guard.update(high, 0x0E)); // 本路丢包：只暂停计数
    TEST_ASSERT_EQUAL_INT(0, guard.update(high, 0x0F));
}

// 到位后的高负载是保持张力：只有达到 MOVE_LOAD_HARD_ABORT 才算过载。
void test_at_goal_axis_needs_hard_limit_before_overload(void) {
    moveaux::OverloadGuard guard;
    const int16_t soft[4] = {MOVE_LOAD_OVERLOAD, 0, 0, 0};
    for (int tick = 0; tick < MOVE_OVERLOAD_TICKS + 2; ++tick)
        TEST_ASSERT_EQUAL_INT(-1, guard.update(soft, 0x0F, 0x01));
    const int16_t hard[4] = {MOVE_LOAD_HARD_ABORT, 0, 0, 0};
    for (int tick = 1; tick < MOVE_OVERLOAD_TICKS; ++tick)
        TEST_ASSERT_EQUAL_INT(-1, guard.update(hard, 0x0F, 0x01));
    TEST_ASSERT_EQUAL_INT(0, guard.update(hard, 0x0F, 0x01));
}

void test_release_all_axes_in_cable_length_direction(void) {
    moveaux::Adjustment aux;
    const int16_t pos[4] = {1000, -1000, 4090, -4090};
    TEST_ASSERT_TRUE(aux.beginRelax(pos, kLengthSign));
    const int16_t expected[4] = {1030, -1030, 4120, -4120};
    TEST_ASSERT_EQUAL_INT16_ARRAY(expected, aux.goal, 4);
}

void test_release_rejects_incomplete_travel_before_any_axis_moves(void) {
    moveaux::Adjustment aux;
    const int16_t pos[4] = {0, 0, SERVO_MULTI_MAX_COUNTS - 10, 0};
    TEST_ASSERT_FALSE(aux.beginRelax(pos, kLengthSign));
    const int16_t unchanged[4] = {0, 0, 0, 0};
    TEST_ASSERT_EQUAL_INT16_ARRAY(unchanged, aux.goal, 4);
    const int16_t reverseLimit[4] = {0, -SERVO_MULTI_MAX_COUNTS + 10, 0, 0};
    TEST_ASSERT_FALSE(aux.beginRelax(reverseLimit, kLengthSign));
}

void test_release_waits_for_every_axis_and_keeps_original_goal(void) {
    moveaux::Adjustment aux;
    const int16_t start[4] = {0, 0, 0, 0};
    TEST_ASSERT_TRUE(aux.beginRelax(start, kLengthSign));
    int32_t goal[4];
    for (int i = 0; i < 4; ++i) goal[i] = aux.goal[i];
    TEST_ASSERT_FALSE(moveaux::atGoal(start, goal, MovePhase::PRE_RELAXING));
    const int16_t partial[4] = {30, -30, 30, (int16_t)(-30 + MOVE_RELAX_TOL_COUNTS + 1)};
    for (int tick = 0; tick < 5; ++tick)
        TEST_ASSERT_FALSE(moveaux::atGoal(partial, goal, MovePhase::PRE_RELAXING));
    const int16_t expected[4] = {30, -30, 30, -30};
    TEST_ASSERT_EQUAL_INT16_ARRAY(expected, aux.goal, 4);
    const int16_t reached[4] = {25, -35, 35, -25};
    TEST_ASSERT_TRUE(moveaux::atGoal(reached, goal, MovePhase::PRE_RELAXING));
}

void test_tension_starts_from_actual_position_and_retracts(void) {
    moveaux::Adjustment aux;
    const int16_t pos[4] = {1000, -1000, 4090, -4090};
    const int16_t load[4] = {0, 0, 0, 0};
    aux.beginTension(pos);
    TEST_ASSERT_FALSE(aux.advanceTension(pos, load, kLengthSign, 0x0F));
    const int16_t expected[4] = {980, -980, 4070, -4070};
    TEST_ASSERT_EQUAL_INT16_ARRAY(expected, aux.goal, 4);
}

void test_tension_waits_for_previous_step_before_adding_another(void) {
    moveaux::Adjustment aux;
    const int16_t pos[4] = {1000, -1000, 1000, -1000};
    const int16_t load[4] = {0, 0, 0, 0};
    aux.beginTension(pos);
    TEST_ASSERT_FALSE(aux.advanceTension(pos, load, kLengthSign, 0x0F));
    const int16_t oneStep[4] = {980, -980, 980, -980};
    const int16_t outside[4] = {(int16_t)(980 + MOVE_TENSION_TOL_COUNTS + 1),
                              (int16_t)(-980 - MOVE_TENSION_TOL_COUNTS - 1),
                              (int16_t)(980 + MOVE_TENSION_TOL_COUNTS + 1),
                              (int16_t)(-980 - MOVE_TENSION_TOL_COUNTS - 1)};
    for (int tick = 0; tick < 8; ++tick) {
        TEST_ASSERT_FALSE(aux.advanceTension(outside, load, kLengthSign, 0x0F));
        TEST_ASSERT_EQUAL_INT16_ARRAY(oneStep, aux.goal, 4);
    }
    const int16_t partial[4] = {980, -980, outside[2], outside[3]};
    TEST_ASSERT_FALSE(aux.advanceTension(partial, load, kLengthSign, 0x0F));
    const int16_t next[4] = {960, -960, 980, -980};
    TEST_ASSERT_EQUAL_INT16_ARRAY(next, aux.goal, 4);
}

void test_tension_finishes_on_settled_load_before_position_arrives(void) {
    moveaux::Adjustment aux;
    const int16_t start[4] = {1000, -1000, 1000, -1000};
    const int16_t zeroLoad[4] = {0, 0, 0, 0};
    aux.beginTension(start);
    aux.advanceTension(start, zeroLoad, kLengthSign, 0x0F);
    const int16_t partial[4] = {(int16_t)(980 + MOVE_TENSION_TOL_COUNTS + 1),
                              (int16_t)(-980 - MOVE_TENSION_TOL_COUNTS - 1),
                              (int16_t)(980 + MOVE_TENSION_TOL_COUNTS + 1),
                              (int16_t)(-980 - MOVE_TENSION_TOL_COUNTS - 1)};
    const int16_t loaded[4] = {MOVE_LOAD_TENSION, MOVE_LOAD_TENSION, MOVE_LOAD_TENSION, MOVE_LOAD_TENSION};
    TEST_ASSERT_FALSE(aux.advanceTension(partial, loaded, kLengthSign, 0));
    TEST_ASSERT_TRUE(aux.advanceTension(partial, loaded, kLengthSign, 0x0F));
    const int16_t reached[4] = {980, -980, 980, -980};
    TEST_ASSERT_EQUAL_INT16_ARRAY(reached, aux.goal, 4);
    TEST_ASSERT_TRUE(aux.advanceTension(reached, loaded, kLengthSign, 0x0F));
    TEST_ASSERT_FALSE(aux.advanceTension(partial, zeroLoad, kLengthSign, 0x0F));
    TEST_ASSERT_EQUAL_INT16_ARRAY(reached, aux.goal, 4);
}

void test_tension_travel_limit_does_not_count_as_load_success(void) {
    moveaux::Adjustment aux;
    int16_t pos[4] = {1000, -1000, 1000, -1000};
    const int16_t zeroLoad[4] = {0, 0, 0, 0};
    aux.beginTension(pos);
    const int stepCount = (MOVE_TENSION_MAX_COUNTS + MOVE_TENSION_COUNTS - 1) / MOVE_TENSION_COUNTS;
    for (int step = 1; step <= stepCount; ++step) {
        TEST_ASSERT_FALSE(aux.advanceTension(pos, zeroLoad, kLengthSign, 0x0F));
        const int travel = step * MOVE_TENSION_COUNTS < MOVE_TENSION_MAX_COUNTS
            ? step * MOVE_TENSION_COUNTS : MOVE_TENSION_MAX_COUNTS;
        TEST_ASSERT_EQUAL_INT16(1000 - travel, aux.goal[0]);
        TEST_ASSERT_EQUAL_INT16(-1000 + travel, aux.goal[1]);
        int16_t outside[4];
        for (int i = 0; i < 4; ++i)
            outside[i] = aux.goal[i] + kLengthSign[i] * (MOVE_TENSION_TOL_COUNTS + 1);
        TEST_ASSERT_FALSE(aux.advanceTension(outside, zeroLoad, kLengthSign, 0x0F));
        TEST_ASSERT_EQUAL_INT16(1000 - travel, aux.goal[0]);
        TEST_ASSERT_EQUAL_INT16(-1000 + travel, aux.goal[1]);
        for (int i = 0; i < 4; ++i) pos[i] = aux.goal[i];
    }
    TEST_ASSERT_FALSE(aux.advanceTension(pos, zeroLoad, kLengthSign, 0x0F));
    const int16_t expected[4] = {1000 - MOVE_TENSION_MAX_COUNTS, -1000 + MOVE_TENSION_MAX_COUNTS,
                                1000 - MOVE_TENSION_MAX_COUNTS, -1000 + MOVE_TENSION_MAX_COUNTS};
    TEST_ASSERT_EQUAL_INT16_ARRAY(expected, aux.goal, 4);
    TEST_ASSERT_EQUAL_UINT8(0x0F, aux.limitMask());
    const int16_t loaded[4] = {MOVE_LOAD_TENSION, MOVE_LOAD_TENSION, MOVE_LOAD_TENSION, MOVE_LOAD_TENSION};
    TEST_ASSERT_TRUE(aux.advanceTension(pos, loaded, kLengthSign, 0x0F));
    TEST_ASSERT_EQUAL_UINT8(0, aux.limitMask());
}

void test_tension_finishes_axes_independently(void) {
    moveaux::Adjustment aux;
    int16_t pos[4] = {1000, -1000, 1000, -1000};
    const int16_t load[4] = {MOVE_LOAD_TENSION, 0, MOVE_LOAD_TENSION, 0};
    aux.beginTension(pos);
    for (int step = 0; step < (MOVE_TENSION_MAX_COUNTS + MOVE_TENSION_COUNTS - 1) / MOVE_TENSION_COUNTS; ++step) {
        TEST_ASSERT_FALSE(aux.advanceTension(pos, load, kLengthSign, 0x0F));
        TEST_ASSERT_EQUAL_INT16(1000, aux.goal[0]);
        TEST_ASSERT_EQUAL_INT16(1000, aux.goal[2]);
        for (int i = 0; i < 4; ++i) pos[i] = aux.goal[i];
    }
    TEST_ASSERT_FALSE(aux.advanceTension(pos, load, kLengthSign, 0x0F));
}

void test_tension_preserves_multi_turn_limits(void) {
    moveaux::Adjustment aux;
    int16_t pos[4] = {-SERVO_MULTI_MAX_COUNTS + 10, SERVO_MULTI_MAX_COUNTS - 10, 0, 0};
    const int16_t load[4] = {0, 0, MOVE_LOAD_TENSION, MOVE_LOAD_TENSION};
    aux.beginTension(pos);
    TEST_ASSERT_FALSE(aux.advanceTension(pos, load, kLengthSign, 0x0F));
    TEST_ASSERT_EQUAL_INT16(-SERVO_MULTI_MAX_COUNTS, aux.goal[0]);
    TEST_ASSERT_EQUAL_INT16(SERVO_MULTI_MAX_COUNTS, aux.goal[1]);
    for (int i = 0; i < 4; ++i) pos[i] = aux.goal[i];
    TEST_ASSERT_FALSE(aux.advanceTension(pos, load, kLengthSign, 0x0F));
    TEST_ASSERT_EQUAL_UINT8(0x03, aux.limitMask());
}

void test_tension_low_load_advances_within_configured_window(void) {
    moveaux::Adjustment aux;
    const int16_t start[4] = {1000, -1000, 1000, -1000};
    const int16_t low[4] = {(MOVE_LOAD_TENSION - 1), (MOVE_LOAD_TENSION - 1), (MOVE_LOAD_TENSION - 1), (MOVE_LOAD_TENSION - 1)};
    aux.beginTension(start);
    TEST_ASSERT_FALSE(aux.advanceTension(start, low, kLengthSign, 0x0F));
    const int16_t partial[4] = {(int16_t)(980 + MOVE_TENSION_TOL_COUNTS),
                              (int16_t)(-980 - MOVE_TENSION_TOL_COUNTS),
                              (int16_t)(980 + MOVE_TENSION_TOL_COUNTS + 1),
                              (int16_t)(-980 - MOVE_TENSION_TOL_COUNTS - 1)};
    TEST_ASSERT_FALSE(aux.advanceTension(partial, low, kLengthSign, 0x0F));
    const int16_t expected[4] = {960, -960, 980, -980};
    TEST_ASSERT_EQUAL_INT16_ARRAY(expected, aux.goal, 4);
}

void test_tension_rechecks_load_after_other_axes_pull(void) {
    moveaux::Adjustment aux;
    const int16_t start[4] = {1000, -1000, 1000, -1000};
    const int16_t first[4] = {MOVE_LOAD_TENSION, 0, MOVE_LOAD_TENSION, 0};
    aux.beginTension(start);
    TEST_ASSERT_FALSE(aux.advanceTension(start, first, kLengthSign, 0x0F));
    const int16_t next[4] = {1000, -980, 1000, -980};
    const int16_t later[4] = {(MOVE_LOAD_TENSION - 1), MOVE_LOAD_TENSION, MOVE_LOAD_TENSION, MOVE_LOAD_TENSION};
    TEST_ASSERT_FALSE(aux.advanceTension(next, later, kLengthSign, 0x0F));
    TEST_ASSERT_EQUAL_INT16(980, aux.goal[0]);
    const int16_t allLoaded[4] = {MOVE_LOAD_TENSION, MOVE_LOAD_TENSION, MOVE_LOAD_TENSION, MOVE_LOAD_TENSION};
    TEST_ASSERT_FALSE(aux.advanceTension(next, allLoaded, kLengthSign, 0x07));
    TEST_ASSERT_TRUE(aux.advanceTension(next, allLoaded, kLengthSign, 0x0F));
}

void test_tension_preserves_preloaded_goal_when_other_axes_advance(void) {
    moveaux::Adjustment aux;
    const int16_t pos[4] = {1000, -1000, 1000, -1000};
    const int32_t activeGoal[4] = {995, -995, 995, -995};
    const int16_t load[4] = {MOVE_LOAD_TENSION, (MOVE_LOAD_TENSION - 1), MOVE_LOAD_TENSION, (MOVE_LOAD_TENSION - 1)};
    aux.beginTension(pos, activeGoal);
    TEST_ASSERT_FALSE(aux.advanceTension(pos, load, kLengthSign, 0x0F));
    const int16_t expected[4] = {995, -980, 995, -980};
    TEST_ASSERT_EQUAL_INT16_ARRAY(expected, aux.goal, 4);
}


static const int16_t kStopped[4] = {0, 0, 0, 0};
static const uint8_t kNotMoving[4] = {0, 0, 0, 0};

void test_settle_diagnostic_reports_only_confirmed_sample_time(void) {
    moveaux::SettleGate gate;
    const int16_t pos[4] = {1000, 1000, 1000, 1000};
    TEST_ASSERT_EQUAL_UINT32(0, gate.confirmedMs());
    for (uint32_t now = 0; now <= 40; now += 20)
        gate.update(pos, kStopped, kNotMoving, 0x0F, now);
    TEST_ASSERT_EQUAL_UINT32(40, gate.confirmedMs());
    gate.reset();
    TEST_ASSERT_EQUAL_UINT32(0, gate.confirmedMs());
}

void test_settle_diagnostic_handles_clock_wrap_and_feedback_gap(void) {
    moveaux::SettleGate gate;
    const int16_t pos[4] = {1000, 1000, 1000, 1000};
    const uint32_t start = UINT32_MAX - 40;
    for (uint32_t elapsed = 0; elapsed <= 60; elapsed += 20)
        gate.update(pos, kStopped, kNotMoving, 0x0F, start + elapsed);
    TEST_ASSERT_EQUAL_UINT32(60, gate.confirmedMs());
    gate.update(pos, kStopped, kNotMoving, 0x0F, start + 160);
    TEST_ASSERT_EQUAL_UINT32(0, gate.confirmedMs());
    gate.update(pos, kStopped, kNotMoving, 0x07, start + 180);
    TEST_ASSERT_EQUAL_UINT32(0, gate.confirmedMs());
}

void test_move_timeout_budget_is_doubled_as_a_whole(void) {
    TEST_ASSERT_EQUAL_UINT32(1000, moveaux::scaledTimeout(500));
    TEST_ASSERT_EQUAL_UINT32(1380, moveaux::scaledTimeout(690));
}

void test_settle_requires_full_100_ms_with_repeated_fresh_samples(void) {
    moveaux::SettleGate gate;
    const int16_t pos[4] = {1000, 1000, 1000, 1000};
    for (uint32_t now = 0; now < MOVE_LOAD_SETTLE_MS; now += MOTION_TASK_PERIOD_MS)
        TEST_ASSERT_FALSE(gate.update(pos, kStopped, kNotMoving, 0x0F, now));
    TEST_ASSERT_TRUE(gate.update(pos, kStopped, kNotMoving, 0x0F, MOVE_LOAD_SETTLE_MS));
}

void test_approach_accepts_endpoint_residual_within_configured_window(void) {
    const int16_t pos[4] = {753, 1381, 298, 3017};
    const int32_t goal[4] = {755, 1384, 299, 3019};
    TEST_ASSERT_TRUE(moveaux::atGoal(pos, goal, MovePhase::APPROACHING));
    TEST_ASSERT_TRUE(moveaux::atGoal(pos, goal, MovePhase::PRE_RELAXING));
    TEST_ASSERT_TRUE(moveaux::atGoal(pos, goal, MovePhase::TENSIONING));
    // 直接用配置值构造边界，避免阈值调整后测试与固件悄悄分叉。
    const int16_t boundary[4] = {(int16_t)(goal[0] - MOVE_APPROACH_TOL_COUNTS), 1384, 299, 3019};
    TEST_ASSERT_TRUE(moveaux::atGoal(boundary, goal, MovePhase::APPROACHING));
    const int16_t outsideBelow[4] = {(int16_t)(goal[0] - MOVE_APPROACH_TOL_COUNTS - 1), 1384, 299, 3019};
    const int16_t outsideAbove[4] = {(int16_t)(goal[0] + MOVE_APPROACH_TOL_COUNTS + 1), 1384, 299, 3019};
    TEST_ASSERT_FALSE(moveaux::atGoal(outsideBelow, goal, MovePhase::APPROACHING));
    TEST_ASSERT_FALSE(moveaux::atGoal(outsideAbove, goal, MovePhase::APPROACHING));
}

void test_move_settles_logged_small_speed_only_after_stable_window(void) {
    moveaux::SettleGate gate;
    const int16_t pos[4] = {753, 1381, 298, 3017};
    const int16_t speed[4] = {50, -50, 0, 0};
    for (uint32_t elapsed = 0; elapsed < 100; elapsed += 20)
        TEST_ASSERT_FALSE(gate.update(pos, speed, kNotMoving, 0x0F,
                                     elapsed));
    TEST_ASSERT_TRUE(gate.update(pos, speed, kNotMoving, 0x0F, 100));
    TEST_ASSERT_EQUAL_UINT32(100, gate.confirmedMs());
}

void test_approach_still_rejects_moving_flag_and_speed_above_limit(void) {
    const int16_t pos[4] = {753, 1381, 298, 3017};
    const int16_t smallSpeed[4] = {50, -50, 0, 0};
    const int16_t positiveSpeed[4] = {MOVE_STILL_SPEED_REG + 1, 0, 0, 0};
    const int16_t negativeSpeed[4] = {0, -MOVE_STILL_SPEED_REG - 1, 0, 0};
    const uint8_t moving[4] = {0, 1, 0, 0};
    TEST_ASSERT_FALSE(moveaux::motionDetected(smallSpeed, kNotMoving));
    TEST_ASSERT_TRUE(moveaux::motionDetected(positiveSpeed, kNotMoving));
    TEST_ASSERT_TRUE(moveaux::motionDetected(negativeSpeed, kNotMoving));
    TEST_ASSERT_TRUE(moveaux::motionDetected(smallSpeed, moving));
    const int16_t* speeds[] = {positiveSpeed, negativeSpeed, smallSpeed};
    for (const int16_t* speed : speeds) {
        moveaux::SettleGate gate;
        const uint8_t* flags = speed == smallSpeed ? moving : kNotMoving;
        for (uint32_t elapsed = 0; elapsed <= 200; elapsed += 20)
            TEST_ASSERT_FALSE(gate.update(pos, speed, flags, 0x0F,
                                         elapsed));
    }
}

void test_approach_small_speed_cannot_mask_continued_position_drift(void) {
    moveaux::SettleGate gate;
    int16_t pos[4] = {753, 1381, 298, 3017};
    const int16_t speed[4] = {50, 0, 0, 0};
    for (uint32_t elapsed = 0; elapsed <= 200; elapsed += 20) {
        ++pos[0];
        TEST_ASSERT_FALSE(gate.update(pos, speed, kNotMoving, 0x0F,
                                     elapsed));
    }
}

// 短时丢包只暂停计时：不清掉已攒下的确认时长，也不把丢包时间算成静止。
void test_short_feedback_gap_pauses_settle_without_restarting(void) {
    moveaux::SettleGate gate;
    const int16_t pos[4] = {753, 1381, 298, 3017};
    const int16_t speed[4] = {50, -50, 0, 0};
    for (uint32_t now = 0; now <= 80; now += 20)
        TEST_ASSERT_FALSE(gate.update(pos, speed, kNotMoving, 0x0F, now));
    TEST_ASSERT_EQUAL_UINT32(80, gate.confirmedMs());
    TEST_ASSERT_FALSE(gate.update(pos, speed, kNotMoving, 0x07, 100)); // 丢一拍
    TEST_ASSERT_EQUAL_UINT32(80, gate.confirmedMs());                  // 冻结，不清零
    TEST_ASSERT_TRUE(gate.update(pos, speed, kNotMoving, 0x0F, 120));  // 100 ms 有效样本
    TEST_ASSERT_EQUAL_UINT32(100, gate.confirmedMs());
}

// 连续丢包超过允许拍数后必须重来（这段数据完全未知，不能沿用旧的静止证据）。
void test_long_feedback_gap_restarts_full_settle_wait(void) {
    moveaux::SettleGate gate;
    const int16_t pos[4] = {753, 1381, 298, 3017};
    const int16_t speed[4] = {50, -50, 0, 0};
    for (uint32_t now = 0; now <= 80; now += 20)
        TEST_ASSERT_FALSE(gate.update(pos, speed, kNotMoving, 0x0F, now));
    uint32_t now = 100;
    for (int tick = 0; tick < MOVE_SETTLE_GAP_TICKS + 1; ++tick, now += 20)
        TEST_ASSERT_FALSE(gate.update(pos, speed, kNotMoving, 0x07, now));
    TEST_ASSERT_EQUAL_UINT32(0, gate.confirmedMs());
    for (; now < 100 + (MOVE_SETTLE_GAP_TICKS + 1) * 20 + 100; now += 20)
        TEST_ASSERT_FALSE(gate.update(pos, speed, kNotMoving, 0x0F, now));
    TEST_ASSERT_TRUE(gate.update(pos, speed, kNotMoving, 0x0F, now));
}

void test_settle_rejects_motion_from_either_speed_or_flag(void) {
    moveaux::SettleGate gate;
    const int16_t pos[4] = {1000, 1000, 1000, 1000};
    const int16_t reverseSpeed[4] = {0, -MOVE_STILL_SPEED_REG - 1, 0, 0};
    const uint8_t moving[4] = {0, 0, 0, 1};
    for (uint32_t now = 0; now <= 200; now += 20) {
        TEST_ASSERT_FALSE(gate.update(pos, reverseSpeed, kNotMoving, 0x0F, now));
        TEST_ASSERT_FALSE(gate.update(pos, kStopped, moving, 0x0F, now));
    }
    TEST_ASSERT_FALSE(gate.update(pos, kStopped, kNotMoving, 0x0F, 220));
}

void test_settle_drift_is_measured_from_anchor_not_previous_sample(void) {
    moveaux::SettleGate gate;
    int16_t pos[4] = {1000, 1000, 1000, 1000};
    TEST_ASSERT_FALSE(gate.update(pos, kStopped, kNotMoving, 0x0F, 0));
    for (uint32_t now = 20; now <= 160; now += 20) {
        ++pos[0];
        TEST_ASSERT_FALSE(gate.update(pos, kStopped, kNotMoving, 0x0F, now));
    }
}

void test_feedback_gap_cannot_count_as_confirmed_stationary_time(void) {
    moveaux::SettleGate gate;
    const int16_t pos[4] = {1000, 1000, 1000, 1000};
    TEST_ASSERT_FALSE(gate.update(pos, kStopped, kNotMoving, 0x0F, 0));
    TEST_ASSERT_FALSE(gate.update(pos, kStopped, kNotMoving, 0x0F, 100));
}

void test_new_target_resets_settle_timer_and_clock_wrap_is_supported(void) {
    moveaux::SettleGate gate;
    const int16_t pos[4] = {1000, 1000, 1000, 1000};
    const uint32_t start = UINT32_MAX - 40;
    for (uint32_t elapsed = 0; elapsed < 100; elapsed += 20)
        TEST_ASSERT_FALSE(gate.update(pos, kStopped, kNotMoving, 0x0F, start + elapsed));
    TEST_ASSERT_TRUE(gate.update(pos, kStopped, kNotMoving, 0x0F, start + 100));
    gate.reset();
    TEST_ASSERT_FALSE(gate.update(pos, kStopped, kNotMoving, 0x0F, start + 120));
}

void test_tension_ignores_high_load_until_feedback_is_settled(void) {
    moveaux::Adjustment aux;
    const int16_t pos[4] = {1000, -1000, 1000, -1000};
    const int16_t high[4] = {244, 228, 204, 252};
    aux.beginTension(pos);
    for (int i = 0; i < 6; ++i)
        TEST_ASSERT_FALSE(aux.advanceTension(pos, high, kLengthSign, 0));
    TEST_ASSERT_EQUAL_INT16_ARRAY(pos, aux.goal, 4);
    TEST_ASSERT_TRUE(aux.advanceTension(pos, high, kLengthSign, 0x0F));
}

void test_taut_cable_can_finish_with_residual_and_moving_flag_after_stable_samples(void) {
    moveaux::Adjustment aux;
    moveaux::SettleGate gate;
    const int16_t start[4] = {1000, -1000, 1000, -1000};
    const int16_t low[4] = {0, 0, 0, 0};
    const int16_t high[4] = {MOVE_LOAD_TENSION, MOVE_LOAD_TENSION, MOVE_LOAD_TENSION, MOVE_LOAD_TENSION};
    const int16_t stoppedShort[4] = {993, -993, 993, -993};
    const int16_t speed[4] = {50, -50, 0, 0};
    const uint8_t pursuingGoal[4] = {1, 1, 1, 1};
    aux.beginTension(start);
    aux.advanceTension(start, low, kLengthSign, 0x0F);
    for (uint32_t now = 0; now <= 100; now += 20) {
        const bool settled = gate.update(stoppedShort, speed, pursuingGoal, 0x0F,
                                         now, MovePhase::TENSIONING);
        TEST_ASSERT_EQUAL(now == 100,
            aux.advanceTension(stoppedShort, high, kLengthSign, settled ? 0x0F : 0));
    }
    const int16_t held[4] = {980, -980, 980, -980};
    TEST_ASSERT_EQUAL_INT16_ARRAY(held, aux.goal, 4);
    gate.reset();
    for (uint32_t now = 0; now <= 120; now += 20)
        TEST_ASSERT_FALSE(gate.update(stoppedShort, speed, pursuingGoal, 0x0F,
                                     now, MovePhase::APPROACHING));
}

void test_tension_settle_rejects_speed_drift_and_missing_feedback(void) {
    moveaux::SettleGate gate;
    int16_t pos[4] = {1000, 1000, 1000, 1000};
    const uint8_t moving[4] = {1, 1, 1, 1};
    const int16_t fast[4] = {MOVE_STILL_SPEED_REG + 1, 0, 0, 0};
    for (uint32_t now = 0; now <= 100; now += 20)
        TEST_ASSERT_FALSE(gate.update(pos, fast, moving, 0x0F, now, MovePhase::TENSIONING));
    for (uint32_t now = 120; now <= 300; now += 20) {
        ++pos[0];
        TEST_ASSERT_FALSE(gate.update(pos, kStopped, moving, 0x0F, now, MovePhase::TENSIONING));
    }
    gate.reset();
    for (uint32_t now = 320; now <= 400; now += 20)
        TEST_ASSERT_FALSE(gate.update(pos, kStopped, moving, 0x0F, now, MovePhase::TENSIONING));
    // 连续丢包超过允许拍数 → 清零重来，恢复后需重新攒满 100 ms。
    uint32_t now = 420;
    for (int tick = 0; tick < MOVE_SETTLE_GAP_TICKS + 1; ++tick, now += 20)
        TEST_ASSERT_FALSE(gate.update(pos, kStopped, moving, 0x07, now, MovePhase::TENSIONING));
    TEST_ASSERT_EQUAL_UINT32(0, gate.confirmedMs());
    for (; now < 580; now += 20)
        TEST_ASSERT_FALSE(gate.update(pos, kStopped, moving, 0x0F, now, MovePhase::TENSIONING));
    TEST_ASSERT_TRUE(gate.update(pos, kStopped, moving, 0x0F, now, MovePhase::TENSIONING));
}

void test_release_position_window_accepts_boundary_but_not_outside(void) {
    const int32_t goal[4] = {100, -100, 100, -100};
    const int16_t within[4] = {100 - MOVE_RELAX_TOL_COUNTS, -100 + MOVE_RELAX_TOL_COUNTS,
                              100 + MOVE_RELAX_TOL_COUNTS, -100 - MOVE_RELAX_TOL_COUNTS};
    TEST_ASSERT_TRUE(moveaux::atGoal(within, goal, MovePhase::PRE_RELAXING));
    const int16_t outside[4] = {99 - MOVE_RELAX_TOL_COUNTS, -99 + MOVE_RELAX_TOL_COUNTS,
                              101 + MOVE_RELAX_TOL_COUNTS, -101 - MOVE_RELAX_TOL_COUNTS};
    TEST_ASSERT_FALSE(moveaux::atGoal(outside, goal, MovePhase::PRE_RELAXING));
    TEST_ASSERT_EQUAL_STRING("TENSION_LIMIT", moveaux::waitReasonName(MoveWaitReason::TENSION_LIMIT));
}

void test_wider_position_and_stationary_windows_allow_small_residuals(void) {
    const int32_t goal[4] = {1000, 1000, 1000, 1000};
    const int16_t approach[4] = {1020, 980, 1015, 985};
    const int16_t relaxed[4] = {1010, 990, 1008, 992};
    TEST_ASSERT_TRUE(moveaux::atGoal(approach, goal, MovePhase::APPROACHING));
    TEST_ASSERT_TRUE(moveaux::atGoal(approach, goal, MovePhase::TENSIONING));
    TEST_ASSERT_TRUE(moveaux::atGoal(relaxed, goal, MovePhase::PRE_RELAXING));
    moveaux::SettleGate gate;
    int16_t pos[4] = {1000, 1000, 1000, 1000};
    const int16_t speed[4] = {100, -100, 0, 0};
    TEST_ASSERT_FALSE(gate.update(pos, speed, kNotMoving, 0x0F, 0));
    pos[0] += 4; pos[1] -= 4;
    for (uint32_t now = MOTION_TASK_PERIOD_MS; now < MOVE_LOAD_SETTLE_MS; now += MOTION_TASK_PERIOD_MS)
        TEST_ASSERT_FALSE(gate.update(pos, speed, kNotMoving, 0x0F, now));
    TEST_ASSERT_TRUE(gate.update(pos, speed, kNotMoving, 0x0F, MOVE_LOAD_SETTLE_MS));
    pos[0] += 1;
    TEST_ASSERT_FALSE(gate.update(pos, speed, kNotMoving, 0x0F, MOVE_LOAD_SETTLE_MS + MOTION_TASK_PERIOD_MS));
}

int main(int argc, char** argv) {
    UNITY_BEGIN();
    RUN_TEST(test_settle_diagnostic_reports_only_confirmed_sample_time);
    RUN_TEST(test_settle_diagnostic_handles_clock_wrap_and_feedback_gap);
    RUN_TEST(test_configured_release_decreases_raw_counts_on_all_axes);
    RUN_TEST(test_configured_tension_increases_raw_counts_on_all_axes);
    RUN_TEST(test_move_timeout_budget_is_doubled_as_a_whole);
    RUN_TEST(test_settle_requires_full_100_ms_with_repeated_fresh_samples);
    RUN_TEST(test_approach_accepts_endpoint_residual_within_configured_window);
    RUN_TEST(test_move_settles_logged_small_speed_only_after_stable_window);
    RUN_TEST(test_approach_still_rejects_moving_flag_and_speed_above_limit);
    RUN_TEST(test_approach_small_speed_cannot_mask_continued_position_drift);
    RUN_TEST(test_short_feedback_gap_pauses_settle_without_restarting);
    RUN_TEST(test_long_feedback_gap_restarts_full_settle_wait);
    RUN_TEST(test_settle_rejects_motion_from_either_speed_or_flag);
    RUN_TEST(test_settle_drift_is_measured_from_anchor_not_previous_sample);
    RUN_TEST(test_feedback_gap_cannot_count_as_confirmed_stationary_time);
    RUN_TEST(test_new_target_resets_settle_timer_and_clock_wrap_is_supported);
    RUN_TEST(test_tension_ignores_high_load_until_feedback_is_settled);

    RUN_TEST(test_single_static_high_load_sample_does_not_abort);
    RUN_TEST(test_sustained_load_trips_on_third_sample_at_threshold);
    RUN_TEST(test_alternating_overloaded_axes_do_not_share_a_counter);
    RUN_TEST(test_load_below_threshold_breaks_consecutive_samples);
    RUN_TEST(test_missing_feedback_cannot_reuse_stale_load);
    RUN_TEST(test_other_missing_axis_does_not_mask_fresh_axis_overload);
    RUN_TEST(test_new_target_resets_overload_history);
    RUN_TEST(test_short_feedback_gap_keeps_overload_history);
    RUN_TEST(test_at_goal_axis_needs_hard_limit_before_overload);
    RUN_TEST(test_release_all_axes_in_cable_length_direction);
    RUN_TEST(test_release_rejects_incomplete_travel_before_any_axis_moves);
    RUN_TEST(test_release_waits_for_every_axis_and_keeps_original_goal);
    RUN_TEST(test_tension_starts_from_actual_position_and_retracts);
    RUN_TEST(test_tension_waits_for_previous_step_before_adding_another);
    RUN_TEST(test_tension_finishes_on_settled_load_before_position_arrives);
    RUN_TEST(test_tension_travel_limit_does_not_count_as_load_success);
    RUN_TEST(test_tension_finishes_axes_independently);
    RUN_TEST(test_tension_preserves_multi_turn_limits);
    RUN_TEST(test_tension_low_load_advances_within_configured_window);
    RUN_TEST(test_tension_rechecks_load_after_other_axes_pull);
    RUN_TEST(test_tension_preserves_preloaded_goal_when_other_axes_advance);
    RUN_TEST(test_taut_cable_can_finish_with_residual_and_moving_flag_after_stable_samples);
    RUN_TEST(test_tension_settle_rejects_speed_drift_and_missing_feedback);
    RUN_TEST(test_release_position_window_accepts_boundary_but_not_outside);
    RUN_TEST(test_wider_position_and_stationary_windows_allow_small_residuals);
    return UNITY_END();
}
