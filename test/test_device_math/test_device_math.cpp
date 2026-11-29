// 设备域换算单测：多圈符号-幅值解码、范围钳制与速度单位换算。
// 多圈绝对位置模式（地址 9/11 = 0）：bit15=方向、bit0..14=幅值 0..30719。
#include <unity.h>
#include <stdint.h>
#include "device_math.h"
#include "move_plan.h"

void setUp(void) {}
void tearDown(void) {}

// 与固件解码互逆的编码（测试辅助）
static int16_t encodeSignMag(int32_t v) {
    if (v < 0) return (int16_t)((-v) | 0x8000);
    return (int16_t)v;
}

// ---------- decodeSignMag ----------

void test_decode_positive(void) {
    TEST_ASSERT_EQUAL_INT32(0, dmath::decodeSignMag(0x0000));
    TEST_ASSERT_EQUAL_INT32(1, dmath::decodeSignMag(0x0001));
    TEST_ASSERT_EQUAL_INT32(255, dmath::decodeSignMag(0x00FF));
    TEST_ASSERT_EQUAL_INT32(4095, dmath::decodeSignMag(0x0FFF));
    TEST_ASSERT_EQUAL_INT32(30719, dmath::decodeSignMag(0x77FF));
    TEST_ASSERT_EQUAL_INT32(32767, dmath::decodeSignMag(0x7FFF));
}

void test_decode_negative(void) {
    TEST_ASSERT_EQUAL_INT32(0, dmath::decodeSignMag((int16_t)0x8000));  // -0
    TEST_ASSERT_EQUAL_INT32(-1, dmath::decodeSignMag((int16_t)0x8001));
    TEST_ASSERT_EQUAL_INT32(-4095, dmath::decodeSignMag((int16_t)0x8FFF));
    TEST_ASSERT_EQUAL_INT32(-30719, dmath::decodeSignMag((int16_t)0xF7FF));
    TEST_ASSERT_EQUAL_INT32(-32767, dmath::decodeSignMag((int16_t)0xFFFF));
}

void test_decode_roundtrip_range(void) {
    // 全多圈范围（含 0、±1、±4096/±4095 单圈边界、±30719 端点）往返一致
    const int32_t pts[] = {0, 1, -1, 2047, -2047, 2048, -2048,
                           4095, -4095, 4096, -4096, 8190, -8190,
                           30719, -30719};
    for (unsigned k = 0; k < sizeof(pts) / sizeof(pts[0]); ++k) {
        TEST_ASSERT_EQUAL_INT32(pts[k], dmath::decodeSignMag(encodeSignMag(pts[k])));
    }
}

void test_decode_scan(void) {
    for (int32_t v = -30719; v <= 30719; v += 97) {
        TEST_ASSERT_EQUAL_INT32(v, dmath::decodeSignMag(encodeSignMag(v)));
    }
}

// ---------- clampMultiTurn ----------

void test_clamp_within(void) {
    TEST_ASSERT_EQUAL_INT32(0, dmath::clampMultiTurn(0));
    TEST_ASSERT_EQUAL_INT32(12345, dmath::clampMultiTurn(12345));
    TEST_ASSERT_EQUAL_INT32(-12345, dmath::clampMultiTurn(-12345));
    TEST_ASSERT_EQUAL_INT32(30719, dmath::clampMultiTurn(30719));
    TEST_ASSERT_EQUAL_INT32(-30719, dmath::clampMultiTurn(-30719));
}

void test_clamp_outside(void) {
    TEST_ASSERT_EQUAL_INT32(30719, dmath::clampMultiTurn(30720));
    TEST_ASSERT_EQUAL_INT32(30719, dmath::clampMultiTurn(100000));
    TEST_ASSERT_EQUAL_INT32(-30719, dmath::clampMultiTurn(-30720));
    TEST_ASSERT_EQUAL_INT32(-30719, dmath::clampMultiTurn(-100000));
}

void test_cable_delta_uses_length_sign_for_both_winding_directions(void) {
    TEST_ASSERT_EQUAL_INT32(30, dmath::positionAfterCableDelta(0, 30, +1));
    TEST_ASSERT_EQUAL_INT32(-30, dmath::positionAfterCableDelta(0, 30, -1));
    TEST_ASSERT_EQUAL_INT32(-20, dmath::positionAfterCableDelta(0, -20, +1));
    TEST_ASSERT_EQUAL_INT32(20, dmath::positionAfterCableDelta(0, -20, -1));
    TEST_ASSERT_EQUAL_INT32(10, dmath::positionAfterCableDelta(-20, -30, -1));
}

void test_cable_length_roundtrip_preserves_reference_and_axis_sign(void) {
    const int32_t refs[] = {-30000, -4096, -20, 0, 20, 4096, 30000};
    const float lengths[] = {76.0f, 77.0f, 78.0f};
    const int8_t signs[] = {-1, +1};
    for (int8_t sign : signs) {
        for (int32_t ref : refs) {
            for (float length : lengths) {
                const int32_t goal = dmath::positionFromCableLength(length, 77.0f, ref, sign);
                if (length > 77.0f) TEST_ASSERT_EQUAL_INT32(72 * sign, goal - ref);
                if (length < 77.0f) TEST_ASSERT_EQUAL_INT32(-72 * sign, goal - ref);
                if (length == 77.0f) TEST_ASSERT_EQUAL_INT32(ref, goal);
                TEST_ASSERT_FLOAT_WITHIN(0.5f / K_COUNTS_PER_MM, length,
                    dmath::cableLengthFromPosition(goal, ref, 77.0f, sign));
            }
        }
    }
}

void test_configured_count_increase_shortens_cable_on_all_axes(void) {
    for (int i = 0; i < 4; ++i) {
        TEST_ASSERT_FLOAT_WITHIN(0.0001f, 77.0f - 100.0f / K_COUNTS_PER_MM,
            dmath::cableLengthFromPosition(-900, -1000, 77.0f, SERVO_CABLE_LENGTH_SIGN[i]));
        TEST_ASSERT_FLOAT_WITHIN(0.0001f, 77.0f + 100.0f / K_COUNTS_PER_MM,
            dmath::cableLengthFromPosition(-1100, -1000, 77.0f, SERVO_CABLE_LENGTH_SIGN[i]));
    }
}

// 弹性补偿：负载高于 ZERO 基准时真实跨距变长；低于基准时变短；限幅防止标定错误。
void test_compliance_compensates_length_by_load_difference(void) {
    const int8_t sign = SERVO_CABLE_LENGTH_SIGN[0];
    const float base = dmath::cableLengthFromPosition(1000, 900, 77.0f, sign);
    // 关闭（c=0）时必须与未补偿版本完全一致
    TEST_ASSERT_EQUAL_FLOAT(base,
        dmath::cableLengthFromPosition(1000, 900, 77.0f, sign, 200, 40, 0.0f));
    // 负载高出基准 160 counts，c=0.02 mm/count → 绳长补 +3.2 mm
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, base + 3.2f,
        dmath::cableLengthFromPosition(1000, 900, 77.0f, sign, 200, 40, 0.02f));
    // 负载低于基准 → 向负方向补偿
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, base - 1.6f,
        dmath::cableLengthFromPosition(1000, 900, 77.0f, sign, 0, 80, 0.02f));
    // 限幅：远超 SERVO_COMPLIANCE_MAX_MM 的标定值不会把坐标带偏
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, base + SERVO_COMPLIANCE_MAX_MM,
        dmath::cableLengthFromPosition(1000, 900, 77.0f, sign, 1023, 0, 0.5f));
}

// ST3032 相位 0x7D：BIT2=1，每个速度单位为 0.0146 rpm。
// 用协议单位独立还原物理速度，防止寄存器值与预算的 counts/s 相差约 50 倍。
static float countsPerSecond(uint16_t reg) {
    return reg * 0.0146f * 4096.0f / 60.0f;
}

void test_jog_speed_matches_physical_budget(void) {
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 2000.0f, countsPerSecond(SERVO_JOG_SPEED));
}

void test_hold_speed_matches_physical_budget(void) {
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 1500.0f, countsPerSecond(SERVO_HOLD_SPEED));
}

void test_move_speed_limit_matches_physical_budget(void) {
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 2000.0f,
                             countsPerSecond(MOVE_SPEED_REG_MAX));
}

void test_speed_conversion_matches_requested_rate(void) {
    TEST_ASSERT_EQUAL_UINT16(2007, dmath::speedRegFromCountsPerSecond(2000.0f));
    TEST_ASSERT_EQUAL_UINT16(1505, dmath::speedRegFromCountsPerSecond(1500.0f));
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 200.0f,
        countsPerSecond(dmath::speedRegFromCountsPerSecond(200.0f)));
}

void test_move_proportional_rates_match_travel_time(void) {
    // 同一整段行程内，各路按比例配速，寄存器舍入误差最多半个单位。
    const float rates[] = {1600.0f, 800.0f, 400.0f};
    for (float rate : rates) {
        const uint16_t reg = dmath::speedRegFromCountsPerSecond(rate);
        TEST_ASSERT_LESS_OR_EQUAL_UINT16(MOVE_SPEED_REG_MAX, reg);
        TEST_ASSERT_FLOAT_WITHIN(0.5f, rate, countsPerSecond(reg));
    }
}

void test_move_plan_uses_full_distance_once(void) {
    const int32_t current[4] = {0, 100, -200, 300};
    const int32_t goal[4] = {1600, -700, 200, -500};
    const moveplan::ApproachPlan plan = moveplan::makeApproachPlan(current, goal);

    TEST_ASSERT_EQUAL_UINT32(1000, plan.durationMs);
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 1600.0f,
        countsPerSecond(plan.speed[0]));
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 800.0f,
        countsPerSecond(plan.speed[1]));
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 400.0f,
        countsPerSecond(plan.speed[2]));
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 800.0f,
        countsPerSecond(plan.speed[3]));
}

void test_move_plan_zero_distance_keeps_safe_minimum_speed(void) {
    const int32_t current[4] = {42, -7, 0, 4096};
    const int32_t goal[4] = {42, -7, 0, 4096};
    const moveplan::ApproachPlan plan = moveplan::makeApproachPlan(current, goal);

    TEST_ASSERT_EQUAL_UINT32(MOVE_MIN_TIME_MS, plan.durationMs);
    for (int axis = 0; axis < 4; ++axis)
        TEST_ASSERT_EQUAL_UINT16(MOVE_SPEED_REG_MIN, plan.speed[axis]);
}

void test_speed_conversion_avoids_zero_and_direction_bit(void) {
    // 相位 BIT3=1 时 0 表示最高速，不能因小速度舍入而意外写出 0。
    TEST_ASSERT_EQUAL_UINT16(1, dmath::speedRegFromCountsPerSecond(0.0f));
    TEST_ASSERT_EQUAL_UINT16(1, dmath::speedRegFromCountsPerSecond(0.1f));
    TEST_ASSERT_EQUAL_UINT16(32767, dmath::speedRegFromCountsPerSecond(100000.0f));
}

int main(int argc, char** argv) {
    UNITY_BEGIN();
    RUN_TEST(test_decode_positive);
    RUN_TEST(test_decode_negative);
    RUN_TEST(test_decode_roundtrip_range);
    RUN_TEST(test_decode_scan);
    RUN_TEST(test_clamp_within);
    RUN_TEST(test_clamp_outside);
    RUN_TEST(test_cable_delta_uses_length_sign_for_both_winding_directions);
    RUN_TEST(test_cable_length_roundtrip_preserves_reference_and_axis_sign);
    RUN_TEST(test_configured_count_increase_shortens_cable_on_all_axes);
    RUN_TEST(test_compliance_compensates_length_by_load_difference);
    RUN_TEST(test_jog_speed_matches_physical_budget);
    RUN_TEST(test_hold_speed_matches_physical_budget);
    RUN_TEST(test_move_speed_limit_matches_physical_budget);
    RUN_TEST(test_speed_conversion_matches_requested_rate);
    RUN_TEST(test_move_proportional_rates_match_travel_time);
    RUN_TEST(test_move_plan_uses_full_distance_once);
    RUN_TEST(test_move_plan_zero_distance_keeps_safe_minimum_speed);
    RUN_TEST(test_speed_conversion_avoids_zero_and_direction_bit);
    return UNITY_END();
}
