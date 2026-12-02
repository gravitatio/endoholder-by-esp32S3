#include <unity.h>
#include <initializer_list>
#include <limits>
#include "zero_reference.h"
#include "device_math.h"

void setUp(void) {}
void tearDown(void) {}

static const kin::Model model{MODEL_R, MODEL_r, MODEL_h, MODEL_L};
// 合成测试数据，并非实机标定值。
static const int32_t counts[4] = {-250, 1600, 5300, -4096};

void test_preset_recovers_reference_pose_without_reading_current_position() {
    int32_t ref[4] = {};
    float len[4] = {};
    TEST_ASSERT_TRUE(zeroref::loadPreset(true, counts, 0.0f, 0.0f, model, ref, len));
    TEST_ASSERT_EQUAL_INT32_ARRAY(counts, ref, 4);
    const float expected=std::hypot(MODEL_R-MODEL_r,MODEL_L-MODEL_h);
    for (int i = 0; i < 4; ++i) TEST_ASSERT_FLOAT_WITHIN(0.0001f, expected, len[i]);
    kin::Vec3 pose;
    TEST_ASSERT_TRUE(model.forward(len, 0.01f, pose));
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, 0.0f, pose.x);
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, 0.0f, pose.y);
}

void test_offset_reference_supports_position_feedback_away_from_zero() {
    int32_t ref[4] = {};
    float refLen[4] = {}, targetLen[4];
    TEST_ASSERT_TRUE(zeroref::loadPreset(true, counts, 20.0f, 10.0f, model, ref, refLen));
    TEST_ASSERT_TRUE(model.inverse(-5.0f, 7.0f, targetLen));
    float actualLen[4];
    for (int i = 0; i < 4; ++i) {
        const int32_t delta = (int32_t)std::lround((targetLen[i] - refLen[i]) * K_COUNTS_PER_MM);
        const int32_t current = ref[i] + SERVO_CABLE_LENGTH_SIGN[i] * delta;
        actualLen[i] = dmath::cableLengthFromPosition(current, ref[i], refLen[i], SERVO_CABLE_LENGTH_SIGN[i]);
    }
    kin::Vec3 pose;
    TEST_ASSERT_TRUE(model.forward(actualLen, 0.02f, pose));
    TEST_ASSERT_FLOAT_WITHIN(0.02f, -5.0f, pose.x);
    TEST_ASSERT_FLOAT_WITHIN(0.02f, 7.0f, pose.y);
}

static void assertRejected(bool enabled, const int32_t input[4], float x, float y,
                           const kin::Model& inputModel = model) {
    int32_t ref[4] = {11, 22, 33, 44};
    const int32_t oldRef[4] = {11, 22, 33, 44};
    float len[4] = {1.0f, 2.0f, 3.0f, 4.0f};
    const float oldLen[4] = {1.0f, 2.0f, 3.0f, 4.0f};
    TEST_ASSERT_FALSE(zeroref::loadPreset(enabled, input, x, y, inputModel, ref, len));
    TEST_ASSERT_EQUAL_INT32_ARRAY(oldRef, ref, 4);
    TEST_ASSERT_EQUAL_FLOAT_ARRAY(oldLen, len, 4);
}

void test_disabled_preset_leaves_reference_untouched() {
    assertRejected(false, counts, 0.0f, 0.0f);
}

void test_invalid_count_on_any_axis_rejects_entire_reference() {
    for (int i = 0; i < 4; ++i) {
        for (int32_t invalid : {INT32_MIN, SERVO_MULTI_MAX_COUNTS + 1, -SERVO_MULTI_MAX_COUNTS - 1}) {
            int32_t input[4] = {0, 0, 0, 0};
            input[i] = invalid;
            assertRejected(true, input, 0.0f, 0.0f);
        }
    }
}

void test_signed_multi_turn_boundaries_are_valid() {
    const int32_t input[4] = {-SERVO_MULTI_MAX_COUNTS, SERVO_MULTI_MAX_COUNTS, 0, -1};
    int32_t ref[4] = {};
    float len[4] = {};
    TEST_ASSERT_TRUE(zeroref::loadPreset(true, input, 0.0f, 0.0f, model, ref, len));
    TEST_ASSERT_EQUAL_INT32_ARRAY(input, ref, 4);
}

void test_invalid_pose_or_model_does_not_partially_load_reference() {
    assertRejected(true, counts, model.rhoMax() + 1.0f, 0.0f);
    assertRejected(true, counts, std::numeric_limits<float>::quiet_NaN(), 0.0f);
    assertRejected(true, counts, 0.0f, std::numeric_limits<float>::infinity());
    assertRejected(true, counts, 0.0f, 0.0f, kin::Model(1.0f, 2.0f));
    assertRejected(true, counts, 0.0f, 0.0f, kin::Model(MODEL_R, MODEL_r, MODEL_h, std::numeric_limits<float>::infinity()));
}

int main(int, char**) {
    UNITY_BEGIN();
    RUN_TEST(test_preset_recovers_reference_pose_without_reading_current_position);
    RUN_TEST(test_offset_reference_supports_position_feedback_away_from_zero);
    RUN_TEST(test_disabled_preset_leaves_reference_untouched);
    RUN_TEST(test_invalid_count_on_any_axis_rejects_entire_reference);
    RUN_TEST(test_signed_multi_turn_boundaries_are_valid);
    RUN_TEST(test_invalid_pose_or_model_does_not_partially_load_reference);
    return UNITY_END();
}
