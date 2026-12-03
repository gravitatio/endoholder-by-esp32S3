#include <unity.h>
#include <cmath>
#include <cstdio>
#include <initializer_list>
#include "kinematics_yaw.h"

void setUp() {}
void tearDown() {}

void test_positive_yaw_shortens_13_and_lengthens_24() {
    const kin::Model xy;
    const yawkin::Model model(xy);
    float baseline[4], lengths[4];
    TEST_ASSERT_TRUE(xy.inverse(0, 0, baseline));
    TEST_ASSERT_TRUE(model.inverse({0, 0, 90}, lengths));
    const float amount = 7.0f * 3.14159265358979323846f / 2.0f;
    for (int i = 0; i < 4; ++i)
        TEST_ASSERT_FLOAT_WITHIN(2e-5f, baseline[i] + ((i & 1) ? amount : -amount), lengths[i]);
}

const kin::Model xy;
const yawkin::Model model(xy);

void expectRoundtrip(const yawkin::Pose& pose, const yawkin::Pose& seed = {}) {
    float lengths[4];
    TEST_ASSERT_TRUE(model.inverse(pose, lengths));
    yawkin::Pose recovered;
    TEST_ASSERT_TRUE(model.forward(lengths, seed, 1e-4f, recovered));
    TEST_ASSERT_FLOAT_WITHIN(2e-4f, pose.x, recovered.x);
    TEST_ASSERT_FLOAT_WITHIN(2e-4f, pose.y, recovered.y);
    TEST_ASSERT_FLOAT_WITHIN(5e-4f, pose.yaw, recovered.yaw);
}

void test_negative_effective_lengths_and_continuous_angles() {
    float lengths[4];
    TEST_ASSERT_TRUE(model.inverse({60, 0, 270}, lengths));
    TEST_ASSERT_TRUE(lengths[0] < 0);
    expectRoundtrip({60, 0, 270});
    expectRoundtrip({20, -10, 540});
    expectRoundtrip({-30, 12, -1080});
    float before[4], after[4];
    TEST_ASSERT_TRUE(model.inverse({10, 5, -270}, before));
    TEST_ASSERT_TRUE(model.inverse({10, 5, 270}, after));
    for (int i = 0; i < 4; ++i)
        TEST_ASSERT_FLOAT_WITHIN(3e-5f, (i & 1 ? 1 : -1) * 7.0f * 3.0f * 3.141592653589793f,
                                 after[i] - before[i]);
}

void test_diamond_grid_roundtrips_from_zero_and_previous_pose() {
    const float edge = 85.0f / std::sqrt(2.0f);
    const float angles[] = {-1080, -540, -270, -30, 0, 45, 270, 540, 1080};
    for (int ix = -12; ix <= 12; ++ix) {
        const int maxY = 12 - std::abs(ix);
        for (int iy = -maxY; iy <= maxY; ++iy) {
            for (float angle : angles) {
                const yawkin::Pose target(ix * edge / 12, iy * edge / 12, angle);
                expectRoundtrip(target);
                expectRoundtrip(target, {40, -20, 1000});
            }
        }
    }
}

void test_quantized_absolute_counts_roundtrip() {
    const double countsPerMm = 4096.0 / (2.0 * 3.141592653589793 * 9.0);
    float reference[4];
    TEST_ASSERT_TRUE(xy.inverse(20, 10, reference));
    float worstXY = 0, worstYaw = 0;
    for (int ix = -6; ix <= 6; ++ix) {
        for (int iy = -6; iy <= 6; ++iy) {
            if (std::abs(ix) + std::abs(iy) > 6) continue;
            for (float angle : {-540.0f, -270.0f, -5.0f, 0.0f, 90.0f, 270.0f, 540.0f}) {
                const yawkin::Pose target(ix * 10.0f, iy * 10.0f, angle);
                float observed[4];
                TEST_ASSERT_TRUE(model.inverse(target, observed));
                for (int i = 0; i < 4; ++i)
                    observed[i] = reference[i] + std::round((observed[i] - reference[i]) * countsPerMm) / countsPerMm;
                yawkin::Pose recovered;
                char context[100];
                std::snprintf(context, sizeof(context), "quantized target=(%g,%g,%g)", target.x, target.y, target.yaw);
                TEST_ASSERT_TRUE_MESSAGE(model.forward(observed, {}, 0.008f, recovered), context);
                const float xyError = std::hypot(recovered.x - target.x, recovered.y - target.y);
                const float yawError = std::fabs(recovered.yaw - target.yaw);
                if (xyError > worstXY) worstXY = xyError;
                if (yawError > worstYaw) worstYaw = yawError;
            }
        }
    }
    char message[120];
    std::snprintf(message, sizeof(message), "quantized worst XY=%.8g mm yaw=%.8g deg", worstXY, worstYaw);
    TEST_MESSAGE(message);
    TEST_ASSERT_TRUE(worstXY < 0.02f);
    TEST_ASSERT_TRUE(worstYaw < 0.07f);
}

void test_inverse_rejects_invalid_input_without_writing_output() {
    const yawkin::Pose invalid[] = {{NAN, 0, 0}, {0, INFINITY, 0}, {0, 0, NAN},
                                  {0, 0, INFINITY}, {xy.rhoMax() + 1, 0, 0}};
    for (const auto& pose : invalid) {
        float out[4] = {1, 2, 3, 4};
        TEST_ASSERT_FALSE(model.inverse(pose, out));
        for (int i = 0; i < 4; ++i) TEST_ASSERT_EQUAL_FLOAT(i + 1, out[i]);
    }
    float out[4] = {1, 2, 3, 4};
    TEST_ASSERT_FALSE(yawkin::Model(xy, NAN).inverse({}, out));
    TEST_ASSERT_FALSE(yawkin::Model(xy, 0).inverse({}, out));
    TEST_ASSERT_FALSE(yawkin::Model(kin::Model(1, 2)).inverse({}, out));
    TEST_ASSERT_FALSE(model.inverse({}, nullptr));
}

void test_forward_rejects_invalid_or_inconsistent_input_and_preserves_output() {
    float observed[4];
    TEST_ASSERT_TRUE(model.inverse({}, observed));
    yawkin::Pose out(9, 8, 7);
    const float badTol[] = {0, -1, NAN, INFINITY};
    for (float tolerance : badTol) TEST_ASSERT_FALSE(model.forward(observed, {}, tolerance, out));
    TEST_ASSERT_FALSE(model.forward(observed, {NAN, 0, 0}, 1, out));
    TEST_ASSERT_FALSE(model.forward(observed, {0, 0, INFINITY}, 1, out));
    TEST_ASSERT_FALSE(model.forward(observed, {100, 0, 0}, 1, out));
    TEST_ASSERT_FALSE(model.forward(nullptr, {}, 1, out));
    for (int i = 0; i < 4; ++i) {
        float bad[4] = {observed[0], observed[1], observed[2], observed[3]};
        bad[i] = NAN;
        TEST_ASSERT_FALSE(model.forward(bad, {}, 1, out));
        bad[i] = INFINITY;
        TEST_ASSERT_FALSE(model.forward(bad, {}, 1, out));
    }
    for (int i = 0; i < 4; ++i) observed[i] += 4;
    TEST_ASSERT_FALSE(model.forward(observed, {}, 2, out));
    TEST_ASSERT_EQUAL_FLOAT(9, out.x);
    TEST_ASSERT_EQUAL_FLOAT(8, out.y);
    TEST_ASSERT_EQUAL_FLOAT(7, out.yaw);
}

void test_xy_jacobian_matches_finite_difference_and_preserves_failed_output() {
    const float points[][2] = {{0, 0}, {20, 10}, {-50, 5}, {0, 60}};
    for (const auto& point : points) {
        float derivative[4][2];
        TEST_ASSERT_TRUE(xy.jacobian(point[0], point[1], derivative));
        for (int j = 0; j < 2; ++j) {
            float plus[4], minus[4];
            TEST_ASSERT_TRUE(xy.inverse(point[0] + (j == 0 ? 0.05f : 0), point[1] + (j == 1 ? 0.05f : 0), plus));
            TEST_ASSERT_TRUE(xy.inverse(point[0] - (j == 0 ? 0.05f : 0), point[1] - (j == 1 ? 0.05f : 0), minus));
            for (int i = 0; i < 4; ++i)
                TEST_ASSERT_FLOAT_WITHIN(7e-4f, (plus[i] - minus[i]) / 0.1f, derivative[i][j]);
        }
    }
    float derivative[4][2] = {{1, 2}, {3, 4}, {5, 6}, {7, 8}};
    TEST_ASSERT_FALSE(xy.jacobian(NAN, 0, derivative));
    TEST_ASSERT_FALSE(xy.jacobian(100, 0, derivative));
    for (int i = 0; i < 4; ++i)
        for (int j = 0; j < 2; ++j) TEST_ASSERT_EQUAL_FLOAT(i * 2 + j + 1, derivative[i][j]);
}

void test_residual_reports_faults_without_optimizing_them_away() {
    float observed[4];
    const yawkin::Pose pose(20, 10, 540);
    TEST_ASSERT_TRUE(model.inverse(pose, observed));
    TEST_ASSERT_EQUAL_FLOAT(0, model.residualMax(observed, pose));
    observed[2] += 3;
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 3, model.residualMax(observed, pose));
    TEST_ASSERT_TRUE(std::isinf(model.residualMax(nullptr, pose)));
    observed[2] = NAN;
    TEST_ASSERT_TRUE(std::isinf(model.residualMax(observed, pose)));
    TEST_ASSERT_TRUE(std::isinf(model.residualMax(observed, {100, 0, 0})));
}

void test_geometry_circle_edge_roundtrips() {
    for (float angle : {0.0f, 0.5f, 1.5f, 2.5f, 3.5f, 4.5f, 5.5f}) {
        // A tiny inset avoids sin/cos rounding a float point outside the bound.
        const float radius = xy.rhoMax() - 1e-3f;
        expectRoundtrip({radius * std::cos(angle), radius * std::sin(angle), 700});
    }
}

void test_finite_measurement_noise_retains_pose_accuracy() {
    for (const yawkin::Pose& pose : {yawkin::Pose(20, 10, 540), yawkin::Pose(60, 0, -270), yawkin::Pose(-30, 30, 80)}) {
        float observed[4];
        TEST_ASSERT_TRUE(model.inverse(pose, observed));
        observed[0] += 0.3f;
        observed[1] -= 0.2f;
        observed[2] += 0.1f;
        observed[3] -= 0.1f;
        yawkin::Pose result;
        TEST_ASSERT_TRUE(model.forward(observed, {}, 0.5f, result));
        TEST_ASSERT_TRUE(std::hypot(result.x - pose.x, result.y - pose.y) < 0.5f);
        TEST_ASSERT_FLOAT_WITHIN(2.0f, pose.yaw, result.yaw);
    }
}

void test_below_base_yaw_grid_and_noisy_start_snapshot() {
    const kin::Model geometry(68.9f,16,95.75f,89);
    const yawkin::Model below(geometry);
    for(int ir=0;ir<=6;++ir) for(int a=0;a<16;++a) {
        const float rho=geometry.rhoMax()*ir/6*0.999f;
        const float x=rho*std::cos(a*3.141592653589793f/8);
        const float y=rho*std::sin(a*3.141592653589793f/8);
        for(float angle:{-540.0f,-270.0f,0.0f,270.0f,540.0f}) {
            float lengths[4]; yawkin::Pose actual;
            TEST_ASSERT_TRUE(below.inverse({x,y,angle},lengths));
            TEST_ASSERT_TRUE(below.forward(lengths,{},0.0002f,actual));
            TEST_ASSERT_FLOAT_WITHIN(0.0003f,x,actual.x);
            TEST_ASSERT_FLOAT_WITHIN(0.0003f,y,actual.y);
            TEST_ASSERT_FLOAT_WITHIN(0.001f,angle,actual.yaw);
        }
    }
    float lengths[4]; geometry.inverse(0,0,lengths);
    const int delta[4]={129,125,128,130};
    for(int i=0;i<4;++i) lengths[i]-=delta[i]/K_COUNTS_PER_MM;
    yawkin::Pose actual;
    TEST_ASSERT_TRUE(below.forward(lengths,{},2,actual));
    TEST_ASSERT_FLOAT_WITHIN(0.002f,0.006798f,actual.x);
    TEST_ASSERT_FLOAT_WITHIN(0.002f,-0.033991f,actual.y);
    TEST_ASSERT_FLOAT_WITHIN(0.002f,0.056535f,actual.yaw);
    TEST_ASSERT_FLOAT_WITHIN(0.001f,1.768724f,below.residualMax(lengths,actual));
}

void test_configured_fk_window_accepts_small_bias_but_rejects_larger_bias() {
    const yawkin::Model current(kin::Model(MODEL_R, MODEL_r, MODEL_h, MODEL_L));
    float baseline[4];
    TEST_ASSERT_TRUE(current.inverse({}, baseline));
    for (float sign : {-1.0f, 1.0f}) {
        float lengths[4];
        for (int i = 0; i < 4; ++i) lengths[i] = baseline[i] + sign * 3.9f;
        yawkin::Pose actual;
        TEST_ASSERT_FALSE(current.forward(lengths, {}, 2.0f, actual));
        TEST_ASSERT_TRUE(current.forward(lengths, {}, YAW_FK_RESIDUAL_MM, actual));
        TEST_ASSERT_FLOAT_WITHIN(0.001f, 3.9f, current.residualMax(lengths, actual));
        const yawkin::Pose previous = actual;
        for (int i = 0; i < 4; ++i) lengths[i] = baseline[i] + sign * 4.1f;
        TEST_ASSERT_FALSE(current.forward(lengths, {}, YAW_FK_RESIDUAL_MM, actual));
        TEST_ASSERT_EQUAL_FLOAT(previous.x, actual.x);
        TEST_ASSERT_EQUAL_FLOAT(previous.y, actual.y);
        TEST_ASSERT_EQUAL_FLOAT(previous.yaw, actual.yaw);
    }
}

void test_common_slack_with_one_cable_advancing_converges_from_nearby_seeds() {
    const yawkin::Model below(kin::Model(68.9f,16,95.75f,89));
    float observed[4];TEST_ASSERT_TRUE(below.inverse({},observed));
    const int counts[4]={80,72,72,72};
    for(int i=0;i<4;++i)observed[i]-=counts[i]/72.43318f;
    for(auto seed:{yawkin::Pose{},yawkin::Pose{.01f,0,0},yawkin::Pose{.04f,0,0}}){
        yawkin::Pose result;
        TEST_ASSERT_TRUE(below.forward(observed,seed,4,result));
        TEST_ASSERT_FLOAT_WITHIN(.005f,.0555f,result.x);
        TEST_ASSERT_FLOAT_WITHIN(.005f,0,result.y);
        TEST_ASSERT_FLOAT_WITHIN(.005f,.2259f,result.yaw);
        TEST_ASSERT_FLOAT_WITHIN(.005f,1.0227f,below.residualMax(observed,result));
        TEST_ASSERT_FALSE(below.forward(observed,seed,.5f,result));
    }
}
void test_l117_slack_snapshot_converges_despite_roundoff_microsteps() {
    const yawkin::Model current(kin::Model(68.9f,16,95.75f,117));
    // Captured at 19.33 s of the 240-count slack takeup controller regression.
    // The previous estimate leads to tiny improvements through all 32 iterations.
    const float observed[4]={54.357811f,54.357811f,54.3854218f,54.6891518f};
    const yawkin::Pose previous(0.0477359109f,0.163463876f,0.48103267f);
    for (const auto& seed : {previous,yawkin::Pose{}}) {
        yawkin::Pose result;
        TEST_ASSERT_TRUE(current.forward(observed,seed,4,result));
        TEST_ASSERT_FLOAT_WITHIN(.002f,.01362f,result.x);
        TEST_ASSERT_FLOAT_WITHIN(.002f,.16343f,result.y);
        TEST_ASSERT_FLOAT_WITHIN(.01f,.62235f,result.yaw);
        TEST_ASSERT_FLOAT_WITHIN(.002f,2.56676f,current.residualMax(observed,result));
        result={9,8,7};
        TEST_ASSERT_FALSE(current.forward(observed,seed,2,result));
        TEST_ASSERT_EQUAL_FLOAT(9,result.x);
        TEST_ASSERT_EQUAL_FLOAT(8,result.y);
        TEST_ASSERT_EQUAL_FLOAT(7,result.yaw);
    }
}
int main() {
    UNITY_BEGIN();
    RUN_TEST(test_l117_slack_snapshot_converges_despite_roundoff_microsteps);
    RUN_TEST(test_common_slack_with_one_cable_advancing_converges_from_nearby_seeds);
    RUN_TEST(test_positive_yaw_shortens_13_and_lengthens_24);
    RUN_TEST(test_negative_effective_lengths_and_continuous_angles);
    RUN_TEST(test_diamond_grid_roundtrips_from_zero_and_previous_pose);
    RUN_TEST(test_quantized_absolute_counts_roundtrip);
    RUN_TEST(test_inverse_rejects_invalid_input_without_writing_output);
    RUN_TEST(test_forward_rejects_invalid_or_inconsistent_input_and_preserves_output);
    RUN_TEST(test_xy_jacobian_matches_finite_difference_and_preserves_failed_output);
    RUN_TEST(test_residual_reports_faults_without_optimizing_them_away);
    RUN_TEST(test_geometry_circle_edge_roundtrips);
    RUN_TEST(test_finite_measurement_noise_retains_pose_accuracy);
    RUN_TEST(test_below_base_yaw_grid_and_noisy_start_snapshot);
    RUN_TEST(test_configured_fk_window_accepts_small_bias_but_rejects_larger_bias);
    return UNITY_END();
}
