#include <unity.h>
#include <cmath>
#include <initializer_list>
#include "rt/calibration.h"
#include "rt/model.h"

using namespace rt;
void setUp() {}
void tearDown() {}

struct Rig {
    Calibration solver;
    Params params;
    Feedback feedback;
    Zero zero;
    Estimate pose;
    int32_t hold[4] = {2000,2000,2000,2000};
    uint64_t now = 0;
    Rig() {
        // Retain explicit tight settings for the original boundary regressions.
        params.recover_low=55;params.recover_high=65;
        params.calibration_xy_mm=.5f;params.calibration_yaw_deg=.5f;
        params.calibration_settle_ms=100;params.calibration_timeout_ms=30000;
        zero.valid = model(params).inverse({0,0,0},zero.length);
        feedback.fresh_mask = 15;
        pose.valid = true;
        for (size_t i=0; i<4; ++i) {
            zero.pos[i] = feedback.pos[i] = hold[i];
            feedback.abs_load[i] = 60;
        }
    }
    void begin(uint32_t rev=0) { solver.begin(now, zero, hold, params, rev); }
    CalibrationStep tick(uint64_t advance=10000, bool command_moving=false) {
        now += advance;
        pose.time_us = now;
        for (auto& sample : feedback.sample_us) sample = now;
        return solver.tick(now,feedback,pose,params,command_moving);
    }
    CalibrationStep nextWrite() {
        CalibrationStep s;
        for (int i=0; i<150; ++i) {
            s=tick();
            if (s.fault!=Fault::NONE || s.complete || s.write) break;
        }
        return s;
    }
};

void common_band_requires_continuous_still_feedback() {
    Rig r;
    r.begin();
    for (int i=0; i<28; ++i) TEST_ASSERT_FALSE(r.tick().complete);
    // A complete out-of-band averaging window must reset common-band dwell.
    r.feedback.abs_load[2]=70;
    auto s=r.nextWrite();
    TEST_ASSERT_TRUE(s.write);
    TEST_ASSERT_FALSE(s.complete);
    const auto moved_at=r.now;
    for(int i=0;i<4;++i)r.feedback.pos[i]=s.goal[i];
    r.feedback.abs_load[2]=60;
    for (int i=0; i<29; ++i) TEST_ASSERT_FALSE(r.tick().complete);
    s=r.nextWrite();
    TEST_ASSERT_TRUE(s.complete);
    TEST_ASSERT_TRUE(r.now-moved_at>=500000); // settle + mean window + common dwell
    TEST_ASSERT_FLOAT_WITHIN(0.01f,60.f,r.solver.result().load[1]);
}

void signed_calibration_and_repeated_start_do_not_compound() {
    Rig r;
    r.begin();
    r.feedback.abs_load[0]=150;
    auto s=r.nextWrite();
    TEST_ASSERT_TRUE(s.write);
    TEST_ASSERT_EQUAL_INT32(1988,s.goal[0]);
    r.hold[0]=r.feedback.pos[0]=s.goal[0];
    r.feedback.abs_load[0]=60;
    TEST_ASSERT_TRUE(r.nextWrite().complete);
    for (uint32_t rev=1; rev<=10; ++rev) {
        r.begin(rev);
        TEST_ASSERT_TRUE(r.nextWrite().complete);
        const auto& c=r.solver.result();
        TEST_ASSERT_EQUAL_UINT32(rev+1,c.revision);
        TEST_ASSERT_FLOAT_WITHIN(0.001f,-12/72.43318f,c.c0_mm[0]);
        TEST_ASSERT_EQUAL_INT32(1988,c.goal[0]);
        TEST_ASSERT_EQUAL_INT32(2000,r.zero.pos[0]);
    }
}

void fine_steps_and_final_reversal_then_all_rechecked() {
    Rig r; r.begin();
    r.feedback.abs_load[0]=45;
    auto s=r.nextWrite();
    TEST_ASSERT_EQUAL_INT32(2004,s.goal[0]);
    r.feedback.pos[0]=2004;
    r.feedback.abs_load[0]=68;
    s=r.nextWrite();
    TEST_ASSERT_EQUAL_INT32(2002,s.goal[0]);
    r.feedback.abs_load[0]=60;
    r.feedback.abs_load[1]=15;
    s=r.nextWrite();
    TEST_ASSERT_EQUAL_INT32(2012,s.goal[1]);
}

void travel_pose_and_missing_feedback_abort() {
    for (int sign : {-1,1}) {
        Rig r; r.hold[0]+=sign*340; r.begin();
        r.feedback.abs_load[0]=sign>0 ? 1:150;
        TEST_ASSERT_EQUAL_INT((int)Fault::CAL_TRAVEL,(int)r.nextWrite().fault);
        TEST_ASSERT_FALSE(r.solver.result().valid);
    }
    Rig r; r.begin(); r.pose.pose.yaw_deg=-0.51f;
    TEST_ASSERT_EQUAL_INT((int)Fault::CAL_POSE,(int)r.tick().fault);
    r.begin(); r.pose.pose.yaw_deg=0; r.feedback.fresh_mask=13;
    TEST_ASSERT_EQUAL_INT((int)Fault::FEEDBACK_LOST,(int)r.tick().fault);
}

void movement_step_and_time_budgets_are_distinct() {
    Rig r; r.begin();
    r.feedback.abs_load[0]=15;
    TEST_ASSERT_TRUE(r.nextWrite().write);
    r.feedback.speed[2]=150;
    CalibrationStep s;
    for(int i=0; i<210 && s.fault==Fault::NONE; ++i) s=r.tick();
    TEST_ASSERT_EQUAL_INT((int)Fault::CAL_SETTLE,(int)s.fault);
    r=Rig(); r.begin();
    r.feedback.abs_load[0]=50;
    for(int k=0;k<16;k++) {
        s=r.nextWrite();
        for(int i=0;i<4;i++)r.feedback.pos[i]=s.goal[i];
        r.feedback.abs_load[0]=r.feedback.pos[0]>2000?70:50;
    }
    TEST_ASSERT_EQUAL_INT((int)Fault::CAL_STEPS,(int)s.fault);
    r=Rig(); r.begin();
    TEST_ASSERT_EQUAL_INT((int)Fault::CAL_TIMEOUT,(int)r.tick(30000000).fault);
}

void prediction_includes_outstanding_position_error() {
    Rig r;r.hold[0]=2040;r.begin();r.feedback.abs_load[0]=15;
    // The encoder has not caught up with the old goal. Adding a small
    // increment to feedback would hide the full travel to the new goal.
    const auto s=r.nextWrite();
    TEST_ASSERT_FALSE(s.write);
    TEST_ASSERT_EQUAL_INT(int(Fault::CAL_POSE),int(s.fault));
    TEST_ASSERT_EQUAL_INT32(2040,s.goal[0]);
}

void blocked_cable_yields_to_a_counterbalancing_cable() {
    Rig r;r.hold[0]=r.feedback.pos[0]=2015;r.begin();
    r.feedback.abs_load[0]=r.feedback.abs_load[1]=15;
    r.pose=estimatePose(r.params,r.zero,r.feedback,{},r.now);
    TEST_ASSERT_TRUE(r.pose.valid);
    const auto s=r.nextWrite();
    TEST_ASSERT_EQUAL_INT(int(Fault::NONE),int(s.fault));
    TEST_ASSERT_TRUE(s.write);
    TEST_ASSERT_EQUAL_UINT8(1,s.axis);
    TEST_ASSERT_EQUAL_INT32(2015,s.goal[0]);
    for(int i=0;i<4;i++)r.feedback.pos[i]=s.goal[i];
    const auto predicted=estimatePose(r.params,r.zero,r.feedback,r.pose.pose,r.now);
    TEST_ASSERT_TRUE(predicted.valid);
    TEST_ASSERT_LESS_OR_EQUAL_FLOAT(.45f,std::abs(predicted.pose.yaw_deg));
}

void reduced_coarse_steps_spend_actual_travel_not_calls() {
    Rig r;r.begin();r.feedback.abs_load[0]=15;
    int total=0,moves=0;
    for(;moves<21;++moves) {
        const auto s=r.nextWrite();
        TEST_ASSERT_EQUAL_INT(int(Fault::NONE),int(s.fault));
        TEST_ASSERT_TRUE(s.write);
        total+=std::abs(s.goal[0]-r.feedback.pos[0]);
        TEST_ASSERT_LESS_OR_EQUAL_INT(480,total);
        r.feedback.pos[0]=s.goal[0];
        r.feedback.abs_load[0]=s.goal[0]>2000?150:15;
    }
    TEST_ASSERT_EQUAL_INT(480,total);
    const auto s=r.nextWrite();
    TEST_ASSERT_FALSE(s.write);
    TEST_ASSERT_EQUAL_INT(int(Fault::CAL_STEPS),int(s.fault));
}

void reversal_steps_keep_the_fine_travel_budget_bounded() {
    Rig r;r.begin();r.feedback.abs_load[0]=54;
    int total=0,moves=0;
    for(;moves<20;++moves) {
        const auto s=r.nextWrite();
        TEST_ASSERT_EQUAL_INT(int(Fault::NONE),int(s.fault));
        TEST_ASSERT_TRUE(s.write);
        total+=std::abs(s.goal[0]-r.feedback.pos[0]);
        TEST_ASSERT_LESS_OR_EQUAL_INT(60,total);
        r.feedback.pos[0]=s.goal[0];
        r.feedback.abs_load[0]=s.goal[0]>2000?66:54;
    }
    TEST_ASSERT_EQUAL_INT(60,total);
    const auto s=r.nextWrite();
    TEST_ASSERT_FALSE(s.write);
    TEST_ASSERT_EQUAL_INT(int(Fault::CAL_STEPS),int(s.fault));
}

void loose_cable_pose_uses_a_wider_commissioning_envelope() {
    Rig r;r.params=Params{};r.begin();
    r.pose.pose={1.2f,-1.0f,2.0f};
    const auto s=r.nextWrite();
    TEST_ASSERT_EQUAL_INT(int(Fault::NONE),int(s.fault));
    TEST_ASSERT_TRUE(s.complete);
    TEST_ASSERT_EQUAL_INT32(2000,r.zero.pos[0]);
}

void gearbox_load_during_motion_and_settling_does_not_reverse_cable() {
    Rig r;r.params=Params{};r.begin();
    r.feedback.speed[0]=200;r.feedback.abs_load[0]=180;
    for(int n=0;n<10;++n)TEST_ASSERT_FALSE(r.tick().write);
    r.feedback.speed[0]=0;
    for(int n=0;n<20;++n)TEST_ASSERT_FALSE(r.tick().write);
    r.feedback.abs_load[0]=60;
    const auto s=r.nextWrite();
    TEST_ASSERT_EQUAL_INT(int(Fault::NONE),int(s.fault));
    TEST_ASSERT_TRUE(s.complete);
    TEST_ASSERT_EQUAL_INT32(2000,r.solver.result().goal[0]);
}

void stationary_load_is_averaged_before_adjusting() {
    Rig r;r.params=Params{};r.begin();
    CalibrationStep s;
    for(int n=0;n<150 && !s.complete;++n) {
        r.feedback.abs_load[0]=n%2?90:30;
        s=r.tick();
        TEST_ASSERT_EQUAL_INT(int(Fault::NONE),int(s.fault));
        TEST_ASSERT_FALSE(s.write);
    }
    TEST_ASSERT_TRUE(s.complete);
    TEST_ASSERT_FLOAT_WITHIN(5.f,60.f,r.solver.result().load[0]);
}
void wider_pose_limits_still_reject_excessive_offsets() {
    Rig r;r.params=Params{};r.begin();r.pose.pose.x_mm=5.1f;
    TEST_ASSERT_EQUAL_INT(int(Fault::CAL_POSE),int(r.tick().fault));
    r=Rig();r.params=Params{};r.begin();r.pose.pose.yaw_deg=10.1f;
    TEST_ASSERT_EQUAL_INT(int(Fault::CAL_POSE),int(r.tick().fault));
}

void mechanical_tail_after_ramp_has_its_own_settling_budget() {
    for(int tail_ms:{20,100,800}) {
        Rig r;r.params=Params{};r.begin();r.feedback.abs_load[0]=15;
        auto s=r.nextWrite();TEST_ASSERT_TRUE(s.write);
        for(int i=0;i<4;++i)r.feedback.pos[i]=s.goal[i];
        r.feedback.abs_load[0]=60;r.feedback.speed[0]=150;
        for(int n=0;n<27;++n)TEST_ASSERT_EQUAL_INT(int(Fault::NONE),int(r.tick(10000,true).fault));
        for(int n=0;n<tail_ms/10;++n)TEST_ASSERT_EQUAL_INT(int(Fault::NONE),int(r.tick().fault));
        r.feedback.speed[0]=0;s=r.nextWrite();
        TEST_ASSERT_EQUAL_INT(int(Fault::NONE),int(s.fault));TEST_ASSERT_TRUE(s.complete);
    }
}
void two_second_deadline_starts_after_command_motion_ends() {
    Rig r;r.params=Params{};r.begin();r.feedback.abs_load[0]=15;
    TEST_ASSERT_TRUE(r.nextWrite().write);r.feedback.speed[2]=150;
    for(int n=0;n<300;++n)TEST_ASSERT_EQUAL_INT(int(Fault::NONE),int(r.tick(10000,true).fault));
    TEST_ASSERT_EQUAL_INT(int(Fault::NONE),int(r.tick().fault));
    for(int n=0;n<199;++n)TEST_ASSERT_EQUAL_INT(int(Fault::NONE),int(r.tick().fault));
    auto s=r.tick();TEST_ASSERT_EQUAL_INT(int(Fault::CAL_SETTLE),int(s.fault));
    TEST_ASSERT_FALSE(s.write);TEST_ASSERT_FALSE(r.solver.result().valid);
}
void stable_on_the_deadline_is_accepted() {
    Rig r;r.params=Params{};r.begin();r.feedback.abs_load[0]=15;
    auto s=r.nextWrite();TEST_ASSERT_TRUE(s.write);
    for(int i=0;i<4;++i)r.feedback.pos[i]=s.goal[i];
    r.feedback.abs_load[0]=60;r.feedback.speed[0]=150;
    for(int n=0;n<27;++n)r.tick(10000,true);
    TEST_ASSERT_EQUAL_INT(int(Fault::NONE),int(r.tick().fault)); // waiting clock starts
    for(int n=0;n<174;++n)TEST_ASSERT_EQUAL_INT(int(Fault::NONE),int(r.tick().fault));
    r.feedback.speed[0]=0;
    for(int n=0;n<26;++n)TEST_ASSERT_EQUAL_INT(int(Fault::NONE),int(r.tick().fault));
    TEST_ASSERT_TRUE(r.nextWrite().complete);
}

void configurable_speed_and_encoder_jitter_limits_are_used() {
    Rig r;r.params=Params{};r.params.calibration_speed_limit=150;r.params.calibration_pos_counts=8;r.begin();
    CalibrationStep s;
    for(int n=0;n<150 && !s.complete;++n){
        r.feedback.speed[0]=150;r.feedback.pos[2]=2000+(n%2?7:0);
        s=r.tick();TEST_ASSERT_EQUAL_INT(int(Fault::NONE),int(s.fault));TEST_ASSERT_FALSE(s.write);
    }
    TEST_ASSERT_TRUE(s.complete);
}
void repeated_encoder_jitter_does_not_extend_the_step_deadline() {
    Rig r;r.params=Params{};r.begin();r.feedback.abs_load[0]=15;
    auto s=r.nextWrite();TEST_ASSERT_TRUE(s.write);
    for(int i=0;i<4;++i)r.feedback.pos[i]=s.goal[i];
    r.feedback.abs_load[0]=60;
    for(int n=0;n<27;++n)r.tick(10000,true);
    r.tick();
    for(int n=1;n<200;++n){
        r.feedback.pos[2]=2000+(n%2?5:0);
        s=r.tick();TEST_ASSERT_EQUAL_INT(int(Fault::NONE),int(s.fault));TEST_ASSERT_FALSE(s.complete);
    }
    TEST_ASSERT_EQUAL_INT(int(Fault::CAL_SETTLE),int(r.tick().fault));
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(configurable_speed_and_encoder_jitter_limits_are_used);
    RUN_TEST(repeated_encoder_jitter_does_not_extend_the_step_deadline);
    RUN_TEST(mechanical_tail_after_ramp_has_its_own_settling_budget);
    RUN_TEST(two_second_deadline_starts_after_command_motion_ends);
    RUN_TEST(stable_on_the_deadline_is_accepted);
    RUN_TEST(common_band_requires_continuous_still_feedback);
    RUN_TEST(signed_calibration_and_repeated_start_do_not_compound);
    RUN_TEST(fine_steps_and_final_reversal_then_all_rechecked);
    RUN_TEST(travel_pose_and_missing_feedback_abort);
    RUN_TEST(movement_step_and_time_budgets_are_distinct);
    RUN_TEST(prediction_includes_outstanding_position_error);
    RUN_TEST(blocked_cable_yields_to_a_counterbalancing_cable);
    RUN_TEST(reduced_coarse_steps_spend_actual_travel_not_calls);
    RUN_TEST(reversal_steps_keep_the_fine_travel_budget_bounded);
    RUN_TEST(loose_cable_pose_uses_a_wider_commissioning_envelope);
    RUN_TEST(gearbox_load_during_motion_and_settling_does_not_reverse_cable);
    RUN_TEST(stationary_load_is_averaged_before_adjusting);
    RUN_TEST(wider_pose_limits_still_reject_excessive_offsets);
    return UNITY_END();
}
