#include <unity.h>
#include <cmath>
#include <cstdio>
#include <algorithm>
#include <initializer_list>
#include "rt/controller.h"
using namespace rt;
void setUp() {} void tearDown() {}
Params tightRegressionParams() {
    Params p;p.load_high=100;p.recover_low=55;p.recover_high=65;
    p.hard_load=220;p.instant_load=300;
    p.calibration_xy_mm=.5f;p.calibration_yaw_deg=.5f;
    p.calibration_settle_ms=100;p.calibration_timeout_ms=30000;return p;
}
struct Rig {
    Controller c{tightRegressionParams()};TickInput in; TickOutput out;
    Rig(){in.feedback.fresh_mask=15;for(int i=0;i<4;i++){in.feedback.pos[i]=2000;in.feedback.abs_load[i]=60;in.feedback.voltage[i]=120;}}
    void tick(const char* line=nullptr,bool hb=true){in.now_us+=10000;for(auto& t:in.feedback.sample_us)t=in.now_us;if(hb&&c.snapshot().session)c.heartbeat(c.snapshot().session,in.now_us);Command cmd;if(line){TEST_ASSERT_NULL(parseCommand(line,cmd));out=c.tick(in,&cmd);}else out=c.tick(in);if(out.write) for(int i=0;i<4;i++)in.feedback.pos[i]=out.goal[i];in.has_target=false;in.stop_requested=false;}
    void ready(){for(int i=0;i<12;i++)tick();tick("ZERO,1");TEST_ASSERT_NULL(c.commandError());TEST_ASSERT_FALSE(out.write);tick("START,2");TEST_ASSERT_NULL(c.commandError());for(int i=0;i<120 && c.snapshot().state!=State::RUN;i++)tick();TEST_ASSERT_EQUAL(int(State::RUN),int(c.snapshot().state));}
    void target(uint32_t seq=3){in.has_target=true;in.target={seq,c.snapshot().session,in.now_us+10000,50,{1,0,0}};tick();}
};
void zero_and_start_no_init(){Rig r;r.ready();TEST_ASSERT_TRUE(r.c.zero().valid);TEST_ASSERT_TRUE(r.c.calibration().valid);TEST_ASSERT_EQUAL(2000,r.c.zero().pos[0]);}
void ttl_pause_keeps_session_and_resumes(){Rig r;r.ready();r.target();auto session=r.c.snapshot().session;for(int i=0;i<8;i++)r.tick();TEST_ASSERT_EQUAL(int(State::PAUSED),int(r.c.snapshot().state));TEST_ASSERT_EQUAL(session,r.c.snapshot().session);r.target(4);TEST_ASSERT_EQUAL(int(State::RUN),int(r.c.snapshot().state));}
void stop_invalidates_late_target(){Rig r;r.ready();auto s=r.c.snapshot().session;r.in.stop_requested=true;r.tick();TEST_ASSERT_EQUAL(0,r.c.snapshot().session);r.in.has_target=true;r.in.target={9,s,r.in.now_us+10000,250,{1,0,0}};r.tick();TEST_ASSERT_NOT_EQUAL(int(State::RUN),int(r.c.snapshot().state));TEST_ASSERT_NOT_NULL(r.c.targetError());}
void hb_loss_does_not_resume(){Rig r;r.ready();for(int i=0;i<30;i++)r.tick(nullptr,false);TEST_ASSERT_EQUAL(int(State::HOLD),int(r.c.snapshot().state));TEST_ASSERT_EQUAL(0,r.c.snapshot().session);}
void stale_feedback_never_written_as_actual(){Rig r;r.ready();r.in.feedback.fresh_mask=7;r.tick();TEST_ASSERT_FALSE(r.out.write);for(int i=0;i<4;i++){r.in.now_us+=10000;r.out=r.c.tick(r.in);}TEST_ASSERT_EQUAL(int(State::FAULT),int(r.c.snapshot().state));TEST_ASSERT_FALSE(r.out.write);}
void reset_never_moves(){Rig r;r.ready();r.in.feedback.abs_load[0]=300;r.tick();TEST_ASSERT_EQUAL(int(State::FAULT),int(r.c.snapshot().state));r.tick("RESET,10");TEST_ASSERT_NOT_NULL(r.c.commandError());r.in.feedback.abs_load[0]=60;for(int i=0;i<15;i++)r.tick();r.tick("RESET,11");TEST_ASSERT_NULL(r.c.commandError());TEST_ASSERT_FALSE(r.out.write);TEST_ASSERT_EQUAL(-1,r.out.torque);TEST_ASSERT_EQUAL(int(State::HOLD),int(r.c.snapshot().state));}
void target_during_start_rejected(){Rig r;for(int i=0;i<12;i++)r.tick();r.tick("ZERO,1");r.tick("START,2");r.target();TEST_ASSERT_NOT_NULL(r.c.targetError());}
void torque_off_cancels_running_and_preserves_zero(){Rig r;r.ready();r.target();r.tick("TORQUE,10,0");TEST_ASSERT_FALSE(r.out.write);TEST_ASSERT_EQUAL(0,r.out.torque);TEST_ASSERT_TRUE(r.c.zero().valid);TEST_ASSERT_TRUE(r.c.calibration().valid);TEST_ASSERT_EQUAL(0,r.c.snapshot().session);}
void late_frame_stop_does_not_advance_reference(){Rig r;r.ready();r.target();auto pose=r.c.snapshot().q_ref;r.in.now_us+=40000;r.in.stop_requested=true;r.tick();TEST_ASSERT_FALSE(r.out.write);TEST_ASSERT_FLOAT_WITHIN(.0001f,pose.x_mm,r.c.snapshot().q_ref.x_mm);}
void count_jump_requires_zero_but_reset_can_clear(){Rig r;r.ready();r.in.feedback.pos[0]+=4096;r.tick();TEST_ASSERT_EQUAL(int(Fault::COUNT_JUMP),int(r.c.snapshot().fault));TEST_ASSERT_FALSE(r.c.zero().valid);for(int i=0;i<15;i++)r.tick();r.tick("RESET,10");TEST_ASSERT_NULL(r.c.commandError());TEST_ASSERT_FALSE(r.c.zero().valid);}
void learning_rate_not_divided_by_control_to_learning_ratio(){
    Rig r;for(int i=0;i<12;i++)r.tick();r.tick("ZERO,1");r.in.feedback.abs_load[0]=50;r.tick("START,2");
    for(int i=0;i<300 && r.c.snapshot().state!=State::RUN;i++){r.tick();if(r.in.feedback.pos[0]>=2004)r.in.feedback.abs_load[0]=60;}
    TEST_ASSERT_EQUAL(int(State::RUN),int(r.c.snapshot().state));
    TEST_ASSERT_GREATER_THAN_FLOAT(0,r.c.calibration().c0_mm[0]);
    r.in.feedback.abs_load[0]=10;
    for(int i=0;i<70;i++)r.tick();
    const float a=r.c.snapshot().alpha[0];
    for(int i=0;i<100;i++)r.tick();
    TEST_ASSERT_EQUAL(int(State::RUN),int(r.c.snapshot().state));
    TEST_ASSERT_FLOAT_WITHIN(.025f,.1f,r.c.snapshot().alpha[0]-a);
}
void stopped_stop_does_not_resurrect_fault_velocity(){Rig r;r.ready();for(int i=0;i<30;i++)r.target(100+i);r.in.feedback.abs_load[0]=300;r.tick();r.in.feedback.abs_load[0]=60;for(int i=0;i<15;i++)r.tick();r.tick("RESET,1000");TEST_ASSERT_NULL(r.c.commandError());r.tick("STOP,1001");TEST_ASSERT_FALSE(r.out.write);TEST_ASSERT_EQUAL(int(State::HOLD),int(r.c.snapshot().state));}
void missed_start_never_enables_old_goal(){Rig r;for(int i=0;i<12;i++)r.tick();r.tick("ZERO,1");r.in.deadline_missed=true;r.tick("START,2");TEST_ASSERT_EQUAL(-1,r.out.torque);TEST_ASSERT_FALSE(r.out.write);TEST_ASSERT_EQUAL(0,r.c.snapshot().session);TEST_ASSERT_NOT_NULL(r.c.commandError());}
void expired_session_rejects_feed_same_tick(){Rig r;r.ready();for(int i=0;i<24;i++)r.tick(nullptr,false);r.tick("FEED,20,0",false);TEST_ASSERT_FALSE(r.out.start_feed);TEST_ASSERT_NOT_NULL(r.c.commandError());TEST_ASSERT_EQUAL(0,r.c.snapshot().session);}
void second_fault_invalidates_zero(){Rig r;r.ready();r.in.feedback.abs_load[0]=300;r.tick();r.in.feedback.abs_load[0]=60;r.in.feedback.pos[1]+=1000;r.tick();TEST_ASSERT_FALSE(r.c.zero().valid);TEST_ASSERT_FALSE(r.c.calibration().valid);}
void rotating_missing_axis_is_not_complete_feedback(){Rig r;r.ready();for(int n=0;n<5;n++){r.in.now_us+=10000;r.in.feedback.fresh_mask=15^(1<<(n%4));for(int i=0;i<4;i++)if(r.in.feedback.fresh_mask&(1<<i))r.in.feedback.sample_us[i]=r.in.now_us;r.c.heartbeat(r.c.snapshot().session,r.in.now_us);r.out=r.c.tick(r.in);}TEST_ASSERT_EQUAL(int(State::FAULT),int(r.c.snapshot().state));TEST_ASSERT_EQUAL(int(Fault::FEEDBACK_LOST),int(r.c.snapshot().fault));TEST_ASSERT_FALSE(r.c.snapshot().estimate.valid);}
void coarse_calibration_can_move_and_settle_with_external_acceleration(){
    Rig r;for(int i=0;i<12;i++)r.tick();r.tick("ZERO,1");
    for(auto& load:r.in.feedback.abs_load)load=15;
    r.tick("START,2");
    for(int n=0;n<800 && r.c.snapshot().state!=State::RUN && r.c.snapshot().state!=State::FAULT;n++) {
        // Simulate bounded tracking error under load. Preflight must account
        // for the outstanding error as well as each new increment.
        for(int i=0;i<4;i++){r.in.feedback.pos[i]=2000+(r.c.snapshot().goal[i]-2000)/4;r.in.feedback.abs_load[i]=r.c.snapshot().goal[i]>=2012?60:15;}
        r.tick();
    }
    TEST_ASSERT_EQUAL_MESSAGE(int(State::RUN),int(r.c.snapshot().state),faultName(r.c.snapshot().fault));
    for(auto g:r.c.calibration().goal)TEST_ASSERT_EQUAL(2012,g);
}
void late_heartbeat_does_not_revive_session(){Rig r;r.ready();r.in.now_us+=251000;TEST_ASSERT_NOT_NULL(r.c.heartbeat(r.c.snapshot().session,r.in.now_us));r.tick(nullptr,false);TEST_ASSERT_EQUAL(0,r.c.snapshot().session);}
void start_with_continuous_offset_can_home(){Rig r;for(int i=0;i<12;i++)r.tick();r.tick("ZERO,1");for(int i=0;i<4;i++)r.in.feedback.pos[i]+=40;for(int i=0;i<12;i++)r.tick();r.tick("START,2");TEST_ASSERT_NULL(r.c.commandError());TEST_ASSERT_EQUAL(2040,r.out.goal[0]);TEST_ASSERT_EQUAL(1,r.out.torque);}
void heartbeat_received_after_tick_timestamp_does_not_underflow() {
    Rig r;r.ready();const auto session=r.c.snapshot().session;
    // Core0 receives HB after Core1 sampled this tick's time, before its mailbox read.
    TEST_ASSERT_NULL(r.c.heartbeat(session,r.in.now_us+10001));
    r.tick(nullptr,false);
    TEST_ASSERT_EQUAL(session,r.c.snapshot().session);
    TEST_ASSERT_EQUAL(int(State::RUN),int(r.c.snapshot().state));
    TEST_ASSERT_EQUAL(0,r.c.snapshot().heartbeat_age_ms);
    for(int i=0;i<26;i++)r.tick(nullptr,false);
    TEST_ASSERT_EQUAL(int(State::HOLD),int(r.c.snapshot().state));
    TEST_ASSERT_EQUAL_STRING("HEARTBEAT",r.c.snapshot().pause_reason);
}

void low_load_calibration_with_full_encoder_response_keeps_pose_in_bounds() {
    Rig r;for(int i=0;i<12;i++)r.tick();r.tick("ZERO,1");
    for(auto& load:r.in.feedback.abs_load)load=15;
    r.tick("START,2");
    for(int n=0;n<1500 && r.c.snapshot().state!=State::RUN && r.c.snapshot().state!=State::FAULT;n++) {
        // Encoder feedback fully follows each command. Every cable needs
        // 24 counts of take-up before its load reaches the recovery band.
        for(int i=0;i<4;i++)r.in.feedback.abs_load[i]=r.in.feedback.pos[i]>=2024?60:15;
        r.tick();
    }
    const auto& snap=r.c.snapshot();
    if(snap.state!=State::RUN) printf("fault=%s pose=%.3f/%.3f/%.3f pos=%d/%d/%d/%d\n",faultName(snap.fault),snap.estimate.pose.x_mm,snap.estimate.pose.y_mm,snap.estimate.pose.yaw_deg,snap.feedback.pos[0],snap.feedback.pos[1],snap.feedback.pos[2],snap.feedback.pos[3]);
    TEST_ASSERT_EQUAL_MESSAGE(int(State::RUN),int(snap.state),faultName(snap.fault));
    TEST_ASSERT_TRUE(r.c.calibration().valid);
    TEST_ASSERT_TRUE(std::abs(snap.estimate.pose.x_mm)<=.5f);
    TEST_ASSERT_TRUE(std::abs(snap.estimate.pose.y_mm)<=.5f);
    TEST_ASSERT_TRUE(std::abs(snap.estimate.pose.yaw_deg)<=.5f);
    TEST_ASSERT_EQUAL(2000,r.c.zero().pos[0]);
    r.tick("STOP,90");for(int i=0;i<15;i++)r.tick();
    r.tick("START,91");for(int i=0;i<300 && r.c.snapshot().state!=State::RUN;i++)r.tick();
    TEST_ASSERT_EQUAL(int(State::RUN),int(r.c.snapshot().state));
    TEST_ASSERT_EQUAL(1,r.c.calibration().revision);
    TEST_ASSERT_EQUAL(2000,r.c.zero().pos[0]);
    r.c.externalFault(Fault::CAL_POSE);r.tick();
    for(int i=0;i<15;i++)r.tick();
    TEST_ASSERT_TRUE(r.c.snapshot().reset_allowed);
    r.tick("RESET,92");
    TEST_ASSERT_NULL(r.c.commandError());
    TEST_ASSERT_FALSE(r.out.write);
    for(int i=0;i<15;i++)r.tick();
    r.tick("START,93");TEST_ASSERT_NULL(r.c.commandError());
    for(int i=0;i<500 && r.c.snapshot().state!=State::RUN;i++)r.tick();
    TEST_ASSERT_EQUAL_MESSAGE(int(State::RUN),int(r.c.snapshot().state),faultName(r.c.snapshot().fault));
    TEST_ASSERT_EQUAL(1,r.c.calibration().revision);
    TEST_ASSERT_EQUAL(2000,r.c.zero().pos[0]);
}
void calibration_budget_case(int scenario) {
    Rig r;for(int i=0;i<12;i++)r.tick();r.tick("ZERO,1");
    const int required=32;
    auto update_load=[&]() {
        for(int i=0;i<4;i++) {
            const int delta=r.in.feedback.pos[i]-2000;
            r.in.feedback.abs_load[i]=scenario==2?
                uint16_t(std::max(0,std::min(60,40+(delta-16)*5/4))):
                uint16_t(delta>=required?60:50);
        }
    };
    update_load();r.tick("START,2");
    for(int n=0;n<3000 && r.c.snapshot().state!=State::RUN && r.c.snapshot().state!=State::FAULT;n++) {
        update_load();r.tick();
        if(r.c.snapshot().estimate.valid) {
            const auto q=r.c.snapshot().estimate.pose;
            TEST_ASSERT_LESS_OR_EQUAL_FLOAT(.5f,std::abs(q.x_mm));
            TEST_ASSERT_LESS_OR_EQUAL_FLOAT(.5f,std::abs(q.y_mm));
            TEST_ASSERT_LESS_OR_EQUAL_FLOAT(.5f,std::abs(q.yaw_deg));
        }
    }
    const auto& s=r.c.snapshot();
    if(s.state!=State::RUN)printf("scenario=%d fault=%s t=%.2f pos=%d/%d/%d/%d load=%u/%u/%u/%u\n",scenario,faultName(s.fault),r.in.now_us/1.e6,s.feedback.pos[0],s.feedback.pos[1],s.feedback.pos[2],s.feedback.pos[3],s.feedback.abs_load[0],s.feedback.abs_load[1],s.feedback.abs_load[2],s.feedback.abs_load[3]);
    TEST_ASSERT_EQUAL_MESSAGE(int(State::RUN),int(s.state),faultName(s.fault));
    TEST_ASSERT_TRUE(r.c.calibration().valid);
    for(int i=0;i<4;i++) {
        TEST_ASSERT_EQUAL_INT32(2000,r.c.zero().pos[i]);
        TEST_ASSERT_GREATER_OR_EQUAL_FLOAT(55.f,r.c.calibration().load[i]);
        TEST_ASSERT_LESS_OR_EQUAL_FLOAT(65.f,r.c.calibration().load[i]);
    }
}
void four_cables_can_each_finish_fine_adjustment() {calibration_budget_case(1);}
void coarse_then_gradual_load_rise_finishes() {calibration_budget_case(2);}

void fault_keeps_load_filter_live_without_learning_or_motion() {
    Rig r;r.ready();
    TEST_ASSERT_EQUAL_FLOAT(60.f,r.c.snapshot().filtered[0]);
    r.c.externalFault(Fault::CAL_POSE);r.tick();
    TEST_ASSERT_EQUAL(int(State::FAULT),int(r.c.snapshot().state));
    const float alpha=r.c.snapshot().alpha[0];
    r.in.feedback.abs_load[0]=0;r.in.feedback.abs_load[1]=100;
    for(int i=0;i<40;i++) {
        r.tick();TEST_ASSERT_FALSE(r.out.write);TEST_ASSERT_FALSE(r.c.snapshot().learn_allowed[0]);
    }
    TEST_ASSERT_LESS_THAN_FLOAT(5.f,r.c.snapshot().filtered[0]);
    TEST_ASSERT_GREATER_THAN_FLOAT(95.f,r.c.snapshot().filtered[1]);
    TEST_ASSERT_EQUAL_FLOAT(alpha,r.c.snapshot().alpha[0]);
    TEST_ASSERT_TRUE(r.c.snapshot().reset_allowed);
}

void default_load_threshold_tolerates_drive_load_but_stops_sustained_high_load(){
    Rig r;r.c=Controller(Params{});r.ready();
    r.in.feedback.abs_load[0]=500;r.in.feedback.speed[0]=200;
    for(int n=0;n<80;++n){r.target(100+n);TEST_ASSERT_EQUAL(int(State::RUN),int(r.c.snapshot().state));TEST_ASSERT_FALSE(r.c.snapshot().load_pause);}
    TEST_ASSERT_FLOAT_WITHIN(.0001f,1.f,r.c.snapshot().alpha[0]);
    r.in.feedback.abs_load[0]=501;
    for(int n=0;n<100 && r.c.snapshot().state==State::RUN;++n)r.target(200+n);
    TEST_ASSERT_TRUE(r.c.snapshot().load_pause);
    TEST_ASSERT_EQUAL_STRING("LOAD",r.c.snapshot().pause_reason);
    TEST_ASSERT_EQUAL(int(Fault::NONE),int(r.c.snapshot().fault));
}
void larger_slack_takeup_can_finish_with_default_calibration_limits(){
    for(int takeup:{120,240}) {
    Rig r;r.c=Controller(Params{});for(int i=0;i<12;++i)r.tick();r.tick("ZERO,1");
    for(auto& load:r.in.feedback.abs_load)load=15;
    r.tick("START,2");
    for(int n=0;n<6000 && r.c.snapshot().state!=State::RUN && r.c.snapshot().state!=State::FAULT;++n){
        for(int i=0;i<4;++i)r.in.feedback.abs_load[i]=r.in.feedback.pos[i]>=2000+takeup?60:15;
        r.tick();
    }
    const auto& s=r.c.snapshot();
    if(s.state!=State::RUN)printf("large_slack fault=%s t=%llu pos=%d/%d/%d/%d pose=%f/%f/%f\n",faultName(s.fault),(unsigned long long)r.in.now_us,s.feedback.pos[0],s.feedback.pos[1],s.feedback.pos[2],s.feedback.pos[3],s.estimate.pose.x_mm,s.estimate.pose.y_mm,s.estimate.pose.yaw_deg);
    TEST_ASSERT_EQUAL_MESSAGE(int(State::RUN),int(s.state),faultName(s.fault));
    TEST_ASSERT_TRUE(r.c.calibration().valid);
    for(auto g:r.c.calibration().goal)TEST_ASSERT_GREATER_OR_EQUAL_INT(2000+takeup,g);
    TEST_ASSERT_EQUAL_INT(2000,r.c.zero().pos[0]);
    }
}
void calibration_accepts_mechanical_motion_after_the_command_ramp() {
    Rig r;r.c=Controller(Params{});for(int i=0;i<12;++i)r.tick();r.tick("ZERO,1");
    r.in.feedback.abs_load[0]=15;r.tick("START,2");
    int last_goal=2000,tail_ticks=0;
    for(int n=0;n<600 && r.c.snapshot().state!=State::RUN && r.c.snapshot().state!=State::FAULT;++n){
        const auto goal=r.c.snapshot().goal[0];
        if(goal!=last_goal){tail_ticks=80;last_goal=goal;}
        r.in.feedback.speed[0]=tail_ticks>0?150:0;
        if(tail_ticks>0)--tail_ticks;
        r.in.feedback.abs_load[0]=goal>=2024?60:15;
        r.tick();
    }
    TEST_ASSERT_EQUAL_MESSAGE(int(State::RUN),int(r.c.snapshot().state),faultName(r.c.snapshot().fault));
    TEST_ASSERT_EQUAL_INT32(2024,r.c.calibration().goal[0]);
    TEST_ASSERT_EQUAL_INT32(2000,r.c.zero().pos[0]);
}
int main(){UNITY_BEGIN();RUN_TEST(calibration_accepts_mechanical_motion_after_the_command_ramp);RUN_TEST(larger_slack_takeup_can_finish_with_default_calibration_limits);RUN_TEST(default_load_threshold_tolerates_drive_load_but_stops_sustained_high_load);RUN_TEST(four_cables_can_each_finish_fine_adjustment);RUN_TEST(coarse_then_gradual_load_rise_finishes);RUN_TEST(low_load_calibration_with_full_encoder_response_keeps_pose_in_bounds);RUN_TEST(fault_keeps_load_filter_live_without_learning_or_motion);RUN_TEST(heartbeat_received_after_tick_timestamp_does_not_underflow);RUN_TEST(zero_and_start_no_init);RUN_TEST(ttl_pause_keeps_session_and_resumes);RUN_TEST(stop_invalidates_late_target);RUN_TEST(hb_loss_does_not_resume);RUN_TEST(stale_feedback_never_written_as_actual);RUN_TEST(reset_never_moves);RUN_TEST(target_during_start_rejected);RUN_TEST(torque_off_cancels_running_and_preserves_zero);RUN_TEST(late_frame_stop_does_not_advance_reference);RUN_TEST(count_jump_requires_zero_but_reset_can_clear);RUN_TEST(learning_rate_not_divided_by_control_to_learning_ratio);RUN_TEST(stopped_stop_does_not_resurrect_fault_velocity);RUN_TEST(missed_start_never_enables_old_goal);RUN_TEST(expired_session_rejects_feed_same_tick);RUN_TEST(second_fault_invalidates_zero);RUN_TEST(rotating_missing_axis_is_not_complete_feedback);RUN_TEST(coarse_calibration_can_move_and_settle_with_external_acceleration);RUN_TEST(late_heartbeat_does_not_revive_session);RUN_TEST(start_with_continuous_offset_can_home);return UNITY_END();}
