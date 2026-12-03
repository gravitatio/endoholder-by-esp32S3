#include <unity.h>
#include <algorithm>
#include <cmath>
#include "rt/controller.h"
#include "rt/model.h"
using namespace rt;
void setUp() {} void tearDown() {}

struct Rig {
    Controller c{Params{},1,&benchStartupProfile}; TickInput in; TickOutput out;
    uint32_t seq=100; bool calibrated=false; int32_t tracking_error[4]={};
    Rig() { in.feedback.fresh_mask=15; for(int i=0;i<4;i++){in.feedback.pos[i]=2000;in.feedback.voltage[i]=120;} }
    void tick(const char* line=nullptr,bool hb=true) {
        in.now_us+=10000;
        for(int i=0;i<4;i++) {
            in.feedback.sample_us[i]=in.now_us;
            if(!calibrated) in.feedback.abs_load[i]=in.feedback.pos[i]>=2000+int(std::lround(benchStartupProfile.c0_mm[i]*countsPerMm(c.params())))?60:15;
        }
        if(hb && c.snapshot().session)c.heartbeat(c.snapshot().session,in.now_us);
        Command cmd;
        if(line){TEST_ASSERT_NULL(parseCommand(line,cmd));out=c.tick(in,&cmd);}else out=c.tick(in);
        if(out.write) for(int i=0;i<4;i++)in.feedback.pos[i]=out.goal[i]-(out.torque==1?0:tracking_error[i]);
        in.has_target=false;
    }
    void ready() {
        for(int n=0;n<15;n++)tick(); tick("ZERO,1"); tick("START,2");
        TEST_ASSERT_EQUAL_INT(int(State::HOMING),int(c.snapshot().state));
        bool calibrating=false;
        for(int n=0;n<500 && c.snapshot().state!=State::RUN && c.snapshot().state!=State::FAULT;n++) {tick();calibrating|=c.snapshot().state==State::CALIBRATING;}
        TEST_ASSERT_TRUE(calibrating);
        TEST_ASSERT_EQUAL_MESSAGE(int(State::RUN),int(c.snapshot().state),faultName(c.snapshot().fault));
        calibrated=true;for(auto& l:in.feedback.abs_load)l=60;
    }
    void move(Pose q) {
        for(int n=0;n<900;n++) {
            in.has_target=true;in.target={++seq,c.snapshot().session,in.now_us+10000,250,q};tick();
            TEST_ASSERT_EQUAL_MESSAGE(int(State::RUN),int(c.snapshot().state),faultName(c.snapshot().fault));
            if(n>50 && std::abs(c.snapshot().q_ref.yaw_deg-q.yaw_deg)<.001f && std::abs(c.snapshot().velocity.yaw_deg)<.001f) break;
        }
        TEST_ASSERT_FLOAT_WITHIN(.001f,q.yaw_deg,c.snapshot().q_ref.yaw_deg);
    }
    void stopped() { tick("STOP,5000");for(int n=0;n<100;n++)tick();TEST_ASSERT_EQUAL_INT(int(State::HOLD),int(c.snapshot().state)); }
};

void repeat_start_skips_homing_and_calibration_at_large_yaw() {
    Rig r;r.ready();r.move({0,0,90});r.stopped();
    const auto cal=r.c.calibration();const auto before=r.c.snapshot();
    TEST_ASSERT_GREATER_THAN(500,std::abs(r.in.feedback.pos[0]-r.c.zero().pos[0]));
    r.tick("START,5001");TEST_ASSERT_NULL(r.c.commandError());
    TEST_ASSERT_EQUAL_INT(int(State::RUN),int(r.c.snapshot().state));
    TEST_ASSERT_FLOAT_WITHIN(.001f,before.q_ref.yaw_deg,r.c.snapshot().q_ref.yaw_deg);
    for(int n=0;n<12;n++)r.tick();
    TEST_ASSERT_EQUAL_INT(int(State::RUN),int(r.c.snapshot().state));
    TEST_ASSERT_FLOAT_WITHIN(.001f,before.q_ref.yaw_deg,r.c.snapshot().q_ref.yaw_deg);
    TEST_ASSERT_EQUAL_UINT32(cal.revision,r.c.calibration().revision);
    TEST_ASSERT_EQUAL_UINT64(cal.time_us,r.c.calibration().time_us);
    TEST_ASSERT_EQUAL_FLOAT_ARRAY(before.alpha,r.c.snapshot().alpha,4);
}

void heartbeat_disconnect_reuses_calibration_but_changes_session() {
    Rig r;r.ready();r.move({0,0,-30});const auto old=r.c.snapshot().session;
    const auto cal=r.c.calibration();
    for(int n=0;n<100;n++)r.tick(nullptr,false);
    TEST_ASSERT_EQUAL_INT(int(State::HOLD),int(r.c.snapshot().state));
    r.tick("START,5001");TEST_ASSERT_NULL(r.c.commandError());
    TEST_ASSERT_EQUAL_INT(int(State::RUN),int(r.c.snapshot().state));
    TEST_ASSERT_NOT_EQUAL(old,r.c.snapshot().session);
    TEST_ASSERT_EQUAL_UINT32(cal.revision,r.c.calibration().revision);
    r.in.has_target=true;r.in.target={9000,old,r.in.now_us+10000,250,{}};r.tick();
    TEST_ASSERT_NOT_NULL(r.c.targetError());
}

void recoverable_faults_reset_without_repeating_preparation() {
    for(Fault reason:{Fault::FEEDBACK_LOST,Fault::WRITE_FAILED,Fault::HARD_LOAD,Fault::BUS_CONFIG}) {
        Rig r;r.ready();r.move({0,0,30});const auto cal=r.c.calibration();
        r.c.externalFault(reason);r.tick();
        for(int n=0;n<20;n++)r.tick();
        TEST_ASSERT_TRUE(r.c.snapshot().reset_allowed);
        r.tick("RESET,5000");TEST_ASSERT_NULL(r.c.commandError());TEST_ASSERT_FALSE(r.out.write);
        for(int n=0;n<15;n++)r.tick();
        r.tick("START,5001");TEST_ASSERT_NULL(r.c.commandError());
        TEST_ASSERT_EQUAL_INT(int(State::RUN),int(r.c.snapshot().state));
        TEST_ASSERT_EQUAL_UINT64(cal.time_us,r.c.calibration().time_us);
        TEST_ASSERT_FLOAT_WITHIN(.001f,30,r.c.snapshot().q_ref.yaw_deg);
    }
}

void failed_first_preparation_is_not_cached_as_complete() {
    Rig r;for(int n=0;n<15;n++)r.tick();r.tick("ZERO,1");r.tick("START,2");
    r.tick("STOP,3");for(int n=0;n<100;n++)r.tick();
    TEST_ASSERT_FALSE(r.c.calibration().valid);
    r.tick("START,4");TEST_ASSERT_NULL(r.c.commandError());
    TEST_ASSERT_EQUAL_INT(int(State::HOMING),int(r.c.snapshot().state));
}

void resume_uses_actual_position_after_small_external_displacement() {
    Rig r;r.ready();r.move({0,0,30});r.stopped();const auto cal=r.c.calibration();
    float mapped[4],comp[4];std::copy_n(r.c.snapshot().comp_mm,4,comp);
    TEST_ASSERT_TRUE(goalCounts(r.c.params(),r.c.zero(),{0,0,35},comp,mapped));
    for(int i=0;i<4;i++)r.in.feedback.pos[i]=int32_t(std::lround(mapped[i]))-cal.error[i];
    for(int n=0;n<20;n++)r.tick();
    TEST_ASSERT_EQUAL_INT(int(State::HOLD),int(r.c.snapshot().state));
    const auto feedback=r.in.feedback;
    r.tick("START,5001");TEST_ASSERT_NULL(r.c.commandError());
    TEST_ASSERT_EQUAL_INT(int(State::RUN),int(r.c.snapshot().state));
    TEST_ASSERT_FLOAT_WITHIN(.15f,35,r.c.snapshot().q_ref.yaw_deg);
    for(int i=0;i<4;i++)TEST_ASSERT_EQUAL_INT32(feedback.pos[i],r.out.goal[i]);
    TEST_ASSERT_EQUAL_UINT64(cal.time_us,r.c.calibration().time_us);
    for(int n=0;n<100;n++) {
        r.tick();TEST_ASSERT_EQUAL_MESSAGE(int(State::RUN),int(r.c.snapshot().state),faultName(r.c.snapshot().fault));
    }
    r.move({0,0,40});
}

void count_loss_and_explicit_zero_cannot_reuse_wrong_reference() {
    for(int variant=0;variant<2;variant++) {
        Rig r;r.ready();r.stopped();
        if(variant==0) {
            r.in.feedback.pos[0]+=4096;r.tick();
            for(int n=0;n<20;n++)r.tick();r.tick("RESET,5001");
            TEST_ASSERT_FALSE(r.c.zero().valid);r.tick("START,5002");TEST_ASSERT_NOT_NULL(r.c.commandError());
        } else {
            r.tick("ZERO,5001");TEST_ASSERT_NULL(r.c.commandError());TEST_ASSERT_FALSE(r.c.calibration().valid);
            r.tick("START,5002");TEST_ASSERT_NULL(r.c.commandError());
            TEST_ASSERT_EQUAL_INT(int(State::HOMING),int(r.c.snapshot().state));
        }
    }
}

void repeat_start_blends_real_encoder_error_before_following_target() {
    for(int variant=0;variant<2;variant++) {
        Rig r;
        if(variant==1) for(int i=0;i<4;i++)r.tracking_error[i]=6;
        r.ready();r.move({0,0,30});r.stopped();
        const auto cal=r.c.calibration();
        if(variant==1) for(int i=0;i<4;i++)TEST_ASSERT_EQUAL_INT32(6,cal.error[i]);
        // A stopped encoder can differ by a few counts from its commanded point.
        // Existing tests used exact, instantaneous servo tracking and missed this.
        if(variant==0) for(int i=0;i<4;i++)r.in.feedback.pos[i]-=4+i;
        for(int n=0;n<20;n++)r.tick();
        const auto measured=r.in.feedback;
        r.tick("START,5001");TEST_ASSERT_NULL(r.c.commandError());
        for(int i=0;i<4;i++)TEST_ASSERT_EQUAL_INT32(measured.pos[i],r.out.goal[i]);
        int32_t previous[4];std::copy_n(r.out.goal,4,previous);
        // Exercise the post-ACK control ticks, not just START acceptance.
        for(int n=0;n<200;n++) {
            r.tick();
            TEST_ASSERT_EQUAL_MESSAGE(int(State::RUN),int(r.c.snapshot().state),faultName(r.c.snapshot().fault));
            TEST_ASSERT_FLOAT_WITHIN(.001f,30,r.c.snapshot().q_ref.yaw_deg);
            for(int i=0;i<4;i++) {
                TEST_ASSERT_INT_WITHIN(6,previous[i],r.out.goal[i]);
                previous[i]=r.out.goal[i];
            }
        }
        r.move({0,0,35});
        TEST_ASSERT_EQUAL_UINT64(cal.time_us,r.c.calibration().time_us);
        TEST_ASSERT_EQUAL_UINT32(cal.revision,r.c.calibration().revision);
    }
}

void torque_off_without_count_loss_preserves_this_boots_preparation() {
    Rig r;r.ready();r.move({0,0,30});const auto cal=r.c.calibration();
    r.tick("TORQUE,5000,0");TEST_ASSERT_FALSE(r.out.write);TEST_ASSERT_EQUAL_INT(0,r.out.torque);
    TEST_ASSERT_EQUAL_UINT32(0,r.c.snapshot().session);
    TEST_ASSERT_TRUE(r.c.zero().valid);TEST_ASSERT_TRUE(r.c.calibration().valid);
    for(int n=0;n<20;n++)r.tick();
    r.tick("START,5001");TEST_ASSERT_NULL(r.c.commandError());
    TEST_ASSERT_EQUAL_INT(int(State::RUN),int(r.c.snapshot().state));
    TEST_ASSERT_EQUAL_UINT64(cal.time_us,r.c.calibration().time_us);
    TEST_ASSERT_FLOAT_WITHIN(.001f,30,r.c.snapshot().q_ref.yaw_deg);
}

void target_timeout_during_start_takeover_can_resume() {
    Rig r;r.ready();r.move({0,0,30});r.stopped();
    for(int i=0;i<4;i++)r.in.feedback.pos[i]-=19;
    for(int n=0;n<20;n++)r.tick();
    r.tick("START,5001");TEST_ASSERT_NULL(r.c.commandError());
    r.in.has_target=true;
    r.in.target={++r.seq,r.c.snapshot().session,r.in.now_us+10000,50,{0,0,35}};
    r.tick();
    for(int n=0;n<10;n++)r.tick();
    TEST_ASSERT_EQUAL_INT(int(State::PAUSED),int(r.c.snapshot().state));
    r.move({0,0,35});
}

void start_takeover_freezes_learning_and_accepts_stop() {
    Rig r;r.ready();r.stopped();const auto cal=r.c.calibration();
    for(int i=0;i<4;i++){r.in.feedback.pos[i]-=19;r.in.feedback.abs_load[i]=15;}
    for(int n=0;n<20;n++)r.tick();
    r.tick("START,5001");TEST_ASSERT_NULL(r.c.commandError());
    for(int n=0;n<10;n++) {
        r.tick();TEST_ASSERT_EQUAL_INT(int(State::RUN),int(r.c.snapshot().state));
        for(int i=0;i<4;i++)TEST_ASSERT_FALSE(r.c.snapshot().learn_allowed[i]);
    }
    r.stopped();
    for(auto& l:r.in.feedback.abs_load)l=60;
    r.tick("START,5002");TEST_ASSERT_NULL(r.c.commandError());
    r.move({0,0,5});TEST_ASSERT_EQUAL_UINT64(cal.time_us,r.c.calibration().time_us);
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(repeat_start_skips_homing_and_calibration_at_large_yaw);
    RUN_TEST(heartbeat_disconnect_reuses_calibration_but_changes_session);
    RUN_TEST(recoverable_faults_reset_without_repeating_preparation);
    RUN_TEST(failed_first_preparation_is_not_cached_as_complete);
    RUN_TEST(resume_uses_actual_position_after_small_external_displacement);
    RUN_TEST(repeat_start_blends_real_encoder_error_before_following_target);
    RUN_TEST(count_loss_and_explicit_zero_cannot_reuse_wrong_reference);
    RUN_TEST(torque_off_without_count_loss_preserves_this_boots_preparation);
    RUN_TEST(target_timeout_during_start_takeover_can_resume);
    RUN_TEST(start_takeover_freezes_learning_and_accepts_stop);
    return UNITY_END();
}
