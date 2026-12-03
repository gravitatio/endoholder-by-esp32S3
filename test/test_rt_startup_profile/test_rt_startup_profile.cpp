#include <unity.h>
#include <algorithm>
#include <cmath>
#include "rt/calibration.h"
#include "rt/controller.h"
#include "rt/model.h"
using namespace rt;
void setUp() {} void tearDown() {}
// Keep behavior regressions independent of later bench reference updates.
constexpr StartupTensionProfile initialProfileFixture{
    {0.9167069188f,0.6516350387f,0.5522330836f,0.5632777453f},
    68.9f,16.f,95.75f,117.f,7.f,9.f,{-1,-1,-1,-1},40.f,80.f
};

struct Rig {
    Params p; Zero z; Feedback f; Calibration c;
    int32_t hold[4]={2000,2000,2000,2000}; uint64_t now=0;
    Rig() {
        z.valid=model(p).inverse({},z.length);f.fresh_mask=15;
        for(int i=0;i<4;i++){z.pos[i]=f.pos[i]=hold[i];f.voltage[i]=120;}
    }
    void begin(const StartupTensionProfile* profile=&initialProfileFixture) {
        z.valid=model(p).inverse({},z.length);c.begin(now,z,hold,p,0,profile);
    }
    CalibrationStep tick(bool moving=false) {
        now+=10000;for(auto& t:f.sample_us)t=now;
        return c.tick(now,f,estimatePose(p,z,f,{},now),p,moving);
    }
    CalibrationStep next() {
        CalibrationStep s;
        for(int n=0;n<200;n++) {s=tick();if(s.write || s.complete || s.fault!=Fault::NONE)break;}
        return s;
    }
};

void profile_takes_up_all_slack_cables_then_records_actual_result() {
    Rig r;r.begin();auto s=r.next();
    TEST_ASSERT_EQUAL_INT(int(Fault::NONE),int(s.fault));TEST_ASSERT_TRUE(s.write);
    const int32_t expected[4]={2066,2047,2040,2041};
    TEST_ASSERT_EQUAL_INT32_ARRAY(expected,s.goal,4);
    for(int i=0;i<4;i++){r.f.pos[i]=s.goal[i]-6;r.f.abs_load[i]=60;}
    s=r.next();TEST_ASSERT_TRUE(s.complete);
    const auto& cal=r.c.result();
    for(int i=0;i<4;i++) {
        TEST_ASSERT_EQUAL_INT32(expected[i],cal.goal[i]);
        TEST_ASSERT_EQUAL_INT32(expected[i]-6,cal.pos[i]);
        TEST_ASSERT_EQUAL_INT32(6,cal.error[i]);
        TEST_ASSERT_FLOAT_WITHIN(.00001f,(expected[i]-2000)/countsPerMm(r.p),cal.c0_mm[i]);
        TEST_ASSERT_FLOAT_WITHIN(.001f,60,cal.load[i]);
    }
}

void profile_does_not_tighten_in_band_or_high_load_axes() {
    Rig r;r.f.abs_load[0]=60;r.f.abs_load[1]=150;r.f.abs_load[3]=60;r.begin();
    const auto s=r.next();TEST_ASSERT_TRUE(s.write);
    TEST_ASSERT_EQUAL_INT32(2000,s.goal[0]);TEST_ASSERT_EQUAL_INT32(2000,s.goal[1]);
    TEST_ASSERT_EQUAL_INT32(2040,s.goal[2]);TEST_ASSERT_EQUAL_INT32(2000,s.goal[3]);
}

void geometry_or_load_band_change_disables_saved_hint() {
    for(int variant=0;variant<3;variant++) {
        Rig r;if(variant==0)r.p.model_L=118;
        if(variant==1)r.p.recover_low=55;
        if(variant==2)r.p.length_sign[0]=1;
        r.begin();const auto s=r.next();TEST_ASSERT_TRUE(s.write);
        TEST_ASSERT_EQUAL_INT32(2000-r.p.length_sign[0]*24,s.goal[0]);
        for(int i=1;i<4;i++)TEST_ASSERT_EQUAL_INT32(2000,s.goal[i]);
    }
}

void profile_does_not_add_again_to_an_existing_compensation() {
    Rig r;for(int i=0;i<4;i++)r.f.pos[i]=r.hold[i]=2080;
    r.begin();const auto s=r.next();TEST_ASSERT_TRUE(s.write);
    TEST_ASSERT_EQUAL_INT32(2104,s.goal[0]);
    for(int i=1;i<4;i++)TEST_ASSERT_EQUAL_INT32(2080,s.goal[i]);
}

void profile_outside_count_or_pose_limits_falls_back_to_small_search() {
    for(int variant=0;variant<2;variant++) {
        Rig r;if(variant==0)r.p.comp_max_counts=30;
        else {r.p.calibration_yaw_deg=.1f;r.p.calibration_xy_mm=.1f;}
        r.begin();const auto s=r.next();
        TEST_ASSERT_FALSE(s.complete);
        for(int i=0;i<4;i++)TEST_ASSERT_LESS_OR_EQUAL_INT32(24,std::abs(s.goal[i]-2000));
    }
}

void profile_still_requires_stationary_load_and_continuous_dwell() {
    Rig r;r.begin();auto s=r.next();TEST_ASSERT_TRUE(s.write);
    for(int i=0;i<4;i++){r.f.pos[i]=s.goal[i];r.f.abs_load[i]=180;}
    for(int n=0;n<50;n++) {s=r.tick(true);TEST_ASSERT_FALSE(s.write);TEST_ASSERT_FALSE(s.complete);}
    for(auto& load:r.f.abs_load)load=60;
    for(int n=0;n<50;n++)TEST_ASSERT_FALSE(r.tick().complete);
    TEST_ASSERT_TRUE(r.next().complete);
}

struct ControlRig {
    Controller c;TickInput in;TickOutput out;
    explicit ControlRig(const StartupTensionProfile* profile):c(Params{},1,profile) {
        in.feedback.fresh_mask=15;
        for(int i=0;i<4;i++){in.feedback.pos[i]=2000;in.feedback.voltage[i]=120;}
    }
    void tick(const char* line=nullptr,bool hb=true) {
        in.now_us+=10000;for(auto& t:in.feedback.sample_us)t=in.now_us;
        const int required[4]={66,47,40,41};
        for(int i=0;i<4;i++)in.feedback.abs_load[i]=in.feedback.pos[i]>=2000+required[i]?60:15;
        if(hb && c.snapshot().session)c.heartbeat(c.snapshot().session,in.now_us);
        Command cmd;if(line){TEST_ASSERT_NULL(parseCommand(line,cmd));out=c.tick(in,&cmd);}else out=c.tick(in);
        if(out.write)for(int i=0;i<4;i++)in.feedback.pos[i]=out.goal[i];
    }
    void start() {for(int n=0;n<15;n++)tick();tick("ZERO,1");tick("START,2");TEST_ASSERT_NULL(c.commandError());}
};

void controller_uses_profile_with_existing_homing_and_real_calibration() {
    ControlRig r(&initialProfileFixture);r.start();
    bool homed=false,calibrating=false;int n=0;
    for(;n<300 && r.c.snapshot().state!=State::RUN && r.c.snapshot().state!=State::FAULT;n++) {
        homed|=r.c.snapshot().state==State::HOMING;calibrating|=r.c.snapshot().state==State::CALIBRATING;r.tick();
    }
    TEST_ASSERT_TRUE(homed);TEST_ASSERT_TRUE(calibrating);
    TEST_ASSERT_EQUAL_MESSAGE(int(State::RUN),int(r.c.snapshot().state),faultName(r.c.snapshot().fault));
    TEST_ASSERT_TRUE(r.c.calibration().valid);TEST_ASSERT_EQUAL_INT32(2000,r.c.zero().pos[0]);
    TEST_ASSERT_EQUAL_INT32(2066,r.c.calibration().goal[0]);
}

void stop_or_heartbeat_loss_interrupts_profile_ramp() {
    for(int variant=0;variant<2;variant++) {
        ControlRig r(&initialProfileFixture);r.start();
        for(int n=0;n<200 && r.c.snapshot().goal[0]<2005;n++)r.tick();
        TEST_ASSERT_EQUAL_INT(int(State::CALIBRATING),int(r.c.snapshot().state));
        if(variant==0)r.tick("STOP,10");
        for(int n=0;n<120;n++)r.tick(nullptr,variant==0);
        TEST_ASSERT_EQUAL_INT(int(State::HOLD),int(r.c.snapshot().state));
        TEST_ASSERT_EQUAL_UINT32(0,r.c.snapshot().session);TEST_ASSERT_FALSE(r.c.calibration().valid);
        const auto goal=r.c.snapshot().goal[0];for(int n=0;n<20;n++)r.tick(nullptr,false);
        TEST_ASSERT_EQUAL_INT32(goal,r.c.snapshot().goal[0]);
    }
}

void measured_multi_yaw_reference_is_reachable_and_still_uses_current_load() {
    Rig r;r.begin(&benchStartupProfile);auto s=r.next();
    TEST_ASSERT_EQUAL_INT(int(Fault::NONE),int(s.fault));TEST_ASSERT_TRUE(s.write);
    const int32_t expected[4]={2131,2120,2060,2082};
    TEST_ASSERT_EQUAL_INT32_ARRAY(expected,s.goal,4);
    TEST_ASSERT_FALSE(s.complete);TEST_ASSERT_FALSE(r.c.result().valid);
    for(int i=0;i<4;i++){r.f.pos[i]=s.goal[i]-6;r.f.abs_load[i]=60;}
    s=r.next();TEST_ASSERT_TRUE(s.complete);
    for(int i=0;i<4;i++) {
        TEST_ASSERT_FLOAT_WITHIN(.00001f,(expected[i]-2000)/countsPerMm(r.p),r.c.result().c0_mm[i]);
        TEST_ASSERT_EQUAL_INT32(6,r.c.result().error[i]);
        TEST_ASSERT_FLOAT_WITHIN(.001f,60,r.c.result().load[i]);
    }
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(profile_takes_up_all_slack_cables_then_records_actual_result);
    RUN_TEST(profile_does_not_tighten_in_band_or_high_load_axes);
    RUN_TEST(geometry_or_load_band_change_disables_saved_hint);
    RUN_TEST(profile_does_not_add_again_to_an_existing_compensation);
    RUN_TEST(profile_outside_count_or_pose_limits_falls_back_to_small_search);
    RUN_TEST(profile_still_requires_stationary_load_and_continuous_dwell);
    RUN_TEST(controller_uses_profile_with_existing_homing_and_real_calibration);
    RUN_TEST(stop_or_heartbeat_loss_interrupts_profile_ramp);
    RUN_TEST(measured_multi_yaw_reference_is_reachable_and_still_uses_current_load);
    return UNITY_END();
}
