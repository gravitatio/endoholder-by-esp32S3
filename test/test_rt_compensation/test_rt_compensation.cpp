#include <unity.h>
#include "rt/compensation.h"
using namespace rt;
void setUp() {}
void tearDown() {}

struct Monitor {
    Params p;
    Compensation m;
    Feedback f;
    uint64_t now=0;
    Monitor() {
        p.load_high=100;p.recover_low=55;p.recover_high=65;
        CalibrationData c;
        c.valid=true;
        c.c0_mm[0]=1; c.c0_mm[1]=-1; c.c0_mm[2]=1; c.c0_mm[3]=0;
        m.reset(c);
        f.fresh_mask=15;
        for(auto& load:f.abs_load) load=60;
        p.filter_tau_ms=0;
    }
    void sample(unsigned ms=10) {
        now+=uint64_t(ms)*1000;
        for(int i=0;i<4;i++) if(f.fresh_mask&(1<<i)) f.sample_us[i]=now;
        m.observe(now,f,p);
    }
    void dwell(int count, unsigned ms=10) { for(int i=0;i<count;++i) sample(ms); }
};

void formula_uses_signed_length_and_only_positive_ratio() {
    Monitor r;
    float ratio=0;
    TEST_ASSERT_TRUE(lengthRatio(60,50,0,ratio));
    TEST_ASSERT_FLOAT_WITHIN(.0001f,1.2f,ratio);
    TEST_ASSERT_FALSE(lengthRatio(-1,50,0,ratio));
    const float ratios[4]={1.2f,1.1f,1,1};
    float mm[4];
    r.m.values(mm,ratios);
    TEST_ASSERT_FLOAT_WITHIN(.0001f,1.2f,mm[0]);
    TEST_ASSERT_FLOAT_WITHIN(.0001f,-1.1f,mm[1]);
}

void hysteresis_dwell_and_reversal() {
    Monitor r;
    r.f.abs_load[0]=19;
    r.dwell(20);
    TEST_ASSERT_EQUAL_INT((int)LearnState::MONITOR,(int)r.m.states()[0]);
    r.sample();
    TEST_ASSERT_EQUAL_INT((int)LearnState::TIGHTEN,(int)r.m.states()[0]);
    r.f.abs_load[0]=25;r.sample();
    TEST_ASSERT_EQUAL_INT((int)LearnState::TIGHTEN,(int)r.m.states()[0]);
    r.f.abs_load[0]=70;r.sample();
    TEST_ASSERT_EQUAL_INT((int)LearnState::RELEASE,(int)r.m.states()[0]);
    r.f.abs_load[0]=54;r.sample();
    TEST_ASSERT_EQUAL_INT((int)LearnState::TIGHTEN,(int)r.m.states()[0]);
    r.f.abs_load[0]=60;r.sample();
    TEST_ASSERT_EQUAL_INT((int)LearnState::MONITOR,(int)r.m.states()[0]);
}

void learning_is_signed_bounded_and_transactional() {
    Monitor r;
    r.f.abs_load[0]=r.f.abs_load[1]=110;
    r.dwell(22);
    TEST_ASSERT_EQUAL_UINT8(3,r.m.highMask());
    auto frozen=r.m.propose(.05f,false,r.p);
    TEST_ASSERT_EQUAL_FLOAT(1.f,frozen.alpha[0]);
    auto next=r.m.propose(.05f,true,r.p);
    TEST_ASSERT_EQUAL_FLOAT(1.f,r.m.alpha()[0]);
    TEST_ASSERT_FLOAT_WITHIN(.0001f,.995f,next.alpha[0]);
    TEST_ASSERT_FLOAT_WITHIN(.0001f,1.005f,next.alpha[1]);
    r.f.abs_load[1]=60;
    for(int i=0;i<220;i++) {
        r.dwell(5);
        next=r.m.propose(.05f,true,r.p);
        TEST_ASSERT_EQUAL_INT((int)Fault::NONE,(int)next.fault);
        r.m.commit(next);
    }
    TEST_ASSERT_LESS_THAN_FLOAT(0.f,r.m.alpha()[0]);
}

void stale_feedback_excludes_confirmation_and_no_seed_requests_recalibration() {
    Monitor r; r.f.abs_load[3]=15;
    r.dwell(14);
    r.f.fresh_mask=7;
    r.dwell(20);
    r.f.fresh_mask=15;
    r.dwell(10);
    TEST_ASSERT_EQUAL_INT((int)LearnState::MONITOR,(int)r.m.states()[3]);
    r.dwell(12);
    auto next=r.m.propose(.05f,true,r.p);
    TEST_ASSERT_EQUAL_INT((int)Fault::RECALIBRATE,(int)next.fault);
    TEST_ASSERT_EQUAL_UINT8(3,next.axis);
}

void sample_rate_invariance_and_limit() {
    Monitor a,b;
    a.f.abs_load[0]=b.f.abs_load[0]=10;
    a.dwell(21); b.dwell(11,20);
    for(int i=0;i<100;i++) {
        a.sample(10);
        a.m.commit(a.m.propose(.01f,true,a.p));
        if(i%2==0) {
            b.sample(20);
            b.m.commit(b.m.propose(.02f,true,b.p));
        }
    }
    TEST_ASSERT_FLOAT_WITHIN(.0001f,a.m.alpha()[0],b.m.alpha()[0]);
    a.p.alpha_max=a.m.alpha()[0];
    TEST_ASSERT_EQUAL_INT((int)Fault::COMP_LIMIT,(int)a.m.propose(.05f,true,a.p).fault);
}

void bench_seed_can_use_more_headroom_while_both_limits_remain_active() {
    const float seeds[]={40.f,120.f};
    for (float seed_counts : seeds) {
        Monitor r;
        r.p=Params{};
        const float k=4096.f/(6.28318530718f*r.p.winch_radius);
        CalibrationData cal;
        cal.valid=true;
        cal.c0_mm[2]=seed_counts/k;
        r.m.reset(cal);
        r.f.abs_load[2]=10;
        r.dwell(50);
        CompCandidate next;
        for(int i=0;i<1000;++i) {
            r.dwell(5);
            next=r.m.propose(.05f,true,r.p);
            if(next.fault!=Fault::NONE) break;
            r.m.commit(next);
        }
        TEST_ASSERT_EQUAL_INT((int)Fault::COMP_LIMIT,(int)next.fault);
        TEST_ASSERT_EQUAL_UINT8(2,next.axis);
        // The logged 40-count seed can reach 4x; a larger seed hits 350 first.
        const float expected=seed_counts==40.f ? 160.f : 350.f;
        float mm[4];r.m.values(mm);
        TEST_ASSERT_FLOAT_WITHIN(.001f,expected,mm[2]*k);
        TEST_ASSERT_LESS_OR_EQUAL_FLOAT(4.00001f,r.m.alpha()[2]);
        TEST_ASSERT_LESS_OR_EQUAL_FLOAT(350.001f,mm[2]*k);
    }
}

void routine_release_at_160_does_not_trigger_high_pause() {
    Monitor r;
    r.p=Params{};
    r.f.abs_load[0]=160;
    r.dwell(100);
    TEST_ASSERT_EQUAL_INT((int)LearnState::RELEASE,(int)r.m.states()[0]);
    TEST_ASSERT_EQUAL_UINT8(0,r.m.highMask());
    r.f.abs_load[0]=201;
    r.dwell(100);
    TEST_ASSERT_EQUAL_INT((int)LearnState::RELEASE,(int)r.m.states()[0]);
    TEST_ASSERT_EQUAL_UINT8(1,r.m.highMask());
    r.f.abs_load[0]=60;
    r.dwell(100);
    TEST_ASSERT_EQUAL_INT((int)LearnState::MONITOR,(int)r.m.states()[0]);
}

void runtime_band_is_tighter_than_calibration_and_separate_from_high_pause() {
    Monitor r;r.p=Params{};r.p.filter_tau_ms=0;
    r.f.abs_load[0]=45;
    r.dwell(20);
    TEST_ASSERT_EQUAL_INT((int)LearnState::MONITOR,(int)r.m.states()[0]);
    r.sample();
    TEST_ASSERT_EQUAL_INT((int)LearnState::TIGHTEN,(int)r.m.states()[0]);
    r.f.abs_load[0]=54;r.sample();
    TEST_ASSERT_EQUAL_INT((int)LearnState::TIGHTEN,(int)r.m.states()[0]);
    r.f.abs_load[0]=55;r.sample();
    TEST_ASSERT_EQUAL_INT((int)LearnState::MONITOR,(int)r.m.states()[0]);
    r.f.abs_load[0]=75;r.dwell(21);
    TEST_ASSERT_EQUAL_INT((int)LearnState::RELEASE,(int)r.m.states()[0]);
    TEST_ASSERT_EQUAL_UINT8(0,r.m.highMask());
    r.f.abs_load[0]=66;r.sample();
    TEST_ASSERT_EQUAL_INT((int)LearnState::RELEASE,(int)r.m.states()[0]);
    r.f.abs_load[0]=65;r.sample();
    TEST_ASSERT_EQUAL_INT((int)LearnState::MONITOR,(int)r.m.states()[0]);
    r.f.abs_load[0]=200;r.dwell(30);
    TEST_ASSERT_EQUAL_UINT8(0,r.m.highMask());
    r.f.abs_load[0]=201;r.dwell(20);
    TEST_ASSERT_EQUAL_UINT8(0,r.m.highMask());
    r.sample();TEST_ASSERT_EQUAL_UINT8(1,r.m.highMask());
    r.f.fresh_mask=14;r.dwell(10);
    TEST_ASSERT_EQUAL_UINT8(0,r.m.highMask());
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(formula_uses_signed_length_and_only_positive_ratio);
    RUN_TEST(hysteresis_dwell_and_reversal);
    RUN_TEST(learning_is_signed_bounded_and_transactional);
    RUN_TEST(stale_feedback_excludes_confirmation_and_no_seed_requests_recalibration);
    RUN_TEST(sample_rate_invariance_and_limit);
    RUN_TEST(bench_seed_can_use_more_headroom_while_both_limits_remain_active);
    RUN_TEST(routine_release_at_160_does_not_trigger_high_pause);
    RUN_TEST(runtime_band_is_tighter_than_calibration_and_separate_from_high_pause);
    return UNITY_END();
}
