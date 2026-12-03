#include <unity.h>
#include <cstring>
#include <initializer_list>
#include "rt/params_store.h"
using namespace rt;
void setUp(){} void tearDown(){}
static Params defaults(){Params p;p.recovery_timeout_ms=55000;return p;}
void transactional_updates(){
    Params p=defaults(),q;
    ParamContext context;
    bool invalid=false;
    TEST_ASSERT_NULL(validateParams(p));
    TEST_ASSERT_EQUAL_STRING("INVALID_CONFIG",updateParams(p,0,"vmax_xy=6,load_low=120,load_high=100",context,q,invalid));
    TEST_ASSERT_EQUAL_FLOAT(p.vmax_xy,q.vmax_xy);
    TEST_ASSERT_NULL(updateParams(p,0,"vmax_xy=6,telemetry_hz=20",context,q,invalid));
    TEST_ASSERT_EQUAL_UINT32(1,q.revision);
    TEST_ASSERT_EQUAL_STRING("INVALID_CONFIG",updateParams(q,0,"vmax_xy=5",context,p,invalid));
    TEST_ASSERT_EQUAL_STRING("INVALID_CONFIG",updateParams(q,1,"mechanical_min=1/2/3/4",context,p,invalid));
    TEST_ASSERT_EQUAL_STRING("INVALID_CONFIG",updateParams(q,1,"vmax_xy=6,vmax_xy=8",context,p,invalid));
}
void stopped_parameters_and_recovery(){
    Params p=defaults(),q; ParamContext ctx; bool invalid=false;
    ctx.state=State::RUN;
    TEST_ASSERT_EQUAL_STRING("NOT_RUNNING",updateParams(p,0,"control_hz=50",ctx,q,invalid));
    ctx.state=State::HOLD;
    Pose a{8,0,0}; ctx.current=&a;
    TEST_ASSERT_EQUAL_STRING("CURRENT_POSE_OUTSIDE",updateParams(p,0,"run_radius_mm=6",ctx,q,invalid));
    TEST_ASSERT_NULL(updateParams(p,0,"length_sign=1/-1/-1/-1,Lfixed=1/2/3/4",ctx,q,invalid));
    TEST_ASSERT_TRUE(invalid);
    TEST_ASSERT_EQUAL_STRING("INVALID_CONFIG",updateParams(p,0,"recovery_timeout_ms=45000",ctx,q,invalid));
    float c[4]={1,100,100,100};ctx.comp_counts=c;
    TEST_ASSERT_EQUAL_STRING("INVALID_CONFIG",updateParams(p,0,"comp_step_frac=0.1",ctx,q,invalid));
    c[0]=0;
    TEST_ASSERT_NULL(updateParams(p,0,"comp_step_frac=0.1",ctx,q,invalid));
}
struct FakeStore:ParamStorage {
    uint8_t bytes[3][1024]={};size_t lens[3]={};int fail=-1;
    size_t read(uint8_t k,void* out,size_t n) override{
        if(lens[k]>n) return 0; std::memcpy(out,bytes[k],lens[k]);return lens[k];
    }
    bool write(uint8_t k,const void* src,size_t n) override{
        if(k==fail || n>sizeof(bytes[k]))return false;
        std::memcpy(bytes[k],src,n);lens[k]=n;return true;
    }
};
void persistent_record_recovers_after_interrupted_save(){
    FakeStore s;
    Params p=defaults(),q;
    TEST_ASSERT_FALSE(loadParams(s,q));
    p.revision=41;TEST_ASSERT_TRUE(saveParams(s,p));
    p.revision=42;p.vmax_xy=8;
    s.fail=2;TEST_ASSERT_FALSE(saveParams(s,p));
    TEST_ASSERT_TRUE(loadParams(s,q));TEST_ASSERT_EQUAL_UINT32(41,q.revision);
    s.fail=-1;TEST_ASSERT_TRUE(saveParams(s,p));
    TEST_ASSERT_TRUE(loadParams(s,q));TEST_ASSERT_EQUAL_UINT32(42,q.revision);
    TEST_ASSERT_EQUAL_FLOAT(8,q.vmax_xy);
    s.bytes[0][0]^=1;s.bytes[1][0]^=1;
    TEST_ASSERT_FALSE(loadParams(s,q));TEST_ASSERT_EQUAL_UINT32(0,q.revision);
}
void saved_old_defaults_require_explicit_geometry_and_load_update(){
    FakeStore store;Params old;
    old.revision=41;old.model_L=89;old.alpha_max=4;
    old.load_high=200;old.hard_load=220;old.instant_load=300;
    TEST_ASSERT_TRUE(saveParams(store,old));
    Params loaded;TEST_ASSERT_TRUE(loadParams(store,loaded));
    TEST_ASSERT_EQUAL_FLOAT(89,loaded.model_L);TEST_ASSERT_EQUAL_FLOAT(4,loaded.alpha_max);
    TEST_ASSERT_EQUAL_FLOAT(200,loaded.load_high);TEST_ASSERT_EQUAL_FLOAT(220,loaded.hard_load);
    TEST_ASSERT_EQUAL_FLOAT(300,loaded.instant_load);
    ParamContext context;context.state=State::HOLD;Params changed;bool invalid=false;
    const char* values="model_L=117,alpha_max=6,load_high=500,hard_load=550,instant_load=600";
    TEST_ASSERT_NULL(updateParams(loaded,41,values,context,changed,invalid));
    TEST_ASSERT_TRUE(invalid);TEST_ASSERT_EQUAL_UINT32(42,changed.revision);
    TEST_ASSERT_EQUAL_FLOAT(117,changed.model_L);TEST_ASSERT_EQUAL_FLOAT(6,changed.alpha_max);
    TEST_ASSERT_EQUAL_FLOAT(500,changed.load_high);TEST_ASSERT_EQUAL_FLOAT(550,changed.hard_load);
    TEST_ASSERT_EQUAL_FLOAT(600,changed.instant_load);
    TEST_ASSERT_TRUE(saveParams(store,changed));TEST_ASSERT_TRUE(loadParams(store,loaded));
    char expected[160],actual[160];
    for(size_t i=0;i<paramCount();++i){formatParam(changed,i,expected,sizeof(expected));formatParam(loaded,i,actual,sizeof(actual));TEST_ASSERT_EQUAL_STRING(expected,actual);}
}
void calibration_limits_can_be_tuned_while_stopped(){
    Params p,q;ParamContext ctx;bool invalid=false;
    const char* values="calibration_xy_mm=3,calibration_yaw_deg=8,calibration_settle_ms=300";
    TEST_ASSERT_NULL(updateParams(p,0,values,ctx,q,invalid));
    TEST_ASSERT_FALSE(invalid);
    FakeStore store;TEST_ASSERT_TRUE(saveParams(store,q));Params restored;
    TEST_ASSERT_TRUE(loadParams(store,restored));
    char a[160],b[160];
    for(size_t i=0;i<paramCount();++i){TEST_ASSERT_TRUE(formatParam(q,i,a,sizeof(a)));TEST_ASSERT_TRUE(formatParam(restored,i,b,sizeof(b)));TEST_ASSERT_EQUAL_STRING(a,b);}
    ctx.state=State::RUN;
    TEST_ASSERT_EQUAL_STRING("NOT_RUNNING",updateParams(p,0,values,ctx,q,invalid));
    ctx.state=State::HOLD;
    TEST_ASSERT_EQUAL_STRING("INVALID_CONFIG",updateParams(p,0,"calibration_xy_mm=0",ctx,q,invalid));
    TEST_ASSERT_EQUAL_STRING("INVALID_CONFIG",updateParams(p,0,"calibration_yaw_deg=46",ctx,q,invalid));
    TEST_ASSERT_EQUAL_STRING("INVALID_CONFIG",updateParams(p,0,"calibration_settle_ms=0",ctx,q,invalid));
}
void legacy_saved_parameters_keep_values_and_gain_calibration_defaults(){
    for(uint32_t schema:{1u,2u,3u}) for(float target:{60.f,95.f}) {
        FakeStore s;Params old=defaults();old.revision=17;old.model_R=70;
        old.load_high=100;old.recover_low=55;old.recover_high=65;
        old.load_target=target;
        if(target==95) {old.recover_low=90;old.recover_high=97;}
        old.tension_low=target-1;old.tension_high=target+1;
        old.tension_recover_low=target-.5f;old.tension_recover_high=target+.5f;
        old.calibration_xy_mm=2;old.calibration_yaw_deg=3;old.calibration_settle_ms=400;
        old.calibration_wait_ms=3000;old.calibration_speed_limit=150;old.calibration_pos_counts=8;
        TEST_ASSERT_TRUE(saveParams(s,old));
        const uint8_t slot=s.bytes[2][0];
        uint32_t words[80];std::memcpy(words,s.bytes[slot],s.lens[slot]);
        const size_t n=s.lens[slot]/4-(schema==1?10:schema==2?7:4);words[1]=schema;words[2]=uint32_t(n);
        uint32_t crc=0xffffffffu;const auto* bytes=reinterpret_cast<const uint8_t*>(words);
        for(size_t j=0;j<(n-1)*4;++j){crc^=bytes[j];for(int b=0;b<8;++b)crc=(crc>>1)^((crc&1)?0xedb88320u:0);}
        words[n-1]=~crc;s.write(slot,words,n*4);
        Params restored;TEST_ASSERT_TRUE(loadParams(s,restored));
        TEST_ASSERT_EQUAL_UINT32(17,restored.revision);TEST_ASSERT_EQUAL_FLOAT(70,restored.model_R);
        TEST_ASSERT_EQUAL_UINT32(100,restored.load_high);TEST_ASSERT_EQUAL_FLOAT(old.recover_low,restored.recover_low);
        TEST_ASSERT_EQUAL_FLOAT(old.recover_high,restored.recover_high);
        TEST_ASSERT_EQUAL_FLOAT(target,restored.load_target);
        TEST_ASSERT_EQUAL_FLOAT(schema==1?5:2,restored.calibration_xy_mm);
        TEST_ASSERT_EQUAL_FLOAT(schema==1?10:3,restored.calibration_yaw_deg);
        TEST_ASSERT_EQUAL_UINT32(schema==1?250:400,restored.calibration_settle_ms);
        TEST_ASSERT_EQUAL_UINT32(schema<3?2000:3000,restored.calibration_wait_ms);
        TEST_ASSERT_EQUAL_UINT32(schema<3?100:150,restored.calibration_speed_limit);
        TEST_ASSERT_EQUAL_UINT32(schema<3?4:8,restored.calibration_pos_counts);
        const float half=target==60?10.f:2.5f;
        TEST_ASSERT_EQUAL_FLOAT(target-half,restored.tension_low);
        TEST_ASSERT_EQUAL_FLOAT(target+half,restored.tension_high);
        TEST_ASSERT_EQUAL_FLOAT(target-half*.5f,restored.tension_recover_low);
        TEST_ASSERT_EQUAL_FLOAT(target+half*.5f,restored.tension_recover_high);
        TEST_ASSERT_TRUE(saveParams(s,restored));Params roundtrip;TEST_ASSERT_TRUE(loadParams(s,roundtrip));
        TEST_ASSERT_EQUAL_UINT32(17,roundtrip.revision);TEST_ASSERT_EQUAL_FLOAT(70,roundtrip.model_R);
    }
}
void settling_budget_and_thresholds_are_stopped_parameters(){
    Params p,q;ParamContext ctx;bool invalid=false;
    const char* values="calibration_wait_ms=3000,calibration_speed_limit=150,calibration_pos_counts=8";
    TEST_ASSERT_NULL(updateParams(p,0,values,ctx,q,invalid));
    TEST_ASSERT_FALSE(invalid);FakeStore store;TEST_ASSERT_TRUE(saveParams(store,q));
    Params restored;TEST_ASSERT_TRUE(loadParams(store,restored));
    char a[160],b[160];for(size_t i=0;i<paramCount();++i){formatParam(q,i,a,sizeof(a));formatParam(restored,i,b,sizeof(b));TEST_ASSERT_EQUAL_STRING(a,b);}
    ctx.state=State::RUN;
    TEST_ASSERT_EQUAL_STRING("NOT_RUNNING",updateParams(p,0,values,ctx,q,invalid));
    ctx.state=State::HOLD;
    for(const char* bad:{"calibration_wait_ms=200","calibration_wait_ms=10001","calibration_wait_ms=300,calibration_settle_ms=400","calibration_wait_ms=300,settle_ms=400","calibration_speed_limit=1001","calibration_pos_counts=0","calibration_pos_counts=101"})
        TEST_ASSERT_EQUAL_STRING("INVALID_CONFIG",updateParams(p,0,bad,ctx,q,invalid));
}
void runtime_band_updates_do_not_change_calibration_or_pause_limits(){
    Params p,q;ParamContext ctx;ctx.state=State::RUN;bool invalid=false;
    TEST_ASSERT_NULL(updateParams(p,0,"tension_low=48,tension_high=72,tension_recover_low=54,tension_recover_high=66",ctx,q,invalid));
    TEST_ASSERT_FALSE(invalid);TEST_ASSERT_EQUAL_FLOAT(40,q.recover_low);
    TEST_ASSERT_EQUAL_FLOAT(80,q.recover_high);TEST_ASSERT_EQUAL_FLOAT(500,q.load_high);
    FakeStore s;TEST_ASSERT_TRUE(saveParams(s,q));Params back;TEST_ASSERT_TRUE(loadParams(s,back));
    TEST_ASSERT_EQUAL_FLOAT(48,back.tension_low);TEST_ASSERT_EQUAL_FLOAT(66,back.tension_recover_high);
    for(const char* bad:{"tension_low=-1","tension_low=55","tension_recover_low=61",
                        "tension_recover_high=59","tension_high=65","tension_high=501"})
        TEST_ASSERT_EQUAL_STRING("INVALID_CONFIG",updateParams(p,0,bad,ctx,q,invalid));
}
int main(){UNITY_BEGIN();RUN_TEST(saved_old_defaults_require_explicit_geometry_and_load_update);RUN_TEST(runtime_band_updates_do_not_change_calibration_or_pause_limits);RUN_TEST(settling_budget_and_thresholds_are_stopped_parameters);RUN_TEST(legacy_saved_parameters_keep_values_and_gain_calibration_defaults);RUN_TEST(transactional_updates);RUN_TEST(stopped_parameters_and_recovery);RUN_TEST(persistent_record_recovers_after_interrupted_save);RUN_TEST(calibration_limits_can_be_tuned_while_stopped);return UNITY_END();}
