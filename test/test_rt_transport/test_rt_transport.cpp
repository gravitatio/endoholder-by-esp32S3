#include <unity.h>
#include <cstring>
#include "rt/telemetry.h"
using namespace rt;
void setUp() {} void tearDown() {}
void telemetry_keeps_invalid_values_explicit() {
    Snapshot s; s.sample_id=17; char line[1025];
    TEST_ASSERT_TRUE(stateLine(s,line,sizeof(line)));
    TEST_ASSERT_EQUAL_PTR(line,std::strstr(line,"STATE,17,"));
    TEST_ASSERT_NOT_NULL(std::strstr(line,"q_est=?"));
    TEST_ASSERT_NOT_NULL(std::strstr(line,"target_age_ms=?"));
}
void cable_matches_sample_and_signed_values() {
    Snapshot s; s.sample_id=17; s.feedback.signed_load[1]=-60;
    char line[1025]; TEST_ASSERT_TRUE(cableLine(s,line,sizeof(line)));
    TEST_ASSERT_EQUAL_PTR(line,std::strstr(line,"CABLE,17,"));
    TEST_ASSERT_NOT_NULL(std::strstr(line,"signed_load=0/-60/0/0"));
    TEST_ASSERT_NOT_NULL(std::strstr(line,"freeze_reason="));
    TEST_ASSERT_FALSE(cableLine(s,line,64));
}
void cal_axis_is_one_based_and_seq_is_request() {
    CalibrationData c;c.valid=true;c.revision=13;c.goal[1]=2072;c.c0_mm[1]=1;
    char line[256]; TEST_ASSERT_TRUE(calLine(81,c,1,line,sizeof(line)));
    TEST_ASSERT_EQUAL_PTR(line,std::strstr(line,"CAL,81,rev=13,axis=2,"));
    TEST_ASSERT_NOT_NULL(std::strstr(line,"g_cal=2072"));
}
void bounded_worst_case_telemetry(){
    Snapshot s;s.sample_id=UINT32_MAX;s.time_us=UINT64_MAX;s.session=s.boot=UINT32_MAX;
    s.timing={UINT32_MAX,UINT32_MAX,UINT32_MAX,UINT32_MAX,UINT32_MAX,UINT32_MAX,UINT32_MAX,UINT32_MAX,UINT32_MAX};
    s.event_drop=s.telemetry_drop=s.superseded=UINT32_MAX;
    for(int i=0;i<4;i++){s.feedback.pos[i]=s.goal[i]=-30719;s.feedback.speed[i]=-32767;s.feedback.signed_load[i]=-1023;s.filtered[i]=1023;s.alpha[i]=-1.5;s.comp_mm[i]=-4.8;s.feedback.sample_us[i]=1;}
    char line[1025];TEST_ASSERT_TRUE(cableLine(s,line,sizeof(line)));TEST_ASSERT_TRUE(stateLine(s,line,sizeof(line)));
}
int main(){UNITY_BEGIN();RUN_TEST(telemetry_keeps_invalid_values_explicit);RUN_TEST(cable_matches_sample_and_signed_values);RUN_TEST(cal_axis_is_one_based_and_seq_is_request);RUN_TEST(bounded_worst_case_telemetry);return UNITY_END();}
