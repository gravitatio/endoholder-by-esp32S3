#include <unity.h>
#include <initializer_list>
#include "rt/safety.h"
#include "rt/schedule.h"
using namespace rt;
void setUp() {} void tearDown() {}
Feedback sample(uint64_t t) { Feedback f;f.fresh_mask=15; for(int i=0;i<4;i++){f.sample_us[i]=t;f.voltage[i]=120;f.temp[i]=25;}return f; }
void overload_uses_elapsed_time() {
    Safety s;Params p;int32_t g[4]={};CalibrationData c;
    for(uint64_t now:{1000u,31000u}) {
        auto f=sample(now);f.abs_load[1]=549;
        TEST_ASSERT_EQUAL(int(Fault::NONE),int(s.check(f,now,p,true,g,c)));
    }
    for(uint64_t now:{41000u,70000u,71000u}) {
        auto f=sample(now);f.abs_load[1]=550;
        TEST_ASSERT_EQUAL(int(now<71000?Fault::NONE:Fault::HARD_LOAD),int(s.check(f,now,p,true,g,c)));
    }
    Safety instant;auto f=sample(1000);f.abs_load[1]=599;
    TEST_ASSERT_EQUAL(int(Fault::NONE),int(instant.check(f,1000,p,true,g,c)));
    f=sample(2000);f.abs_load[1]=600;
    TEST_ASSERT_EQUAL(int(Fault::HARD_LOAD),int(instant.check(f,2000,p,true,g,c)));
}
void stale_never_new() { Params p;auto f=sample(1000); TEST_ASSERT_TRUE(fresh(f,1000,p));f.fresh_mask=7; TEST_ASSERT_FALSE(fresh(f,2000,p)); }
void scheduler_skips_missed_slots() { Schedule s;s.reset(0,100);TEST_ASSERT_TRUE(s.begin(10000));s.finish(1000); TEST_ASSERT_FALSE(s.begin(45000)); TEST_ASSERT_EQUAL(50000,s.next());s.finish(11000);s.begin(60000);s.finish(11000);s.begin(80000);s.finish(11000);TEST_ASSERT_TRUE(s.failed()); }
void latest_target_wins_without_old_replay() { TargetMailbox m;Target t; t.session=1;for(int i=0;i<1000;i++){t.seq=i;TEST_ASSERT_TRUE(m.put(t));}t.seq=3;TEST_ASSERT_FALSE(m.put(t));TEST_ASSERT_TRUE(m.take(t));TEST_ASSERT_EQUAL(999,t.seq);TEST_ASSERT_EQUAL(999,m.superseded());TEST_ASSERT_FALSE(m.take(t)); }
int main(){UNITY_BEGIN();RUN_TEST(overload_uses_elapsed_time);RUN_TEST(stale_never_new);RUN_TEST(scheduler_skips_missed_slots);RUN_TEST(latest_target_wins_without_old_replay);return UNITY_END();}
