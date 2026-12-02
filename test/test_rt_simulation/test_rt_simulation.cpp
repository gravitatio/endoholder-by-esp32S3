#include <unity.h>
#include <cmath>
#include <algorithm>
#include "rt/controller.h"
#include "rt/model.h"
using namespace rt;
void setUp() {} void tearDown() {}
struct Plant {
    Controller c;TickInput in;TickOutput out;float p[4]={2000,2000,2000,2000},goal[4]={2000,2000,2000,2000};
    uint32_t seq=100; bool echo=true;
    void step(const char* line=nullptr,bool target=false,Pose q={}) {
        in.now_us+=10000;in.feedback.fresh_mask=15;
        for(int i=0;i<4;i++) {
            // First-order actuator lag, half-count deadband, finite drive rate.
            float delta=std::clamp((goal[i]-p[i])*.35f,-10.f,10.f);if(std::abs(goal[i]-p[i])<.5f) delta=0;
            p[i]+=delta;in.feedback.pos[i]=int32_t(std::lround(p[i]));
            in.feedback.speed[i]=int16_t(std::lround(delta*100));in.feedback.abs_load[i]=60;
            in.feedback.voltage[i]=120;in.feedback.temp[i]=25;in.feedback.sample_us[i]=in.now_us;
        }
        if(c.snapshot().session)c.heartbeat(c.snapshot().session,in.now_us);
        in.has_target=target; if(target)in.target={++seq,c.snapshot().session,in.now_us,250,q};
        Command cmd;if(line){TEST_ASSERT_NULL(parseCommand(line,cmd));out=c.tick(in,&cmd);}else out=c.tick(in);
        if(out.write) for(int i=0;i<4;i++)goal[i]=out.goal[i];
    }
    void ready(){for(int i=0;i<12;i++)step();step("ZERO,1");step("START,2");for(int i=0;i<100;i++)step();TEST_ASSERT_EQUAL(int(State::RUN),int(c.snapshot().state));}
};
void simulated_circle_reverse_stop() {
    Plant r;r.ready();Pose last{};float maxSpeed=0;
    for(int n=0;n<2000;n++) {
        float angle=n*.004f;Pose q={3*std::cos(angle),3*std::sin(angle),5*std::sin(angle)};
        r.step(nullptr,n%5==0,q);const auto& s=r.c.snapshot();
        TEST_ASSERT_NOT_EQUAL(int(State::FAULT),int(s.state));
        TEST_ASSERT_EQUAL(int(State::RUN),int(s.state));
        maxSpeed=std::max(maxSpeed,std::hypot(s.q_ref.x_mm-last.x_mm,s.q_ref.y_mm-last.y_mm)/.01f);
        TEST_ASSERT_LESS_OR_EQUAL_FLOAT(r.c.params().vmax_xy+.02f,maxSpeed);last=s.q_ref;
    }
    r.step("STOP,3000");for(int i=0;i<150;i++)r.step();
    TEST_ASSERT_EQUAL(int(State::HOLD),int(r.c.snapshot().state));TEST_ASSERT_EQUAL(0,r.c.snapshot().session);
}
void repeated_start_without_compounding(){Plant r;r.ready();for(int k=0;k<10;k++){r.step("STOP,10");r.step("START,11");for(int i=0;i<100;i++)r.step();TEST_ASSERT_EQUAL(int(State::RUN),int(r.c.snapshot().state));TEST_ASSERT_EQUAL(2000,r.c.zero().pos[0]);TEST_ASSERT_EQUAL(2000,r.c.calibration().goal[0]);}}
int main(){UNITY_BEGIN();RUN_TEST(simulated_circle_reverse_stop);RUN_TEST(repeated_start_without_compounding);return UNITY_END();}
