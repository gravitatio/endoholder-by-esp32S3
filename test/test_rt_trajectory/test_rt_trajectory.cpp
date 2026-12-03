#include <unity.h>
#include <algorithm>
#include <cmath>
#include "rt/model.h"
#include "rt/trajectory.h"
#include "device_math.h"

using namespace rt;
void setUp() {}
void tearDown() {}
static float comp[4]={};
static Zero makeZero(const Params& p,int count=2000) {
    Zero zero;
    zero.valid=geometry(p).inverse(0,0,zero.length);
    std::fill_n(zero.pos,4,count);
    return zero;
}
static Trajectory start(const Params& p,const Zero& z,Pose q) {
    float counts[4];
    TEST_ASSERT_TRUE(goalCounts(p,z,q,comp,counts));
    Trajectory t;
    t.reset(q,counts);
    return t;
}
void straight_line_and_absolute_midpoint() {
    Params p;
    // Keep the original sampling distance for the near-midpoint assertion.
    p.vmax_xy=5; p.vmax_yaw=10;
    p.run_radius_mm=30;
    auto z=makeZero(p);
    auto t=start(p,z,{-20,0,-12});
    bool crossed=false;
    for(int tick=0;tick<1500;++tick) {
        TEST_ASSERT_TRUE(t.step({20,0,12},p,z,comp,.01f));
        auto q=t.pose();
        TEST_ASSERT_FLOAT_WITHIN(.001f,.6f*q.x_mm,q.yaw_deg);
        if (!crossed && q.x_mm>=0) {
            float exact[4];
            TEST_ASSERT_TRUE(goalCounts(p,z,q,comp,exact));
            for(int i=0;i<4;i++) TEST_ASSERT_FLOAT_WITHIN(.01f, exact[i], t.goals()[i]);
            TEST_ASSERT_FLOAT_WITHIN(5,2000,t.goals()[0]);
            crossed=true;
        }
    }
    TEST_ASSERT_TRUE(crossed);
    TEST_ASSERT_FLOAT_WITHIN(.002f,20,t.pose().x_mm);
    TEST_ASSERT_TRUE(t.atRest());
}
void rapid_retarget_and_stop_preserve_bounds() {
    Params p;
    p.vmax_count=100; p.amax_count=300;
    auto z=makeZero(p);
    auto t=start(p,z,{});
    uint32_t random=5539;
    Pose target{8,0,9};
    constexpr float dt=.01f;
    bool moved=false;
    for(int tick=0;tick<1200;tick++) {
        if (tick%49==0 && tick>0) {
            random=1664525u*random+1013904223u;
            float theta=(random%6283)/1000.f;
            target={8*std::cos(theta),8*std::sin(theta),float(int(random%41)-20)};
        }
        bool stop=tick>=1100;
        Pose oldV=t.velocity();
        float oldRate[4]; std::copy_n(t.rates(),4,oldRate);
        TEST_ASSERT_TRUE(t.step(target,p,z,comp,dt,stop));
        auto v=t.velocity();
        TEST_ASSERT_TRUE(std::hypot(v.x_mm-oldV.x_mm,v.y_mm-oldV.y_mm)<=p.amax_xy*dt+.0001f);
        TEST_ASSERT_TRUE(std::fabs(v.yaw_deg-oldV.yaw_deg)<=p.amax_yaw*dt+.0001f);
        for(int i=0;i<4;i++) {
            TEST_ASSERT_TRUE(std::fabs(t.rates()[i])<=p.vmax_count+.03f);
            TEST_ASSERT_TRUE(std::fabs(t.rates()[i]-oldRate[i])<=p.amax_count*dt+.04f);
        }
        moved |= std::hypot(v.x_mm,v.y_mm)>.2f;
    }
    TEST_ASSERT_TRUE(moved);
    TEST_ASSERT_TRUE(t.atRest());
}
void continuous_yaw_and_workspace_rejection() {
    Params p;
    p.run_radius_mm=10; p.run_yaw_limit_deg=30;
    auto z=makeZero(p);
    auto t=start(p,z,{});
    TEST_ASSERT_FALSE(t.step({11,0,0},p,z,comp,.01f));
    TEST_ASSERT_FALSE(t.step({0,0,31},p,z,comp,.01f));
    p.run_yaw_limit_deg=270;
    t=start(p,z,{0,0,-270});
    for(int n=0;n<200;n++) {
        TEST_ASSERT_TRUE(t.step({0,0,270},p,z,comp,.01f));
        TEST_ASSERT_GREATER_OR_EQUAL_FLOAT(0,t.velocity().yaw_deg);
    }
    TEST_ASSERT_GREATER_THAN_FLOAT(-255,t.pose().yaw_deg);
}
void model_uses_configured_geometry_and_measured_counts() {
    Params p;
    auto z=makeZero(p);
    TEST_ASSERT_FLOAT_WITHIN(.001f,std::hypot(68.9f-16.f,95.75f-117.f),z.length[0]);
    Pose q{2,3,7};
    float g[4];
    TEST_ASSERT_TRUE(goalCounts(p,z,q,comp,g));
    Feedback f; f.fresh_mask=15;
    for(int i=0;i<4;i++) {f.pos[i]=std::lround(g[i]); f.sample_us[i]=1000;}
    auto e=estimatePose(p,z,f,{},1000);
    TEST_ASSERT_TRUE(e.valid);
    TEST_ASSERT_FLOAT_WITHIN(.02f,2,e.pose.x_mm);
    TEST_ASSERT_FLOAT_WITHIN(.1f,7,e.pose.yaw_deg);
    f.fresh_mask=7;
    TEST_ASSERT_FALSE(estimatePose(p,z,f,{},1000).valid);
}
void configured_geometry_roundtrips_workspace_edges() {
    Params p;auto z=makeZero(p);
    for(Pose q:{Pose{30,0,180},Pose{-30,0,-180},Pose{0,30,-180},Pose{0,-30,180},Pose{20,-20,90}}) {
        TEST_ASSERT_TRUE(insideWorkspace(p,q));
        float g[4];TEST_ASSERT_TRUE(goalCounts(p,z,q,comp,g));
        Feedback f;f.fresh_mask=15;
        for(int i=0;i<4;i++) {f.pos[i]=std::lround(g[i]);f.sample_us[i]=1000;}
        const auto e=estimatePose(p,z,f,{},1000);
        TEST_ASSERT_TRUE(e.valid);
        TEST_ASSERT_FLOAT_WITHIN(.03f,q.x_mm,e.pose.x_mm);
        TEST_ASSERT_FLOAT_WITHIN(.03f,q.y_mm,e.pose.y_mm);
        TEST_ASSERT_FLOAT_WITHIN(.1f,q.yaw_deg,e.pose.yaw_deg);
    }
}
void xyz_jacobian_matches_central_difference() {
    Params p; auto m=model(p); yawkin::Pose q(3,-2,7);
    float J[4][3];
    TEST_ASSERT_TRUE(m.jacobian(q,J));
    for (int j=0;j<3;j++) {
        auto a=q,b=q;
        (j==0?a.x:j==1?a.y:a.yaw)+=.02f;
        (j==0?b.x:j==1?b.y:b.yaw)-=.02f;
        float plus[4],minus[4]; TEST_ASSERT_TRUE(m.inverse(a,plus)); TEST_ASSERT_TRUE(m.inverse(b,minus));
        for(int i=0;i<4;i++) TEST_ASSERT_FLOAT_WITHIN(.001f,(plus[i]-minus[i])/.04f,J[i][j]);
    }
}
void l117_boundary_count_direction_matches_independent_geometry() {
    Params p;auto z=makeZero(p);
    // Direct 3D attachment distances at (30,0,0), minus the zero spans (mm).
    const float delta[4]={-30.09414666f,6.22937177f,29.13728808f,6.22937177f};
    const float seed[4]={40/countsPerMm(p),40/countsPerMm(p),40/countsPerMm(p),40/countsPerMm(p)};
    float origin[4],edge[4];
    TEST_ASSERT_TRUE(goalCounts(p,z,{},seed,origin));
    TEST_ASSERT_TRUE(goalCounts(p,z,{30,0,0},seed,edge));
    for(int i=0;i<4;++i)
        TEST_ASSERT_FLOAT_WITHIN(.01f,-delta[i]*countsPerMm(p),edge[i]-origin[i]);
    // M1 reels in; M2/M3/M4 pay out. This is not a four-axis release command.
    TEST_ASSERT_TRUE(edge[0]>origin[0]);
    for(int i=1;i<4;++i)TEST_ASSERT_TRUE(edge[i]<origin[i]);
}
void stop_during_homing_takeover() {
    Params p;
    Zero z=makeZero(p);
    auto t=start(p,z,{});
    float actual[4]={2035,2035,2035,2035};
    t.reset({},actual);
    float prev[4]={};
    for (int tick=0;tick<150;++tick) {
        TEST_ASSERT_TRUE(t.step({},p,z,comp,.01f,tick>=6,true));
        for (int i=0;i<4;i++) {
            TEST_ASSERT_TRUE(std::fabs(t.rates()[i]-prev[i])<=p.amax_count*.01f+.1f);
            prev[i]=t.rates()[i];
        }
    }
    TEST_ASSERT_GREATER_THAN_FLOAT(2001,t.goals()[0]);
    TEST_ASSERT_TRUE(t.atRest());
}
void hot_speed_change_decelerates_then_reaches_edge() {
    Params p;
    auto z=makeZero(p);
    auto t=start(p,z,{});
    for (int n=0;n<100;n++) TEST_ASSERT_TRUE(t.step({10,0,30},p,z,comp,.01f));
    const Pose v=t.velocity();
    p.vmax_xy=.5f; p.vmax_yaw=1.5f; p.vmax_count=50;
    TEST_ASSERT_TRUE(t.step({10,0,30},p,z,comp,.01f));
    TEST_ASSERT_GREATER_THAN_FLOAT(p.vmax_xy,t.velocity().x_mm);
    TEST_ASSERT_FLOAT_WITHIN(p.amax_xy*.01f,v.x_mm,t.velocity().x_mm);
    for (int n=0;n<2500;n++) {
        TEST_ASSERT_TRUE(t.step({10,0,30},p,z,comp,.01f));
        TEST_ASSERT_TRUE(insideWorkspace(p,t.pose()));
    }
    TEST_ASSERT_FLOAT_WITHIN(.001f,10,t.pose().x_mm);
    TEST_ASSERT_TRUE(t.atRest());
}
void hundred_rpm_ceiling_handles_fast_yaw_and_stop() {
    Params p;
    // Test only: remove the task-space bottleneck to exercise the cable limit.
    p.run_yaw_limit_deg=270; p.vmax_yaw=1000; p.amax_yaw=10000;
    p.amax_count=100000;
    auto z=makeZero(p);
    auto t=start(p,z,{0,0,-240});
    constexpr float dt=.01f;
    float peak=0;
    for(int tick=0;tick<200;tick++) {
        float previous[4]; std::copy_n(t.rates(),4,previous);
        TEST_ASSERT_TRUE(t.step({0,0,240},p,z,comp,dt,tick>=30));
        TEST_ASSERT_TRUE(insideWorkspace(p,t.pose()));
        for(int i=0;i<4;i++) {
            const float rate=std::fabs(t.rates()[i]);
            peak=std::max(peak,rate);
            TEST_ASSERT_TRUE(rate*60.f/SERVO_COUNTS_PER_REV<=100.f);
            TEST_ASSERT_TRUE(std::fabs(t.rates()[i]-previous[i])<=p.amax_count*dt+.04f);
            const auto reg=dmath::speedRegFromCountsPerSecond(std::max(1.f,rate));
            TEST_ASSERT_GREATER_THAN_UINT16(0,reg);
            TEST_ASSERT_TRUE(reg*SERVO_SPEED_UNIT_RPM<=100.f);
        }
    }
    TEST_ASSERT_GREATER_THAN_FLOAT(6000,peak);
    TEST_ASSERT_TRUE(t.atRest());
    TEST_ASSERT_LESS_THAN_FLOAT(240,t.pose().yaw_deg);
}
void expanded_workspace_and_motion_limits() {
    Params p;
    auto z=makeZero(p);
    for(Pose q: {Pose{30,0,180},Pose{-30,0,-180},Pose{0,30,-180},Pose{0,-30,180}})
        TEST_ASSERT_TRUE(insideWorkspace(p,q));
    TEST_ASSERT_FALSE(insideWorkspace(p,{30.1f,0,0}));
    TEST_ASSERT_FALSE(insideWorkspace(p,{0,0,180.1f}));
    TEST_ASSERT_FALSE(insideWorkspace(p,{30,30,0}));
    const Pose from[2]={{-30,0,0},{0,0,-180}}, to[2]={{30,0,0},{0,0,180}};
    float peakXY=0,peakYaw=0;
    for(int path=0;path<2;path++) {
        auto t=start(p,z,from[path]);
        for(int tick=0;tick<1500;tick++) {
            const Pose previous=t.velocity();
            float previousRates[4];std::copy_n(t.rates(),4,previousRates);
            TEST_ASSERT_TRUE(t.step(to[path],p,z,comp,.01f));
            const Pose v=t.velocity();
            peakXY=std::max(peakXY,std::hypot(v.x_mm,v.y_mm));
            peakYaw=std::max(peakYaw,std::fabs(v.yaw_deg));
            TEST_ASSERT_TRUE(std::hypot(v.x_mm,v.y_mm)<=30.001f);
            TEST_ASSERT_TRUE(std::fabs(v.yaw_deg)<=60.001f);
            TEST_ASSERT_TRUE(std::hypot(v.x_mm-previous.x_mm,v.y_mm-previous.y_mm)<=p.amax_xy*.01f+.001f);
            TEST_ASSERT_TRUE(std::fabs(v.yaw_deg-previous.yaw_deg)<=p.amax_yaw*.01f+.001f);
            for(int i=0;i<4;i++) {
                TEST_ASSERT_TRUE(std::fabs(t.rates()[i])<=p.vmax_count+.01f);
                TEST_ASSERT_TRUE(std::fabs(t.rates()[i]-previousRates[i])<=p.amax_count*.01f+.04f);
                TEST_ASSERT_TRUE(std::fabs(t.goals()[i]-z.pos[i])<=SERVO_TRAVEL_LIMIT_COUNTS);
            }
        }
        TEST_ASSERT_FLOAT_WITHIN(.002f,to[path].x_mm,t.pose().x_mm);
        TEST_ASSERT_FLOAT_WITHIN(.002f,to[path].yaw_deg,t.pose().yaw_deg);
        TEST_ASSERT_TRUE(t.atRest());
    }
    TEST_ASSERT_GREATER_THAN_FLOAT(15,peakXY);
    TEST_ASSERT_FLOAT_WITHIN(.1f,60,peakYaw);
}
void large_yaw_numerical_remainder_finishes_at_rest() {
    Params p;p.run_yaw_limit_deg=270;
    auto z=makeZero(p);
    for(float yaw: {-270.f,-180.f,180.f,270.f}) {
        const float initial=std::nextafter(std::nextafter(yaw,0.f),0.f);
        auto t=start(p,z,{0,0,initial});
        for(int tick=0;tick<20;tick++) TEST_ASSERT_TRUE(t.step({0,0,yaw},p,z,comp,.01f));
        TEST_ASSERT_EQUAL_FLOAT(yaw,t.pose().yaw_deg);
        TEST_ASSERT_TRUE(t.atRest());
    }
}
void start_takeover_blends_under_limits_then_follows_target() {
    Params p;auto z=makeZero(p);
    for(float residual:{7.f,200.f,500.f}) {
        const Pose q{0,0,30};float mapped[4],measured[4];
        TEST_ASSERT_TRUE(goalCounts(p,z,q,comp,mapped));
        for(int i=0;i<4;i++)measured[i]=mapped[i]-(i%2?-.5f:1.f)*residual;
        Trajectory t;t.reset(q,measured,true);
        bool finished=false;
        for(int n=0;n<1000;n++) {
            const bool aligning=t.aligning();
            float previous_rates[4];std::copy_n(t.rates(),4,previous_rates);
            TEST_ASSERT_TRUE(t.step({0,0,35},p,z,comp,.01f));
            for(int i=0;i<4;i++) {
                TEST_ASSERT_TRUE(std::abs(t.rates()[i]-previous_rates[i])<=p.amax_count*.01f+.01f);
                if(aligning)TEST_ASSERT_TRUE(std::abs(t.rates()[i])<=p.home_vmax_count+.01f);
            }
            if(aligning)TEST_ASSERT_FLOAT_WITHIN(.0001f,30,t.pose().yaw_deg);
            if(!t.aligning() && t.atRest() && std::abs(t.pose().yaw_deg-35)<.001f){finished=true;break;}
        }
        TEST_ASSERT_TRUE_MESSAGE(finished,"START alignment must finish, not stall below progress=1");
    }
}

void start_takeover_keeps_residual_and_absolute_count_guards() {
    Params p;auto z=makeZero(p);float measured[4]={1996,1996,1996,1996};
    Trajectory ordinary;ordinary.reset({},measured);
    TEST_ASSERT_FALSE(ordinary.step({},p,z,comp,.01f));
    measured[0]=1499;Trajectory excessive;excessive.reset({},measured,true);
    TEST_ASSERT_FALSE(excessive.step({},p,z,comp,.01f));
    // A reachable residual must still not cross the servo's absolute limit.
    z=makeZero(p,30718);float correction[4]={1,1,1,1};
    std::fill_n(measured,4,30718.f);Trajectory boundary;boundary.reset({},measured,true);
    bool rejected=false;
    for(int n=0;n<100;n++) {
        if(!boundary.step({},p,z,correction,.01f)){rejected=true;break;}
        for(int i=0;i<4;i++)TEST_ASSERT_TRUE(boundary.goals()[i]<=30719);
    }
    TEST_ASSERT_TRUE(rejected);
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(start_takeover_blends_under_limits_then_follows_target);
    RUN_TEST(start_takeover_keeps_residual_and_absolute_count_guards);
    RUN_TEST(straight_line_and_absolute_midpoint);
    RUN_TEST(rapid_retarget_and_stop_preserve_bounds);
    RUN_TEST(continuous_yaw_and_workspace_rejection);
    RUN_TEST(model_uses_configured_geometry_and_measured_counts);
    RUN_TEST(configured_geometry_roundtrips_workspace_edges);
    RUN_TEST(xyz_jacobian_matches_central_difference);
    RUN_TEST(l117_boundary_count_direction_matches_independent_geometry);
    RUN_TEST(stop_during_homing_takeover);
    RUN_TEST(hot_speed_change_decelerates_then_reaches_edge);
    RUN_TEST(hundred_rpm_ceiling_handles_fast_yaw_and_stop);
    RUN_TEST(expanded_workspace_and_motion_limits);
    RUN_TEST(large_yaw_numerical_remainder_finishes_at_rest);
    return UNITY_END();
}
