#pragma once
#include <cstdint>
#include <cstddef>
namespace rt {
struct Pose { float x_mm=0, y_mm=0, yaw_deg=0; };
struct Params {
    uint32_t revision=0;
    float vmax_xy=30, amax_xy=10, vmax_yaw=60, amax_yaw=20;
    // 100 rpm * 4096 counts/rev / 60, rounded down for the integer GUI editor.
    float vmax_count=6826, amax_count=2000;
    float home_vmax_xy=2, home_vmax_yaw=5, home_vmax_count=500;
    float load_low=20, load_target=60, load_high=500, recover_low=40, recover_high=80;
    uint32_t filter_tau_ms=100, confirm_ms=200, settle_ms=100;
    float alpha_min=-4.f, alpha_max=6.f, comp_step_frac=0.1f;
    float comp_rate_counts=10, comp_max_counts=350;
    uint32_t control_hz=100, estimator_hz=20, learn_hz=20, telemetry_hz=10;
    bool learn_while_moving=false;
    float run_radius_mm=30, run_yaw_limit_deg=180;
    float model_R=68.9f, model_r=16, model_h=95.75f, model_L=117;
    float yaw_radius=7, winch_radius=9;
    int8_t length_sign[4]={-1,-1,-1,-1};
    float Lfixed[4]={};
    float hard_load=550, instant_load=600;
    uint32_t hard_confirm_ms=30, feedback_age_ms=30, heartbeat_ms=250, target_ttl_ms=250;
    uint32_t calibration_timeout_ms=60000, recovery_timeout_ms=55000;
    float calibration_xy_mm=5, calibration_yaw_deg=10;
    uint32_t calibration_settle_ms=250;
    uint32_t calibration_wait_ms=2000, calibration_speed_limit=100, calibration_pos_counts=4;
    float tension_low=50, tension_high=70, tension_recover_low=55, tension_recover_high=65;
};
enum class State : uint8_t { IDLE,HOMING,CALIBRATING,RUN,PAUSED,STOPPING,HOLD,FAULT,DEBUG };
enum class Fault : uint8_t { NONE,FEEDBACK_LOST,HARD_LOAD,DEVICE,COUNT_JUMP,COUNT_LIMIT,TRACKING,MODEL,POSE_ERROR,COMP_LIMIT,RECALIBRATE,CAL_TIMEOUT,CAL_STEPS,CAL_TRAVEL,CAL_POSE,CAL_SETTLE,LOAD_RECOVERY_TIMEOUT,DEADLINE,ESTOP,BUS_CONFIG,WRITE_FAILED };
enum class LearnState : uint8_t { MONITOR,TIGHTEN,RELEASE };
enum class FreezeReason : uint8_t { NONE,MOVING,ACCEL,STALE,MODE,LIMIT };
struct Feedback {
    int32_t pos[4]={}; int16_t speed[4]={}, signed_load[4]={}; uint16_t abs_load[4]={};
    uint8_t voltage[4]={},temp[4]={},status[4]={},moving[4]={};
    uint8_t fresh_mask=0; uint64_t sample_us[4]={};
};
struct Target { uint32_t seq=0,session=0; uint64_t received_us=0; uint32_t ttl_ms=250; Pose pose; };
struct Zero { bool valid=false; int32_t pos[4]={}; float length[4]={}; };
struct CalibrationData {
    bool valid=false; uint32_t revision=0; uint64_t time_us=0;
    float c0_mm[4]={},load[4]={}; int32_t goal[4]={},pos[4]={},error[4]={}; Pose pose;
};
struct Estimate { Pose pose; bool valid=false; float residual=0; uint64_t time_us=0; };
struct Timing { uint32_t read_us=0,calc_us=0,write_us=0,cycle_us=0,max_cycle_us=0,lateness_us=0,deadline_miss=0,estimator_us=0,max_estimator_us=0; };
struct Snapshot {
    uint32_t boot=0,session=0,sample_id=0,rx_seq=0,applied_seq=0,param_rev=0,superseded=0,telemetry_drop=0,event_drop=0;
    uint64_t time_us=0,heartbeat_age_ms=0,target_age_ms=0;
    State state=State::IDLE; Fault fault=Fault::NONE;
    bool zero_valid=false,cal_valid=false,has_target=false,load_pause=false,reset_allowed=false,step_running=false;
    int32_t step_position=0,goal[4]={}; Pose q_ref,q_target,velocity; Estimate estimate; Feedback feedback;
    float filtered[4]={},alpha[4]={1,1,1,1},comp_mm[4]={};
    LearnState learn_state[4]={}; bool learn_allowed[4]={}; FreezeReason freeze_reason[4]={};
    Timing timing; char pause_reason[24]={};
};
struct FaultRecord { Fault reason=Fault::NONE; uint8_t axis=255; Snapshot at_fault; bool hold_sent=false; };
struct TickInput {
    uint64_t now_us=0; Feedback feedback; bool stop_requested=false,estop=false,deadline_missed=false;
    bool has_target=false; Target target;
    bool bus_ready=true,step_running=false; int32_t step_position=0;
};
struct TickOutput {
    bool write=false,stop_stepper=false; int16_t goal[4]={}; uint16_t speed[4]={1,1,1,1}; uint8_t acceleration[4]={};
    int8_t torque=-1; bool start_feed=false; int32_t feed_steps=0; Snapshot snapshot;
};
inline bool stoppedState(State s) { return s==State::IDLE || s==State::HOLD; }
inline bool sessionState(State s) { return s==State::HOMING || s==State::CALIBRATING || s==State::RUN || s==State::PAUSED; }
inline bool newerSeq(uint32_t a,uint32_t b) { const uint32_t d=a-b; return d!=0 && d<0x80000000u; }
const char* stateName(State s);
const char* faultName(Fault f);
}
