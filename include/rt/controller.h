#pragma once
#include "rt/protocol.h"
#include "rt/config.h"
#include "rt/trajectory.h"
#include "rt/calibration.h"
#include "rt/compensation.h"
#include "rt/safety.h"
namespace rt {
class Controller {
public:
    explicit Controller(const Params& p=Params{},uint32_t boot=1,const StartupTensionProfile* profile=nullptr):params_(p),startup_profile_(profile) { snap_.boot=boot; }
    TickOutput tick(const TickInput&,const Command* command=nullptr);
    const char* heartbeat(uint32_t session,uint64_t now);
    void externalFault(Fault reason) { pending_fault_=reason; }
    void debugExited();
    const Snapshot& snapshot() const { return snap_; }
    const Params& params() const { return params_; }
    const Zero& zero() const { return zero_; }
    const CalibrationData& calibration() const { return cal_; }
    const FaultRecord& faultRecord() const { return fault_record_; }
    const char* commandError() const { return command_error_; }
    const char* targetError() const { return target_error_; }
private:
    void stop(TickOutput&,const char* reason);
    void fault(Fault,uint8_t,TickOutput&);
    void command(const Command&,const TickInput&,bool still,TickOutput&);
    void publish(const TickInput&,TickOutput&);
    void writeGoals(const float[4],const float[4],TickOutput&);
    Params params_; Zero zero_; CalibrationData cal_; Snapshot snap_; FaultRecord fault_record_;
    const StartupTensionProfile* startup_profile_=nullptr;
    Trajectory trajectory_; Calibration calibration_; Compensation compensation_; Safety safety_; Stillness stillness_;
    uint64_t previous_us_=0,heartbeat_us_=0,estimate_us_=0,learn_us_=0,pause_us_=0,pose_error_us_=0,motion_gate_us_=0;
    uint32_t session_counter_=0; uint8_t load_channels_=0,deadline_streak_=0;
    bool target_valid_=false,have_target_seq_=false,pose_error_=false,torque_on_=false;
    bool cal_slewing_=false; float cal_goals_[4]={},cal_rates_[4]={}; int32_t cal_requested_[4]={};
    CompCandidate pending_comp_; float comp_window_remaining_=0;
    uint64_t last_complete_us_=0;
    float cal_origin_[4]={},cal_elapsed_=0,cal_duration_=0;
    bool cal_stopping_=false;
    Target target_; Fault pending_fault_=Fault::NONE;
    const char* command_error_=nullptr; const char* target_error_=nullptr;
};
}
