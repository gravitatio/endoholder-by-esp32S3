#pragma once
#include "rt/types.h"
#include "rt/startup_profile.h"

namespace rt {
float calibrationRampSeconds(float counts, const Params& params);

struct CalibrationStep {
    Fault fault = Fault::NONE;
    uint8_t axis = 255;
    bool write = false;
    bool complete = false;
    int32_t goal[4] = {};
};

// Owns only the in-progress trial. The controller replaces its last good
// calibration only when tick returns complete.
class Calibration {
public:
    void begin(uint64_t now_us, const Zero& zero, const int32_t hold_goal[4],
               const Params& params, uint32_t previous_revision = 0,
               const StartupTensionProfile* profile = nullptr);
    CalibrationStep tick(uint64_t now_us, const Feedback& feedback, const Estimate& estimate,
                         const Params& params, bool command_moving = false);
    const CalibrationData& result() const { return trial_; }

private:
    bool still(uint64_t now_us, const Feedback& feedback, const Params& params);
    CalibrationStep fail(Fault reason, uint8_t axis = 255);

    Zero zero_;
    CalibrationStep step_;
    CalibrationData trial_;
    const StartupTensionProfile* profile_ = nullptr;
    uint64_t start_us_ = 0, last_us_ = 0, phase_us_[2] = {}, settle_start_us_ = 0;
    uint64_t still_start_us_ = 0, band_start_us_ = 0;
    bool tracking_still_ = false, tracking_band_ = false, waiting_ = false;
    bool settle_timer_started_ = false;
    uint8_t phase_ = 1, cursor_ = 0, last_axis_ = 255;
    uint16_t travel_[4][2] = {};
    uint8_t search_axis_ = 0, search_amount_ = 24;
    int8_t previous_direction_[4] = {};
    int32_t anchor_[4] = {};
    uint32_t load_sum_[4] = {}, load_samples_ = 0;
    uint32_t sample_sum_[4] = {}, sample_count_ = 0;
    uint64_t sample_start_us_ = 0;
};

} // namespace rt
