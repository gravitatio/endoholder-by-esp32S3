#pragma once
#include "rt/types.h"

namespace rt {

struct CompCandidate {
    Fault fault = Fault::NONE;
    uint8_t axis = 255;
    float alpha[4] = {1,1,1,1};
};

// Signed millimetres of additional take-up. Ratio is one by default.
// Positive geometric spans (without the yaw winding term) are required
// for the optional compile-time length scaling experiment.
bool lengthRatio(float span_mm, float span0_mm, float fixed_mm, float& ratio);

class Compensation {
public:
    void reset(const CalibrationData& calibration);
    void clearConfirmation();
    void observe(uint64_t now_us, const Feedback& feedback, const Params& params);
    CompCandidate propose(float dt_s, bool allowed, const Params& params,
                          const float ratio[4] = nullptr) const;
    void commit(const CompCandidate& candidate);
    void values(float mm[4], const float ratio[4] = nullptr,
                const CompCandidate* candidate = nullptr) const;
    const float* alpha() const { return alpha_; }
    const float* filtered() const { return filtered_; }
    const LearnState* states() const { return states_; }
    uint8_t highMask() const { return high_mask_; }

private:
    CalibrationData cal_;
    float alpha_[4] = {1,1,1,1}, filtered_[4] = {}, window_alpha_[4] = {};
    LearnState states_[4] = {};
    uint64_t last_sample_us_[4] = {}, below_us_[4] = {}, above_us_[4] = {};
    uint64_t overload_us_[4] = {};
    uint8_t seeded_ = 0, previous_fresh_ = 0, high_mask_ = 0;
    bool below_[4] = {}, above_[4] = {};
    bool overload_[4] = {};
};

} // namespace rt
