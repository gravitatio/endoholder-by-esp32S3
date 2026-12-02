#pragma once
#include "rt/types.h"

namespace rt {

// Every accepted step commits the pose, the velocity and the four count targets
// together. A rejected candidate leaves all of them at the last accepted step.
class Trajectory {
public:
    void reset(Pose pose, const float counts[4]);
    bool step(Pose target, const Params& params, const Zero& zero,
              const float comp_mm[4], float dt, bool stopping=false, bool homing=false);
    Pose pose() const { return pose_; }
    Pose velocity() const { return velocity_; }
    const float* goals() const { return goals_; }
    const float* rates() const { return rates_; }
    bool atRest() const;
private:
    Pose pose_{}, velocity_{};
    float goals_[4]{}, rates_[4]{};
    bool needs_alignment_=true;
    float alignment_[4]{}, alignment_progress_=0, alignment_speed_=0;
};
}
