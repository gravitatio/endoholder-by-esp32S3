#pragma once
#include "rt/types.h"
#include "kinematics_yaw.h"

namespace rt {
#ifndef RT_LENGTH_RATIO
#define RT_LENGTH_RATIO 0
#endif
inline kin::Model geometry(const Params& p) {
    return kin::Model(p.model_R,p.model_r,p.model_h,p.model_L);
}
inline yawkin::Model model(const Params& p) { return yawkin::Model(geometry(p),p.yaw_radius); }
inline float countsPerMm(const Params& p) { return SERVO_COUNTS_PER_REV/(6.283185307179586f*p.winch_radius); }
bool insideWorkspace(const Params& p, Pose pose);
bool goalCounts(const Params& p, const Zero& zero, Pose pose, const float comp_mm[4], float out[4]);
bool compensationRatios(const Params& p,Pose pose,float out[4]);
Estimate estimatePose(const Params& p, const Zero& zero, const Feedback& feedback, Pose seed, uint64_t now_us);
}
