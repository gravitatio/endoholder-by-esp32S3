#pragma once
#include "rt/types.h"
#include <cmath>

namespace rt {
// Bench-specific feed-forward hint, not a replacement for the current CAL.
// Source: config/startup_tension_profile.json (five yaw angles, one ZERO).
// Equal-angle average of stationary compensation, excluding geometric winding.
struct StartupTensionProfile {
    float c0_mm[4];
    float model_R, model_r, model_h, model_L, yaw_radius, winch_radius;
    int8_t length_sign[4];
    float recover_low, recover_high;

    bool matches(const Params& p) const {
        const auto same=[](float a,float b){return std::isfinite(a) && std::isfinite(b) && std::abs(a-b)<.0001f;};
        if(!same(model_R,p.model_R) || !same(model_r,p.model_r) || !same(model_h,p.model_h) ||
           !same(model_L,p.model_L) || !same(yaw_radius,p.yaw_radius) || !same(winch_radius,p.winch_radius) ||
           !same(recover_low,p.recover_low) || !same(recover_high,p.recover_high)) return false;
        for(unsigned i=0;i<4;++i)
            if(length_sign[i]!=p.length_sign[i] || p.Lfixed[i]!=0 || !std::isfinite(c0_mm[i]) || c0_mm[i]<=0) return false;
        return true;
    }
};
inline constexpr StartupTensionProfile benchStartupProfile{
    {1.8131f,1.65135f,0.83264f,1.13121f},
    68.9f,16.f,95.75f,117.f,7.f,9.f,{-1,-1,-1,-1},40.f,80.f
};
} // namespace rt
