#include "rt/safety.h"
#include <cmath>
#include <algorithm>
namespace rt {
bool fresh(const Feedback& f,uint64_t now,const Params& p) {
    if(f.fresh_mask!=15) return false;
    for(int i=0;i<4;i++) if(now<f.sample_us[i] || now-f.sample_us[i]>=uint64_t(p.feedback_age_ms)*1000) return false;
    return true;
}
bool Stillness::update(const Feedback& f,uint64_t now,uint32_t ms) {
    if(f.fresh_mask!=15) { active_=false; return false; }
    for(int i=0;i<4;i++) if(std::abs(f.speed[i])>100) { active_=false; return false; }
    if(active_) for(int i=0;i<4;i++) if(std::abs(f.pos[i]-anchor_[i])>4) active_=false;
    if(!active_) { active_=true;since_=now;for(int i=0;i<4;i++) anchor_[i]=f.pos[i]; }
    return now-since_>=uint64_t(ms)*1000;
}
Fault Safety::check(const Feedback& f,uint64_t now,const Params& p,bool active,const int32_t goal[4],const CalibrationData& cal) {
    for(int i=0;i<4;i++) {
        axis_=uint8_t(i);
        if(now<f.sample_us[i] || now-f.sample_us[i]>=uint64_t(p.feedback_age_ms)*1000) {
            over_[i]=track_[i]=false; if(active) return Fault::FEEDBACK_LOST;
        }
        if(!(f.fresh_mask&(1<<i))) { over_[i]=track_[i]=false; continue; }
        if(std::abs(f.pos[i])>30719) return Fault::COUNT_LIMIT;
        if(f.abs_load[i]>=p.instant_load) return Fault::HARD_LOAD;
        if(f.status[i] || f.voltage[i]<VoltageMin || f.voltage[i]>VoltageMax || f.temp[i]>=TemperatureMax) return Fault::DEVICE;
        if(prev_us_[i] && f.sample_us[i]>prev_us_[i]) {
            const float dt=float(f.sample_us[i]-prev_us_[i])*1e-6f;
            if(std::abs(f.pos[i]-prev_[i])>std::max(500.0f,p.vmax_count*dt*4+10)) {
                prev_[i]=f.pos[i];prev_us_[i]=f.sample_us[i];return Fault::COUNT_JUMP;
            }
        }
        prev_[i]=f.pos[i];prev_us_[i]=f.sample_us[i];
        if(f.abs_load[i]>=p.hard_load) {
            if(!over_[i]) { over_[i]=true;overload_[i]=now; }
            if(now-overload_[i]>=uint64_t(p.hard_confirm_ms)*1000) return Fault::HARD_LOAD;
        } else over_[i]=false;
        if(active && cal.valid && std::abs((goal[i]-f.pos[i])-cal.error[i])>100) {
            if(!track_[i]) {track_[i]=true;tracking_[i]=now;}
            if(now-tracking_[i]>=100000) return Fault::TRACKING;
        } else track_[i]=false;
    }
    axis_=255; return Fault::NONE;
}
}
