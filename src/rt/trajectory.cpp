#include "rt/trajectory.h"
#include "rt/model.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace rt {
namespace {
Pose add(Pose a, Pose b) {
    return {a.x_mm+b.x_mm, a.y_mm+b.y_mm, a.yaw_deg+b.yaw_deg};
}
Pose scale(Pose q, float factor) {
    return {q.x_mm*factor, q.y_mm*factor, q.yaw_deg*factor};
}
Pose difference(Pose a, Pose b) {
    return {a.x_mm-b.x_mm,a.y_mm-b.y_mm,a.yaw_deg-b.yaw_deg};
}
float xyNorm(Pose q) { return std::hypot(q.x_mm,q.y_mm); }
bool numericallyNear(float a,float b) {
    const float tolerance=std::max(1.e-5f,4*std::numeric_limits<float>::epsilon()*
                                  std::max({1.f,std::fabs(a),std::fabs(b)}));
    return std::fabs(a-b)<=tolerance;
}
bool finite(Pose q) {
    return std::isfinite(q.x_mm) && std::isfinite(q.y_mm) && std::isfinite(q.yaw_deg);
}
float maxAbs(const float v[4]) {
    float peak=0;
    for (int i=0;i<4;i++) peak=std::max(peak,std::fabs(v[i]));
    return peak;
}
float minCount(const Zero& z, int i) {
    return std::max(-SERVO_MULTI_MAX_COUNTS,z.pos[i]-SERVO_TRAVEL_LIMIT_COUNTS);
}
float maxCount(const Zero& z, int i) {
    return std::min(SERVO_MULTI_MAX_COUNTS,z.pos[i]+SERVO_TRAVEL_LIMIT_COUNTS);
}
struct Limits { float xy,yaw,count,axy,ayaw,acount; };
Limits limits(const Params& p,bool home) {
    return {home ? std::min(p.vmax_xy,p.home_vmax_xy) : p.vmax_xy,
            home ? std::min(p.vmax_yaw,p.home_vmax_yaw) : p.vmax_yaw,
            home ? std::min(p.vmax_count,p.home_vmax_count) : p.vmax_count,
            p.amax_xy,p.amax_yaw,p.amax_count};
}
// Limit progress along a single task-space vector. Joint constraints scale the
// same vector. The count signs do not matter when considering magnitudes.
float duration(Pose displacement, const float j[4][3], float k,
               float xy, float yaw, float count) {
    float t=std::max(xyNorm(displacement)/xy,std::fabs(displacement.yaw_deg)/yaw);
    for (int i=0;i<4;i++) {
        const float delta=k*(j[i][0]*displacement.x_mm + j[i][1]*displacement.y_mm +
                             j[i][2]*displacement.yaw_deg);
        t=std::max(t,std::fabs(delta)/count);
    }
    return t;
}
// Fastest speed which can still stop within distance d after a latency delay.
// Rationalized form also works near the target without cancellation.
float brakeSpeed(float d,float acceleration,float delay) {
    return 2*d/(std::sqrt(delay*delay+2*d/acceleration)+delay);
}
}

bool insideWorkspace(const Params& p,Pose q) {
    return finite(q) && xyNorm(q)<=std::min(p.run_radius_mm,geometry(p).rhoMax()) &&
        std::fabs(q.x_mm)+std::fabs(q.y_mm)<=MOVE_WORKSPACE_HALF_DIAGONAL_MM &&
        std::fabs(q.yaw_deg)<=std::min(p.run_yaw_limit_deg,YAW_MAX_DEG);
}

bool compensationRatios(const Params& p,Pose q,float out[4]) {
    float span[4],origin[4];
    if(!geometry(p).inverse(q.x_mm,q.y_mm,span) || !geometry(p).inverse(0,0,origin)) return false;
    for(int i=0;i<4;i++) {
        if(!(span[i]+p.Lfixed[i]>0) || !(origin[i]+p.Lfixed[i]>0)) return false;
        out[i]=RT_LENGTH_RATIO?(span[i]+p.Lfixed[i])/(origin[i]+p.Lfixed[i]):1.f;
    }
    return true;
}
bool goalCounts(const Params& p,const Zero& z,Pose q,const float comp[4],float out[4]) {
    float ell[4],value[4];
    if (!z.valid || !comp || !out || !model(p).inverse({q.x_mm,q.y_mm,q.yaw_deg},ell)) return false;
    const float k=countsPerMm(p);
    float ratio[4];if(!compensationRatios(p,q,ratio))return false;
    for (int i=0;i<4;i++) {
        const float compensation=comp[i]*ratio[i];
        if (!(std::fabs(compensation)*k<=p.comp_max_counts) || std::abs(p.length_sign[i])!=1)
            return false;
        value[i]=z.pos[i]+p.length_sign[i]*k*(ell[i]-z.length[i]-compensation);
        if (!std::isfinite(value[i])) return false;
    }
    std::copy_n(value,4,out);
    return true;
}

Estimate estimatePose(const Params& p,const Zero& z,const Feedback& f,Pose seed,uint64_t now) {
    Estimate result{};
    result.time_us=now;
    if (!z.valid || f.fresh_mask!=15) return result;
    float observed[4];
    for (int i=0;i<4;i++) {
        if (f.sample_us[i]>now || now-f.sample_us[i]>=uint64_t(p.feedback_age_ms)*1000)
            return result;
        observed[i]=z.length[i]+p.length_sign[i]*(f.pos[i]-z.pos[i])/countsPerMm(p);
    }
    const auto m=model(p);
    yawkin::Pose pose;
    if (!m.forward(observed,{seed.x_mm,seed.y_mm,seed.yaw_deg},YAW_FK_RESIDUAL_MM,pose))
        return result;
    result.pose={pose.x,pose.y,pose.yaw};
    result.residual=m.residualMax(observed,pose);
    result.valid=std::isfinite(result.residual);
    return result;
}

void Trajectory::reset(Pose q,const float counts[4],bool takeover) {
    pose_=q;
    velocity_={};
    std::copy_n(counts,4,goals_);
    std::fill_n(rates_,4,0.f);
    std::fill_n(alignment_,4,0.f);
    needs_alignment_=true;
    takeover_=takeover;
    alignment_progress_=0;
    alignment_speed_=0;
}

bool Trajectory::atRest() const {
    return xyNorm(velocity_)<1.e-5f && std::fabs(velocity_.yaw_deg)<1.e-5f &&
        maxAbs(rates_)<.01f;
}

bool Trajectory::step(Pose target,const Params& p,const Zero& z,const float comp[4],
                      float dt,bool stopping,bool home) {
    if (!std::isfinite(dt) || dt<=0 || dt>.1f || !insideWorkspace(p,pose_) ||
        (!stopping && !insideWorkspace(p,target))) return false;
    const Limits lim=limits(p,home || (takeover_ && aligning()));
    const float delay=dt+float(p.feedback_age_ms)*.001f;
    if (std::min({lim.xy,lim.yaw,lim.count,lim.axy,lim.ayaw,lim.acount})<=0) return false;

    // At takeover encoder measurements need not equal the model prediction.
    // Blend that one residual vector towards the mapped holding point before
    // starting task-space motion. START uses the same bounded, slow takeover
    // as homing; ordinary RUN resets still require a consistent mapped point.
    // Each axis uses the same progress fraction.
    if (needs_alignment_) {
        float mapped[4],residual[4];
        if (!goalCounts(p,z,pose_,comp,mapped)) return false;
        for (int i=0;i<4;i++) residual[i]=mapped[i]-goals_[i];
        const float peak=maxAbs(residual);
        if (peak>((home || takeover_) ? 500.f : 1.f)) return false;
        std::copy_n(residual,4,alignment_);
        alignment_progress_=peak>0.0001f ? 0.f : 1.f;
        needs_alignment_=false;
    }
    if (alignment_progress_<1) {
        const float peak=maxAbs(alignment_);
        const float remaining=1-alignment_progress_;
        const float acc=.85f*lim.acount/peak;
        const float wish=stopping ? 0.f :
            std::min({remaining/dt,.9f*lim.count/peak,brakeSpeed(remaining,acc,delay)});
        float speed=std::clamp(wish,alignment_speed_-acc*dt,alignment_speed_+acc*dt);
        float progress=std::min(1.f,alignment_progress_+speed*dt);
        // Float progress otherwise stalls just below 1 when the final increment
        // is smaller than one ULP. Finish only if this tick can also brake;
        // the per-axis velocity, acceleration and travel checks still apply.
        if(!stopping && numericallyNear(alignment_progress_,1.f) &&
           alignment_speed_<=acc*dt && remaining/dt<=acc*dt) {
            progress=1.f;speed=0;
        }
        float mapped[4],next[4];
        if (!goalCounts(p,z,pose_,comp,mapped)) return false;
        for (int i=0;i<4;i++) {
            next[i]=mapped[i]-alignment_[i]*(1-progress);
            const float rate=(next[i]-goals_[i])/dt;
            const float brake=next[i]+rate*(delay+.5f*std::fabs(rate)/lim.acount);
            if (std::min(next[i],brake)<minCount(z,i) || std::max(next[i],brake)>maxCount(z,i) ||
                std::fabs(rate)>std::max(lim.count,std::fabs(rates_[i]))+.001f ||
                std::fabs(rate-rates_[i])>lim.acount*dt+.001f) return false;
        }
        for (int i=0;i<4;i++) {
            rates_[i]=(next[i]-goals_[i])/dt;
            goals_[i]=next[i];
        }
        alignment_speed_=speed;
        alignment_progress_=progress;
        return true;
    }

    float jac[4][3];
    if (!model(p).jacobian({pose_.x_mm,pose_.y_mm,pose_.yaw_deg},jac)) return false;
    const float k=countsPerMm(p);
    Pose desired{};
    const Pose displacement=difference(target,pose_);
    if (!stopping) {
        const float tVel=duration(displacement,jac,k,lim.xy,lim.yaw,.98f*lim.count);
        const float tAcc=duration(displacement,jac,k,lim.axy,lim.ayaw,.9f*lim.acount);
        if (tAcc>0) {
            const float s=std::min(1.f/std::max(tVel,dt),brakeSpeed(1.f,1.f/tAcc,delay));
            desired=scale(displacement,s);
        }
    }

    // Try the requested acceleration, then reduce it globally. If a direction
    // change would leave insufficient room to brake, try bounded braking.
    for (int strategy=0;strategy<(stopping ? 1 : 2);strategy++) {
        const Pose deltaV=difference(strategy==0 ? desired : Pose{},velocity_);
        float accelTime=duration(deltaV,jac,k,lim.axy,lim.ayaw,.92f*lim.acount);
        const float full=dt/std::max(dt,accelTime);
        for (int trial=0;trial<8;trial++) {
            const float fraction=full*std::ldexp(1.f,-trial);
            Pose v=add(velocity_,scale(deltaV,fraction));
            Pose q=add(pose_,scale(v,dt));
            // At 180 degrees one float ULP already exceeds 1e-5. Finish a
            // numerical remainder with zero reference velocity, so the endpoint
            // does not retain phantom motion (or fail the braking lookahead).
            // Both the last displacement and stopping must fit this tick;
            // the mapped cable velocity/acceleration checks below still apply.
            const Pose landingRate=scale(displacement,1.f/dt);
            if (!stopping && numericallyNear(pose_.x_mm,target.x_mm) &&
                numericallyNear(pose_.y_mm,target.y_mm) && numericallyNear(pose_.yaw_deg,target.yaw_deg) &&
                xyNorm(landingRate)<=lim.xy && std::fabs(landingRate.yaw_deg)<=lim.yaw &&
                xyNorm(difference(landingRate,velocity_))<=lim.axy*dt &&
                std::fabs(landingRate.yaw_deg-velocity_.yaw_deg)<=lim.ayaw*dt &&
                xyNorm(velocity_)<=lim.axy*dt && std::fabs(velocity_.yaw_deg)<=lim.ayaw*dt &&
                xyNorm(landingRate)<=lim.axy*dt && std::fabs(landingRate.yaw_deg)<=lim.ayaw*dt) {
                q=target;v={};
            }
            if (!insideWorkspace(p,q)) continue;
            float goals[4],rates[4];
            if (!goalCounts(p,z,q,comp,goals)) continue;
            bool feasible=true;
            float brakeTime=std::max(xyNorm(v)/lim.axy,std::fabs(v.yaw_deg)/lim.ayaw);
            for (int i=0;i<4;i++) {
                rates[i]=(goals[i]-goals_[i])/dt;
                // Hot lowering may leave the current speed above its new limit.
                // Permit only a decreasing magnitude until back within it.
                const float speedLimit=std::max(lim.count,std::fabs(rates_[i]));
                if (std::fabs(rates[i])>speedLimit+.001f ||
                    std::fabs(rates[i]-rates_[i])>lim.acount*dt+.001f) feasible=false;
                brakeTime=std::max(brakeTime,std::fabs(rates[i])/lim.acount);
            }
            if (!feasible) continue;
            const float lookahead=delay+brakeTime*.5f;
            if (!insideWorkspace(p,add(q,scale(v,lookahead)))) continue;
            for (int i=0;i<4;i++) {
                const float stop=goals[i]+rates[i]*lookahead;
                if (std::min(goals[i],stop)<minCount(z,i) ||
                    std::max(goals[i],stop)>maxCount(z,i)) feasible=false;
            }
            if (!feasible) continue;
            pose_=q;
            velocity_=v;
            std::copy_n(goals,4,goals_);
            std::copy_n(rates,4,rates_);
            return true;
        }
    }
    return false;
}
}
