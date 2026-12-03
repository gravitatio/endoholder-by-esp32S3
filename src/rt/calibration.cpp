#include "rt/calibration.h"
#include "rt/model.h"
#include "project_config.h"
#include <algorithm>
#include <cmath>

namespace rt {
namespace {
constexpr unsigned coarse = 0, fine = 1;
constexpr uint64_t band_time_us = 300000;
constexpr uint64_t load_window_us = 100000;
// Per cable, in cumulative commanded counts (both directions consume budget).
// Preserve the nominal 20*24 and 15*4 travel even when pose checking splits
// a move into smaller steps. Other cables must not spend this cable's budget.
constexpr uint16_t travel_budget[2] = {20*24, 15*4};
constexpr float two_pi = 6.28318530718f;
bool poseWithin(const Pose& pose,const Params& p,float scale=1.f) {
    return std::abs(pose.x_mm)<=p.calibration_xy_mm*scale &&
           std::abs(pose.y_mm)<=p.calibration_xy_mm*scale &&
           std::abs(pose.yaw_deg)<=p.calibration_yaw_deg*scale;
}
}

float calibrationRampSeconds(float counts,const Params& p) {
    // Cubic smoothstep: max speed 1.5 D/T, max acceleration 6 D/T^2.
    const float minimum=std::max(1.5f*std::abs(counts)/p.vmax_count,
                                 std::sqrt(6.f*std::abs(counts)/p.amax_count));
    return std::max(1.f/p.control_hz,std::ceil(minimum*p.control_hz)/p.control_hz);
}

void Calibration::begin(uint64_t now, const Zero& zero, const int32_t hold[4],
                        const Params& params, uint32_t previous_revision, const StartupTensionProfile* profile) {
    *this = Calibration{};
    profile_ = profile && profile->matches(params) ? profile : nullptr;
    zero_ = zero;
    start_us_ = last_us_ = now;
    trial_.revision = previous_revision + 1;
    if (!zero.valid || !hold) { fail(Fault::MODEL); return; }
    for (unsigned i=0; i<4; ++i) {
        step_.goal[i] = hold[i];
        if (std::abs(hold[i] - zero.pos[i]) >= params.comp_max_counts ||
            std::abs(hold[i]) > SERVO_MULTI_MAX_COUNTS)
            { fail(Fault::CAL_TRAVEL,i); return; }
    }
}

CalibrationStep Calibration::fail(Fault fault, uint8_t axis) {
    step_.fault = fault;
    step_.axis = axis;
    step_.write = false;
    trial_.valid = false;
    return step_;
}

bool Calibration::still(uint64_t now,const Feedback& feedback,const Params& params) {
    for (unsigned i=0; i<4; ++i) {
        if (std::abs(feedback.speed[i])>int(params.calibration_speed_limit)) { tracking_still_ = false; return false; }
        if (std::abs(feedback.pos[i]-anchor_[i])>int(params.calibration_pos_counts)) tracking_still_ = false;
    }
    if (!tracking_still_) {
        std::copy_n(feedback.pos,4,anchor_);
        still_start_us_ = now;
        tracking_still_ = true;
    }
    return now - still_start_us_ >= uint64_t(std::max(params.settle_ms,params.calibration_settle_ms))*1000;
}

CalibrationStep Calibration::tick(uint64_t now, const Feedback& feedback,
                                  const Estimate& estimate, const Params& params, bool command_moving) {
    step_.write = false;
    if (step_.fault != Fault::NONE || step_.complete) return step_;
    const uint64_t timeout_us = uint64_t(params.calibration_timeout_ms)*1000;
    if (now < last_us_ || now-start_us_ >= timeout_us) return fail(Fault::CAL_TIMEOUT);
    // Sampling gaps may never count toward continuous dwell.
    if (now-last_us_ > uint64_t(params.feedback_age_ms)*1000) {
        tracking_still_ = tracking_band_ = false;
        sample_count_=0;
    }
    phase_us_[phase_] += now-last_us_;
    last_us_ = now;
    if (phase_us_[phase_] >= timeout_us/2) return fail(Fault::CAL_TIMEOUT,last_axis_);

    if (feedback.fresh_mask != 0x0F) return fail(Fault::FEEDBACK_LOST);
    for (unsigned i=0;i<4;++i)
        if (now < feedback.sample_us[i] || now-feedback.sample_us[i] > uint64_t(params.feedback_age_ms)*1000)
            return fail(Fault::FEEDBACK_LOST,i);
    if (!estimate.valid || !std::isfinite(estimate.pose.x_mm) || !std::isfinite(estimate.pose.y_mm) ||
        !std::isfinite(estimate.pose.yaw_deg)) return fail(Fault::MODEL);
    if (!poseWithin(estimate.pose,params)) return fail(Fault::CAL_POSE);

    if (command_moving) {
        tracking_still_ = tracking_band_ = false;
        search_axis_=0;search_amount_=24;sample_count_=0;
        settle_timer_started_=false;
        return step_;
    }
    // Mechanical settling gets a full budget after the last commanded ramp.
    // Position/speed excursions restart the stable window, not this deadline.
    if (waiting_ && !settle_timer_started_) {
        settle_start_us_=now;
        settle_timer_started_=true;
    }
    const bool stable=still(now,feedback,params);
    if (waiting_) {
        const uint64_t elapsed=now-settle_start_us_;
        const uint64_t limit=uint64_t(params.calibration_wait_ms)*1000;
        // A stable window completed exactly at the deadline is valid.
        if (elapsed>limit || (elapsed==limit && !stable))
            return fail(Fault::CAL_SETTLE,last_axis_);
    }
    if (!stable) {
        tracking_band_ = false;
        sample_count_=0;
        search_axis_=0;search_amount_=24;
        return step_;
    }
    waiting_ = false;
    settle_timer_started_=false;

    // Only stopped samples enter the decision window. Motor/gear transients
    // during the ramp and settling delay cannot trigger a reversal or success.
    if(sample_count_==0) {
        sample_start_us_=now;
        std::fill_n(sample_sum_,4,0u);
    }
    for(unsigned i=0;i<4;++i)sample_sum_[i]+=feedback.abs_load[i];
    ++sample_count_;
    if(now-sample_start_us_<load_window_us)return step_;
    float load_mean[4];
    for(unsigned i=0;i<4;++i)load_mean[i]=float(sample_sum_[i])/sample_count_;
    sample_count_=0;

    // One feed-forward approach from a fresh stopped observation. The hint is
    // relative to ZERO, never added to the previous goal or used as final CAL.
    if(profile_) {
        const auto* profile=profile_;
        profile_=nullptr;
        int32_t next[4];std::copy_n(step_.goal,4,next);
        bool move=false,within_limits=true;
        for(unsigned i=0;i<4;++i) {
            if(load_mean[i]>=params.recover_low)continue;
            const float target=zero_.pos[i]-params.length_sign[i]*profile->c0_mm[i]*countsPerMm(params);
            if(!std::isfinite(target) || std::abs(target)>SERVO_MULTI_MAX_COUNTS) {within_limits=false;break;}
            const int32_t goal=int32_t(std::lround(target));
            const int32_t delta=goal-step_.goal[i];
            if(-params.length_sign[i]*delta<=0)continue; // Already beyond the hint: use Load feedback.
            if(std::abs(goal-zero_.pos[i])>=params.comp_max_counts ||
               std::abs(goal-zero_.pos[i])>SERVO_TRAVEL_LIMIT_COUNTS ||
               std::abs(delta)>travel_budget[coarse]-travel_[i][coarse]) {within_limits=false;break;}
            next[i]=goal;move=true;
        }
        if(move && within_limits) {
            Feedback candidate=feedback;
            std::copy_n(next,4,candidate.pos); // Include outstanding goal-to-encoder error.
            const auto predicted=estimatePose(params,zero_,candidate,estimate.pose,now);
            if(predicted.valid && poseWithin(predicted.pose,params,.9f)) {
                for(unsigned i=0;i<4;++i) {
                    const int32_t delta=next[i]-step_.goal[i];
                    travel_[i][coarse]+=std::abs(delta);
                    if(delta)previous_direction_[i]=1;
                    step_.goal[i]=next[i];
                }
                step_.write=true;step_.axis=last_axis_=255;phase_=coarse;
                waiting_=true;settle_timer_started_=false;
                tracking_still_=tracking_band_=false;
            }
            // At most one extra FK evaluation in this tick. If the combined
            // approach is unsuitable, normal small-step search resumes later.
            return step_;
        }
    }

    bool needs_adjustment=false;
    for(unsigned i=0;i<4;++i)
        needs_adjustment |= load_mean[i]<params.recover_low || load_mean[i]>params.recover_high;
    for (;search_axis_<4;++search_axis_,search_amount_=24) {
        const unsigned i=(cursor_+search_axis_)%4;
        const float load=load_mean[i];
        if (load >= params.recover_low && load <= params.recover_high) continue;
        tracking_band_ = false;
        const int direction = load < params.recover_low ? 1 : -1;
        const float distance = direction>0 ? params.recover_low-load : load-params.recover_high;
        const unsigned phase = distance>20 ? coarse : fine;
        const unsigned remaining=travel_budget[phase]-travel_[i][phase];
        if (remaining<2) return fail(Fault::CAL_STEPS,i);
        const bool reversed = direction == -previous_direction_[i];
        int amount = phase==coarse ? 24 : (reversed && distance<=4 ? 2 : 4);
        int32_t next = step_.goal[i]-params.length_sign[i]*direction*amount;
        if (std::abs(next-zero_.pos[i]) >= params.comp_max_counts ||
            std::abs(next-zero_.pos[i]) > SERVO_TRAVEL_LIMIT_COUNTS ||
            std::abs(next) > SERVO_MULTI_MAX_COUNTS) return fail(Fault::CAL_TRAVEL,i);

        // Predict against the fixed ZERO, with a 10% margin inside the
        // configurable commissioning envelope. Smaller steps remain available.
        // At most one extra FK evaluation per control tick. Continue the
        // search next tick using fresh feedback, without issuing a move.
        amount=std::min({amount,int(search_amount_),int(remaining)});
        next=step_.goal[i]-params.length_sign[i]*direction*amount;
        Feedback candidate=feedback;
        candidate.pos[i]=next; // Include outstanding goal-to-encoder error.
        const auto predicted=estimatePose(params,zero_,candidate,estimate.pose,now);
        if(!predicted.valid || !poseWithin(predicted.pose,params,.9f)) {
            if(amount>2)search_amount_=std::max(2,amount/2);
            else {++search_axis_;search_amount_=24;}
            if(search_axis_==4)return fail(Fault::CAL_POSE);
            return step_;
        }
        // Another out-of-band cable can counter the present imbalance.
        search_axis_=0;search_amount_=24;
        step_.write = true;
        step_.goal[i] = next;
        step_.axis = last_axis_ = i;
        phase_ = phase;
        travel_[i][phase]+=amount;
        previous_direction_[i] = direction;
        cursor_ = (i+1)%4;
        waiting_ = true;
        settle_timer_started_=false;
        tracking_still_ = false;
        return step_;
    }
    if(needs_adjustment)return fail(Fault::CAL_POSE);
    search_axis_=0;search_amount_=24;
    if (!tracking_band_) {
        tracking_band_ = true;
        band_start_us_ = now;
        load_samples_ = 0;
        std::fill_n(load_sum_,4,0u);
    }
    for (unsigned i=0;i<4;++i) load_sum_[i] += uint32_t(std::lround(load_mean[i]));
    ++load_samples_;
    if (now-band_start_us_ < band_time_us) return step_;

    // Require an observation after the last write and near the end of dwell.
    if (estimate.time_us < band_start_us_ || estimate.time_us > now ||
        now-estimate.time_us > 2*1000000u/std::max(1u,params.estimator_hz))
        return fail(Fault::MODEL);

    for (unsigned i=0;i<4;++i) {
        trial_.goal[i] = step_.goal[i];
        trial_.pos[i] = feedback.pos[i];
        trial_.error[i] = trial_.goal[i] - trial_.pos[i];
        trial_.c0_mm[i] = -params.length_sign[i] * (trial_.goal[i] - zero_.pos[i])
                        * (two_pi * params.winch_radius / SERVO_COUNTS_PER_REV);
        trial_.load[i] = float(load_sum_[i])/load_samples_;
    }
    trial_.pose = estimate.pose;
    trial_.time_us = now;
    trial_.valid = step_.complete = true;
    return step_;
}

} // namespace rt
