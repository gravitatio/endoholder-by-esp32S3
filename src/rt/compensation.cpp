#include "rt/compensation.h"
#include "project_config.h"
#include <algorithm>
#include <cmath>

namespace rt {

bool lengthRatio(float span,float span0,float fixed,float& output) {
    if (!(span>0 && span0>0 && fixed>=0)) return false;
    const float ratio=(span+fixed)/(span0+fixed);
    if (!std::isfinite(ratio) || ratio<=0) return false;
    output=ratio;
    return true;
}

void Compensation::reset(const CalibrationData& cal) {
    *this = Compensation{};
    cal_ = cal;
}

void Compensation::clearConfirmation() {
    std::fill_n(below_us_,4,0);
    std::fill_n(above_us_,4,0);
    std::fill_n(below_,4,false);
    std::fill_n(above_,4,false);
    std::fill_n(overload_us_,4,0);
    std::fill_n(overload_,4,false);
    high_mask_=0;
}

void Compensation::observe(uint64_t now,const Feedback& fb,const Params& p) {
    uint8_t fresh=0;
    for (unsigned i=0;i<4;++i) {
        const uint8_t bit=1u<<i;
        const uint64_t timestamp=fb.sample_us[i];
        const uint64_t max_age=uint64_t(p.feedback_age_ms)*1000;
        if (!(fb.fresh_mask&bit) || timestamp>now || now-timestamp>max_age ||
            ((seeded_&bit) && timestamp<=last_sample_us_[i])) {
            if ((seeded_&bit) && now-last_sample_us_[i]>=max_age) {
                below_[i]=above_[i]=overload_[i]=false;
                above_us_[i]=below_us_[i]=overload_us_[i]=0;
                high_mask_ &= ~bit;
            }
            continue;
        }
        fresh |= bit;
        const uint64_t interval=timestamp-last_sample_us_[i];
        const bool consecutive=(seeded_&bit) && (previous_fresh_&bit) && interval<=max_age;
        if (!(seeded_&bit) || interval>max_age) {
            filtered_[i]=fb.abs_load[i];
            above_us_[i]=below_us_[i]=overload_us_[i]=0;
            below_[i]=above_[i]=overload_[i]=false;
        } else {
            const float dt=float(interval)*1.e-6f;
            const float weight=dt/(dt+.001f*p.filter_tau_ms);
            filtered_[i] += weight*(float(fb.abs_load[i])-filtered_[i]);
        }
        seeded_ |= bit;
        last_sample_us_[i]=timestamp;
        const float load=filtered_[i];
        const bool low=load<p.tension_low, high=load>p.tension_high;
        const bool overload=load>p.load_high;
        below_us_[i]=low && below_[i] ? below_us_[i]+(consecutive?interval:0) : 0;
        above_us_[i]=high && above_[i] ? above_us_[i]+(consecutive?interval:0) : 0;
        overload_us_[i]=overload && overload_[i] ? overload_us_[i]+(consecutive?interval:0) : 0;
        below_[i]=low;
        above_[i]=high;
        overload_[i]=overload;
        const uint64_t confirm=uint64_t(p.confirm_ms)*1000;
        high_mask_ &= ~bit;
        if (overload && overload_us_[i]>=confirm) high_mask_ |= bit;
        auto& state=states_[i];
        if (state==LearnState::MONITOR) {
            if (low && below_us_[i]>=confirm) state=LearnState::TIGHTEN;
            else if (high && above_us_[i]>=confirm) state=LearnState::RELEASE;
            if (state!=LearnState::MONITOR) window_alpha_[i]=std::abs(alpha_[i]);
        } else if (load>=p.tension_recover_low && load<=p.tension_recover_high) {
            state=LearnState::MONITOR;
        } else {
            // Preserve the activation-window basis across overshoot/reversal.
            state=load<p.tension_recover_low ? LearnState::TIGHTEN : LearnState::RELEASE;
        }
    }
    previous_fresh_=fresh;
}

CompCandidate Compensation::propose(float dt,bool allowed,const Params& p,const float ratio[4]) const {
    CompCandidate candidate;
    std::copy_n(alpha_,4,candidate.alpha);
    if (!allowed || !cal_.valid || previous_fresh_!=15 || !(dt>0 && std::isfinite(dt))) return candidate;
    const float counts_per_mm=SERVO_COUNTS_PER_REV/(6.28318530718f*p.winch_radius);
    for (unsigned i=0;i<4;++i) {
        if (states_[i]==LearnState::MONITOR) continue;
        candidate.axis=i;
        const float scale=ratio ? ratio[i] : 1.f;
        const float basis=cal_.c0_mm[i] * counts_per_mm * scale;
        if (!std::isfinite(basis) || !(scale>0)) { candidate.fault=Fault::MODEL; return candidate; }
        if (std::abs(basis)<.5f || window_alpha_[i]<1.e-7f) {
            candidate.fault=Fault::RECALIBRATE;
            return candidate;
        }
        // Refer the percentage to the start of this recovery window. Scaling
        // by the shrinking instantaneous |c| would asymptotically stall at 0.
        const float rate=std::min(p.comp_rate_counts,p.comp_step_frac*window_alpha_[i]*std::abs(basis));
        const int direction=states_[i]==LearnState::TIGHTEN ? 1 : -1;
        const float next=alpha_[i]+direction*rate*dt/basis;
        const float cap=p.comp_max_counts/std::abs(basis);
        const float lo=std::max(-cap,p.alpha_min), hi=std::min(cap,p.alpha_max);
        if (lo>hi || alpha_[i]<lo || alpha_[i]>hi) { candidate.fault=Fault::COMP_LIMIT; return candidate; }
        candidate.alpha[i]=std::clamp(next,lo,hi);
        if (candidate.alpha[i]==alpha_[i]) { candidate.fault=Fault::COMP_LIMIT; return candidate; }
    }
    candidate.axis=255;
    return candidate;
}

void Compensation::commit(const CompCandidate& candidate) {
    if (candidate.fault==Fault::NONE) std::copy_n(candidate.alpha,4,alpha_);
}

void Compensation::values(float mm[4],const float ratio[4],const CompCandidate* c) const {
    for (unsigned i=0;i<4;++i) {
        const float a=c ? c->alpha[i] : alpha_[i];
        mm[i]=cal_.valid ? a*cal_.c0_mm[i]*(ratio?ratio[i]:1.f) : 0.f;
    }
}

} // namespace rt
