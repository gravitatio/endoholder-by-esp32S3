#include "rt/telemetry.h"
#include <cstdarg>
#include <cstdio>

namespace rt {
namespace {
class Line {
public:
    Line(char* dest, size_t size) : dest_(dest), size_(size), ok_(size && dest) {}
    void add(const char* fmt, ...) {
        if (!ok_) return;
        va_list args;
        va_start(args, fmt);
        int n = std::vsnprintf(dest_ + used_, size_ - used_, fmt, args);
        va_end(args);
        if (n < 0 || size_t(n) >= size_ - used_) { ok_ = false; return; }
        used_ += size_t(n);
    }
    template<class T> void integers(const char* key,const T (&v)[4]) {
        add(",%s=%ld/%ld/%ld/%ld",key,long(v[0]),long(v[1]),long(v[2]),long(v[3]));
    }
    void floats(const char* key,const float (&v)[4]) {
        add(",%s=%.4g/%.4g/%.4g/%.4g",key,v[0],v[1],v[2],v[3]);
    }
    void pose(const char* key,const Pose& q,bool valid) {
        if (valid) add(",%s=%.5g/%.5g/%.5g",key,q.x_mm,q.y_mm,q.yaw_deg);
        else add(",%s=?",key);
    }
    bool ok() const { return ok_; }
private:
    char* dest_; size_t size_,used_=0; bool ok_;
};
const char* learnName(LearnState s) {
    switch(s) { case LearnState::TIGHTEN: return "TIGHTEN"; case LearnState::RELEASE: return "RELEASE"; default: return "MONITOR"; }
}
const char* freezeName(FreezeReason s) {
    static const char* const names[]={"NONE","MOVING","ACCEL","STALE","MODE","LIMIT"};
    return unsigned(s)<6 ? names[unsigned(s)] : "?";
}
}
bool stateLine(const Snapshot& s,char* out,size_t cap) {
    Line l(out,cap);
    l.add("STATE,%lu,boot=%lu,session=%lu,t_us=%llu,state=%s,zero_valid=%d,cal_valid=%d,pose_valid=%d",
        (unsigned long)s.sample_id,(unsigned long)s.boot,(unsigned long)s.session,
        (unsigned long long)s.time_us,stateName(s.state),s.zero_valid,s.cal_valid,s.estimate.valid);
    l.add(",rx_seq=%lu,applied_seq=%lu",(unsigned long)s.rx_seq,(unsigned long)s.applied_seq);
    l.pose("q_target",s.q_target,s.has_target); l.pose("q_ref",s.q_ref,s.zero_valid);
    l.pose("q_est",s.estimate.pose,s.estimate.valid);
    l.add(",heartbeat_age_ms=%llu,target_age_ms=",(unsigned long long)s.heartbeat_age_ms);
    if(s.has_target) l.add("%llu",(unsigned long long)s.target_age_ms); else l.add("?");
    l.add(",paused=%d,param_rev=%lu,fault=%s,fault_latched=%d,reset_allowed=%d,load_pause=%d,pause_reason=%s,step_running=%d,step_position=%ld",
        s.state==State::PAUSED,(unsigned long)s.param_rev,faultName(s.fault),s.state==State::FAULT,s.reset_allowed,s.load_pause,
        s.pause_reason[0]?s.pause_reason:"NONE",s.step_running,long(s.step_position));
    return l.ok();
}
bool cableLine(const Snapshot& s,char* out,size_t cap) {
    Line l(out,cap); const auto& f=s.feedback;
    l.add("CABLE,%lu",(unsigned long)s.sample_id);
    l.integers("p",f.pos); l.integers("goal",s.goal); l.integers("speed",f.speed);
    l.integers("signed_load",f.signed_load); l.integers("load",f.abs_load);
    l.floats("load_filtered",s.filtered); l.floats("alpha",s.alpha); l.floats("comp_mm",s.comp_mm);
    l.add(",learn_state=%s/%s/%s/%s",learnName(s.learn_state[0]),learnName(s.learn_state[1]),learnName(s.learn_state[2]),learnName(s.learn_state[3]));
    l.integers("learn_allowed",s.learn_allowed);
    l.add(",freeze_reason=%s/%s/%s/%s",freezeName(s.freeze_reason[0]),freezeName(s.freeze_reason[1]),freezeName(s.freeze_reason[2]),freezeName(s.freeze_reason[3]));
    l.add(",fresh_mask=%u,age_ms=",unsigned(f.fresh_mask));
    for(unsigned i=0;i<4;i++) {
        if(i) l.add("/");
        if(f.sample_us[i] && f.sample_us[i]<=s.time_us) l.add("%llu",(unsigned long long)((s.time_us-f.sample_us[i])/1000)); else l.add("?");
    }
    l.integers("voltage",f.voltage); l.integers("temp",f.temp); l.integers("status",f.status); l.integers("moving",f.moving);
    const auto& t=s.timing;
    l.add(",read_us=%u,calc_us=%u,write_us=%u,cycle_us=%u,max_cycle_us=%u,lateness_us=%u,deadline_miss=%u,estimator_us=%u,max_estimator_us=%u",
          unsigned(t.read_us),unsigned(t.calc_us),unsigned(t.write_us),unsigned(t.cycle_us),unsigned(t.max_cycle_us),unsigned(t.lateness_us),unsigned(t.deadline_miss),unsigned(t.estimator_us),unsigned(t.max_estimator_us));
    l.add(",telemetry_drop=%u,event_drop=%u,superseded=%u",unsigned(s.telemetry_drop),unsigned(s.event_drop),unsigned(s.superseded));
    return l.ok();
}
bool calLine(uint32_t seq,const CalibrationData& c,unsigned i,char* out,size_t cap) {
    if(!c.valid || i>=4) return false;
    Line l(out,cap);
    l.add("CAL,%lu,rev=%lu,axis=%u,c0_mm=%.6g,g_cal=%ld,p_cal=%ld,load=%.5g,t_us=%llu",
        (unsigned long)seq,(unsigned long)c.revision,i+1,c.c0_mm[i],long(c.goal[i]),long(c.pos[i]),
        c.load[i],(unsigned long long)c.time_us);
    return l.ok();
}
}
