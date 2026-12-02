#include "rt/config.h"
#include "rt/model.h"
#include "rt/protocol.h"
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <cstring>

namespace rt {
namespace {
enum class Format { Float, Unsigned, Flag, Signs, Lengths };
enum class Access { Hot, Stopped, Geometry };
struct Field { const char* name; size_t offset; Format type; Access access; };
#define F(k,t,a) {#k,offsetof(Params,k),Format::t,Access::a}
constexpr Field fields[]={
    F(vmax_xy,Float,Hot), F(amax_xy,Float,Hot), F(vmax_yaw,Float,Hot), F(amax_yaw,Float,Hot),
    F(vmax_count,Float,Hot), F(amax_count,Float,Hot),
    F(load_low,Float,Hot), F(load_target,Float,Hot), F(load_high,Float,Hot),
    F(recover_low,Float,Hot), F(recover_high,Float,Hot),
    F(filter_tau_ms,Unsigned,Hot), F(confirm_ms,Unsigned,Hot), F(settle_ms,Unsigned,Hot),
    F(alpha_min,Float,Hot), F(alpha_max,Float,Hot), F(comp_step_frac,Float,Hot),
    F(comp_rate_counts,Float,Hot), F(comp_max_counts,Float,Hot), F(telemetry_hz,Unsigned,Hot),
    F(learn_while_moving,Flag,Hot),
    F(control_hz,Unsigned,Stopped), F(estimator_hz,Unsigned,Stopped), F(learn_hz,Unsigned,Stopped),
    F(run_radius_mm,Float,Stopped), F(run_yaw_limit_deg,Float,Stopped),
    F(model_R,Float,Geometry), F(model_r,Float,Geometry), F(model_h,Float,Geometry),
    F(model_L,Float,Geometry), F(yaw_radius,Float,Geometry), F(winch_radius,Float,Geometry),
    F(length_sign,Signs,Geometry), F(Lfixed,Lengths,Geometry),
    F(hard_load,Float,Stopped), F(instant_load,Float,Stopped),
    F(hard_confirm_ms,Unsigned,Stopped), F(feedback_age_ms,Unsigned,Stopped),
    F(heartbeat_ms,Unsigned,Stopped), F(target_ttl_ms,Unsigned,Stopped),
    F(home_vmax_xy,Float,Stopped), F(home_vmax_yaw,Float,Stopped), F(home_vmax_count,Float,Stopped),
    F(calibration_timeout_ms,Unsigned,Stopped), F(recovery_timeout_ms,Unsigned,Stopped),
    // Append fields to preserve the schema-1 storage prefix.
    F(calibration_xy_mm,Float,Stopped), F(calibration_yaw_deg,Float,Stopped),
    F(calibration_settle_ms,Unsigned,Stopped),
    F(calibration_wait_ms,Unsigned,Stopped), F(calibration_speed_limit,Unsigned,Stopped),
    F(calibration_pos_counts,Unsigned,Stopped),
    F(tension_low,Float,Hot), F(tension_high,Float,Hot),
    F(tension_recover_low,Float,Hot), F(tension_recover_high,Float,Hot)
};
#undef F
static_assert(sizeof(fields)/sizeof(fields[0])<=64,"duplicate-key mask too small");

template<class T> T& member(Params& p,const Field& f) {
    return *reinterpret_cast<T*>(reinterpret_cast<unsigned char*>(&p)+f.offset);
}
template<class T> const T& member(const Params& p,const Field& f) {
    return *reinterpret_cast<const T*>(reinterpret_cast<const unsigned char*>(&p)+f.offset);
}
const char* parseValue(Params& p,const Field& f,char* s) {
    if (f.type==Format::Float) return wire::floatField(s,member<float>(p,f)) ? nullptr:"INVALID_NUMBER";
    if (f.type==Format::Unsigned) return wire::uint32Field(s,member<uint32_t>(p,f)) ? nullptr:"INVALID_NUMBER";
    if (f.type==Format::Flag) {
        if (std::strcmp(s,"0") && std::strcmp(s,"1")) return "INVALID_CONFIG";
        member<bool>(p,f)=s[0]=='1';
        return nullptr;
    }
    for (unsigned i=0;i<4;++i) {
        char* slash=std::strchr(s,'/');
        if ((slash!=nullptr)!=(i<3)) return "PARSE";
        if (slash) *slash=0;
        if (!*s) return "PARSE";
        if (f.type==Format::Signs) {
            int32_t n=0;
            if (!wire::int32Field(s,n)) return "INVALID_NUMBER";
            if (n!=1 && n!=-1) return "INVALID_CONFIG";
            p.length_sign[i]=int8_t(n);
        } else if (!wire::floatField(s,p.Lfixed[i])) return "INVALID_NUMBER";
        if (slash) s=slash+1;
    }
    return nullptr;
}
bool positive(float v){return std::isfinite(v) && v>0;}
bool fitsPose(const Params& p,const Pose& q) {
    return std::hypot(q.x_mm,q.y_mm)<=p.run_radius_mm &&
           std::hypot(q.x_mm,q.y_mm)<=geometry(p).rhoMax() &&
           std::fabs(q.x_mm)+std::fabs(q.y_mm)<=MOVE_WORKSPACE_HALF_DIAGONAL_MM &&
           std::fabs(q.yaw_deg)<=p.run_yaw_limit_deg;
}
bool geometryChanged(const Params& a,const Params& b) {
    for(const Field& f:fields) {
        if(f.access!=Access::Geometry) continue;
        if(f.type==Format::Float && member<float>(a,f)!=member<float>(b,f)) return true;
    }
    return std::memcmp(a.length_sign,b.length_sign,sizeof(a.length_sign))!=0 ||
           std::memcmp(a.Lfixed,b.Lfixed,sizeof(a.Lfixed))!=0;
}
}
size_t paramCount(){ return sizeof(fields)/sizeof(fields[0]); }
bool formatParam(const Params& p,size_t index,char* out,size_t cap) {
    if (index>=paramCount() || !out || !cap) return false;
    const auto& f=fields[index];
    int written=0;
    switch(f.type) {
    case Format::Float: written=std::snprintf(out,cap,"%s=%.9g",f.name,double(member<float>(p,f))); break;
    case Format::Unsigned: written=std::snprintf(out,cap,"%s=%lu",f.name,(unsigned long)member<uint32_t>(p,f)); break;
    case Format::Flag: written=std::snprintf(out,cap,"%s=%d",f.name,int(member<bool>(p,f))); break;
    case Format::Signs: written=std::snprintf(out,cap,"%s=%d/%d/%d/%d",f.name,p.length_sign[0],p.length_sign[1],p.length_sign[2],p.length_sign[3]); break;
    case Format::Lengths: written=std::snprintf(out,cap,"%s=%.9g/%.9g/%.9g/%.9g",f.name,double(p.Lfixed[0]),double(p.Lfixed[1]),double(p.Lfixed[2]),double(p.Lfixed[3])); break;
    }
    return written>=0 && size_t(written)<cap;
}
const char* validateParams(const Params& p,const float* comp_counts) {
    constexpr const char* bad="INVALID_CONFIG";
    for (const Field& f:fields)
        if (f.type==Format::Float && !std::isfinite(member<float>(p,f))) return bad;
    if (!positive(p.vmax_xy) || !positive(p.amax_xy) || !positive(p.vmax_yaw) || !positive(p.amax_yaw) ||
        !positive(p.vmax_count) || !positive(p.amax_count) || !positive(p.home_vmax_xy) ||
        !positive(p.home_vmax_yaw) || !positive(p.home_vmax_count) ||
        p.vmax_count>32767*SERVO_COUNTS_PER_SPEED_UNIT || p.home_vmax_count>32767*SERVO_COUNTS_PER_SPEED_UNIT) return bad;
    if (!(p.load_low>=0 && p.load_low<p.recover_low && p.recover_low<=p.load_target &&
          p.load_target<=p.recover_high && p.recover_high<p.load_high && p.load_high<p.hard_load &&
          p.hard_load<=p.instant_load && p.instant_load<=1023)) return bad;
    if (!(p.tension_low>=0 && p.tension_low<p.tension_recover_low &&
          p.tension_recover_low<=p.load_target && p.load_target<=p.tension_recover_high &&
          p.tension_recover_high<p.tension_high && p.tension_high<=p.load_high)) return bad;
    if (!(p.alpha_min<0 && p.alpha_max>=1 && positive(p.comp_step_frac) && p.comp_step_frac<=1 &&
          positive(p.comp_rate_counts) && positive(p.comp_max_counts) && p.comp_max_counts<=SERVO_MULTI_MAX_COUNTS)) return bad;
    if (!(p.control_hz==50 || p.control_hz==100 || p.control_hz==200) ||
        (p.telemetry_hz!=10 && p.telemetry_hz!=20) ||
        p.estimator_hz==0 || p.estimator_hz>p.control_hz || p.learn_hz==0 || p.learn_hz>p.control_hz) return bad;
    if (!p.filter_tau_ms || !p.confirm_ms || !p.settle_ms || !p.hard_confirm_ms ||
        p.feedback_age_ms<1000u/p.control_hz || !p.heartbeat_ms ||
        p.target_ttl_ms<50 || p.target_ttl_ms>2000 || !p.calibration_timeout_ms || !p.recovery_timeout_ms) return bad;
    if (!geometry(p).valid() || !positive(p.winch_radius) || !positive(p.yaw_radius) ||
        !positive(p.run_radius_mm) || !(p.run_radius_mm<=geometry(p).rhoMax()) ||
        !positive(p.run_yaw_limit_deg) || p.run_yaw_limit_deg>270) return bad;
    if(!positive(p.calibration_xy_mm) || p.calibration_xy_mm>20 ||
       !positive(p.calibration_yaw_deg) || p.calibration_yaw_deg>45 ||
       p.calibration_settle_ms<50 || p.calibration_settle_ms>2000 ||
       p.calibration_timeout_ms<2*(p.calibration_settle_ms+500)) return bad;
    if(p.calibration_wait_ms<250 || p.calibration_wait_ms>10000 ||
       p.calibration_wait_ms<std::max(p.settle_ms,p.calibration_settle_ms) ||
       p.calibration_speed_limit>1000 || p.calibration_pos_counts<1 || p.calibration_pos_counts>100) return bad;
    const double seconds=p.recovery_timeout_ms/1000.;
    const double k=countsPerMm(p);
    if(!std::isfinite(k) || p.comp_max_counts*1.5/p.comp_rate_counts>seconds) return bad;
    for(unsigned i=0;i<4;++i) {
        if ((p.length_sign[i]!=-1 && p.length_sign[i]!=1) ||
            !std::isfinite(p.Lfixed[i]) || p.Lfixed[i]<0) return bad;
        // Before calibration use the 1 mm commissioning example. A calibrated zero
        // channel cannot learn multiplicatively and is supervised by the controller.
        const double magnitude=comp_counts ? std::fabs(comp_counts[i]) : k;
        if (!std::isfinite(magnitude) || (comp_counts && magnitude>p.comp_max_counts)) return bad;
        if (magnitude && std::min<double>(p.comp_step_frac*magnitude,p.comp_rate_counts)*seconds<100) return bad;
    }
    return nullptr;
}
const char* updateParams(const Params& old,uint32_t base_revision,const char* assignments,
                         const ParamContext& ctx,Params& out,bool& invalidate_zero) {
    if (old.revision!=base_revision) return "INVALID_CONFIG";
    bool stopped=stoppedState(ctx.state);
    if (!stopped && ctx.state!=State::RUN && ctx.state!=State::PAUSED) return "NOT_RUNNING";
    if (!assignments || !assignments[0]) return "PARSE";
    if (std::strlen(assignments)>RxMax) return "LINE_TOO_LONG";
    Params candidate=old;
    uint64_t seen=0;
    char buffer[RxMax+1]; std::strcpy(buffer,assignments);
    char* key=buffer;
    while (key) {
        char* comma=std::strchr(key,',');
        if (comma) *comma++=0;
        char* value=std::strchr(key,'=');
        if (!value || value==key || !value[1] || std::strchr(value+1,'=')) return "PARSE";
        *value++=0;
        size_t idx=0;
        while(idx<paramCount() && std::strcmp(fields[idx].name,key)) ++idx;
        if (idx==paramCount() || (seen & (uint64_t(1)<<idx))) return "INVALID_CONFIG";
        const Field& f=fields[idx];
        if (!stopped && f.access!=Access::Hot) return "NOT_RUNNING";
        if (const char* err=parseValue(candidate,f,value)) return err;
        seen|=uint64_t(1)<<idx;
        key=comma;
    }
    if (candidate.control_hz==200 && old.control_hz!=200 && !ctx.allow_200hz) return "INVALID_CONFIG";
    const bool reset=geometryChanged(old,candidate);
    if (const char* err=validateParams(candidate,reset ? nullptr : ctx.comp_counts)) return err;
    if (!reset && ctx.alpha)
        for(unsigned i=0;i<4;++i)
            if(!(candidate.alpha_min<=ctx.alpha[i] && ctx.alpha[i]<=candidate.alpha_max)) return "INVALID_CONFIG";
    if(ctx.current && (reset || candidate.run_radius_mm<old.run_radius_mm ||
       candidate.run_yaw_limit_deg<old.run_yaw_limit_deg) && !fitsPose(candidate,*ctx.current))
        return "CURRENT_POSE_OUTSIDE";
    candidate.revision=old.revision+1;
    out=candidate; invalidate_zero=reset;
    return nullptr;
}

// Storage schema uses one 32-bit word per scalar, including bool and every
// array element. It has no C++ object padding or ABI-dependent bool encoding.
namespace storage_detail {
size_t payloadWords(){return paramCount()+6;}
void pack(const Params& p,uint32_t* words) {
    for (const auto& f:fields) switch(f.type) {
    case Format::Float: std::memcpy(words++,&member<float>(p,f),4); break;
    case Format::Unsigned: *words++=member<uint32_t>(p,f); break;
    case Format::Flag: *words++=member<bool>(p,f)?1:0; break;
    case Format::Signs: for(auto n:p.length_sign) *words++=n==1?1u:0xffffffffu; break;
    case Format::Lengths: for(const float& n:p.Lfixed) std::memcpy(words++,&n,4); break;
    }
}
bool unpack(const uint32_t* words,Params& p,size_t count) {
    const uint32_t* end=words+count;
    for (const auto& f:fields) {
    if(words==end)return true; // Missing appended fields retain their defaults.
    const size_t width=(f.type==Format::Signs || f.type==Format::Lengths)?4:1;
    if(size_t(end-words)<width)return false;
    switch(f.type) {
    case Format::Float: std::memcpy(&member<float>(p,f),words++,4); break;
    case Format::Unsigned: member<uint32_t>(p,f)=*words++; break;
    case Format::Flag:
        if(*words>1) return false;
        member<bool>(p,f)=*words++!=0; break;
    case Format::Signs:
        for(auto& n:p.length_sign) {
            if(*words!=1 && *words!=0xffffffffu) return false;
            n=*words++==1?1:-1;
        }
        break;
    case Format::Lengths: for(float& n:p.Lfixed) std::memcpy(&n,words++,4); break;
    }
    }
    return words==end;
}
}
}
