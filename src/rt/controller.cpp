#include "rt/controller.h"
#include "rt/model.h"
#include "device_math.h"
#include <algorithm>
#include <cmath>
#include <cstring>
namespace rt {
const char* stateName(State s) {
    static const char* names[]={"IDLE","HOMING","CALIBRATING","RUN","PAUSED","STOPPING","HOLD","FAULT","DEBUG"};
    return names[unsigned(s)];
}
const char* faultName(Fault f) {
    static const char* names[]={"NONE","FEEDBACK_LOST","HARD_LOAD","DEVICE","COUNT_JUMP","COUNT_LIMIT","TRACKING","MODEL","POSE_ERROR","COMP_LIMIT","RECALIBRATE","CAL_TIMEOUT","CAL_STEPS","CAL_TRAVEL","CAL_POSE","CAL_SETTLE","LOAD_RECOVERY_TIMEOUT","DEADLINE","ESTOP","BUS_CONFIG","WRITE_FAILED"};
    return names[unsigned(f)];
}
namespace {
float xy(Pose q) { return std::hypot(q.x_mm,q.y_mm); }
float distance(Pose a,Pose b) { return std::hypot(a.x_mm-b.x_mm,a.y_mm-b.y_mm); }
void copyPoseCounts(const Feedback& f,float out[4]) { for(int i=0;i<4;i++) out[i]=float(f.pos[i]); }
}
const char* Controller::heartbeat(uint32_t s,uint64_t now) {
    if(!s || s!=snap_.session || !sessionState(snap_.state)) return "NOT_RUNNING";
    if(now<heartbeat_us_ || now-heartbeat_us_>=uint64_t(params_.heartbeat_ms)*1000) return "NOT_READY";
    heartbeat_us_=now; return nullptr;
}
void Controller::debugExited() {
    zero_.valid=cal_.valid=target_valid_=false; snap_.session=0; snap_.state=State::IDLE;
    compensation_.reset({}); stillness_.reset(); safety_.reset(); estimate_us_=0;
    snap_.estimate={}; snap_.load_pause=false; snap_.fault=Fault::NONE;
}
void Controller::stop(TickOutput& out,const char* why) {
    out.stop_stepper=true; out.start_feed=false; target_valid_=false; snap_.has_target=false; snap_.session=0;
    snap_.load_pause=false; load_channels_=0; motion_gate_us_=0;
    std::strncpy(snap_.pause_reason,why,sizeof(snap_.pause_reason)-1);
    comp_window_remaining_=0;
    if(snap_.state==State::FAULT || stoppedState(snap_.state)) return;
    if(snap_.state==State::CALIBRATING) {
        cal_stopping_=true; snap_.state=State::STOPPING; cal_slewing_=false;
    } else snap_.state=trajectory_.atRest()?State::HOLD:State::STOPPING;
}
void Controller::fault(Fault reason,uint8_t axis,TickOutput& out) {
    if(reason==Fault::COUNT_JUMP) {zero_.valid=cal_.valid=false;snap_.estimate.valid=false;}
    out.start_feed=false;out.torque=out.torque==1?-1:out.torque;
    if(snap_.state==State::FAULT) { out.stop_stepper=true; return; }
    fault_record_={};fault_record_.reason=reason;fault_record_.axis=axis;fault_record_.at_fault=snap_;
    snap_.fault=reason; snap_.state=State::FAULT; snap_.session=0;
    snap_.load_pause=false;target_valid_=false;out.stop_stepper=true;out.write=false;
    comp_window_remaining_=0;
    cal_stopping_=false;
    float resetCounts[4];for(int i=0;i<4;i++)resetCounts[i]=float(snap_.goal[i]);
    trajectory_.reset(trajectory_.pose(),resetCounts);
    if(reason!=Fault::FEEDBACK_LOST && fresh(snap_.feedback,snap_.time_us,params_)) {
        float g[4],r[4]={};copyPoseCounts(snap_.feedback,g);writeGoals(g,r,out);
        fault_record_.hold_sent=out.write;
    }
}
void Controller::writeGoals(const float g[4],const float rates[4],TickOutput& out) {
    // Validate the vector before changing any actuator output. Final integer rounding only.
    for(int i=0;i<4;i++) {
        if(!std::isfinite(g[i]) || std::abs(g[i])>30719 ||
            (zero_.valid && std::abs(g[i]-zero_.pos[i])>SERVO_TRAVEL_LIMIT_COUNTS)) {
            out.write=false;pending_fault_=Fault::COUNT_LIMIT;return;
        }
    }
    out.write=true;
    for(int i=0;i<4;i++) {
        out.goal[i]=int16_t(std::lround(g[i]));snap_.goal[i]=out.goal[i];
        // A near point still needs a nonzero speed when its fractional rate is zero.
        out.speed[i]=dmath::speedRegFromCountsPerSecond(std::max(1.0f,std::abs(rates[i])));
        out.acceleration[i]=0;
    }
}
void Controller::command(const Command& c,const TickInput& in,bool still,TickOutput& out) {
    const bool good=fresh(in.feedback,in.now_us,params_);
    auto reject=[&](const char* e){command_error_=e;};
    if(snap_.state==State::FAULT && c.kind!=Kind::STOP && c.kind!=Kind::RESET && c.kind!=Kind::STATUS &&
       c.kind!=Kind::HELLO && !(c.kind==Kind::TORQUE && c.value==0)) { reject("FAULT_LATCHED");return; }
    switch(c.kind) {
    case Kind::ZERO: {
        if(!stoppedState(snap_.state)) {reject("NOT_RUNNING");break;}
        if(!good) {reject("NO_FEEDBACK");break;}
        if(!still) {reject("BUSY");break;}
        Zero z; z.valid=model(params_).inverse({0,0,0},z.length);
        if(!z.valid) {reject("INVALID_CONFIG");break;}
        for(int i=0;i<4;i++) z.pos[i]=in.feedback.pos[i];
        zero_=z;cal_.valid=false;target_valid_=false;snap_.session=0;snap_.estimate={};
        snap_.q_ref={};snap_.q_target={};snap_.velocity={};
        compensation_.reset({});float g[4];copyPoseCounts(in.feedback,g);trajectory_.reset({},g);
        for(int i=0;i<4;i++) snap_.goal[i]=in.feedback.pos[i];
        estimate_us_=0;out.write=false;break;
    }
    case Kind::START: {
        if(!stoppedState(snap_.state)) {reject("BUSY");break;}
        if(!zero_.valid || !in.bus_ready) {reject("NOT_READY");break;}
        if(!good) {reject("NO_FEEDBACK");break;}
        if(!still) {reject("BUSY");break;}
        const bool prepared=cal_.valid;
        float comp[4],mapped[4],current[4];compensation_.values(comp);
        auto e=estimatePose(params_,zero_,in.feedback,snap_.q_ref,in.now_us);
        if(!e.valid) {reject("NOT_READY");break;}
        Pose q=e.pose;
        if(prepared) {
            // STOP/heartbeat/fault RESET end a session, not this boot's CAL.
            // Keep the stopped reference when feedback still tracks it; raw
            // encoder FK includes tension and must not redefine the reference.
            q=trajectory_.pose();
            if(!goalCounts(params_,zero_,q,comp,mapped)) {reject("NOT_READY");break;}
            bool tracking=true;
            for(int i=0;i<4;i++) if(std::abs(in.feedback.pos[i]+cal_.error[i]-mapped[i])>20) tracking=false;
            if(!tracking) {
                float ratio[4];
                if(!compensationRatios(params_,q,ratio)) {reject("NOT_READY");break;}
                Feedback geometric=in.feedback;
                for(int i=0;i<4;i++) geometric.pos[i]+=cal_.error[i]+int32_t(std::lround(params_.length_sign[i]*comp[i]*ratio[i]*countsPerMm(params_)));
                const auto actual=estimatePose(params_,zero_,geometric,q,in.now_us);
                if(!actual.valid) {reject("NOT_READY");break;}
                q=actual.pose;
            }
        } else {
            if(!goalCounts(params_,zero_,{},comp,mapped)) {reject("NOT_READY");break;}
            bool near=true,at_zero=true;
            for(int i=0;i<4;i++) {
                const auto distance=std::abs(in.feedback.pos[i]-mapped[i]);
                if(distance>500)near=false;
                if(distance>20)at_zero=false;
            }
            if(!near) {reject("OUT_OF_RANGE");break;}
            if(at_zero)q={};
        }
        if(!insideWorkspace(params_,q)) {reject("OUT_OF_RANGE");break;}
        copyPoseCounts(in.feedback,current);trajectory_.reset(q,current,true);
        snap_.state=prepared?State::RUN:State::HOMING;snap_.session=++session_counter_;if(!snap_.session)snap_.session=++session_counter_;
        heartbeat_us_=in.now_us;target_valid_=have_target_seq_=false; snap_.load_pause=false;
        snap_.fault=Fault::NONE; snap_.estimate=e; snap_.q_ref=q; snap_.q_target=q;snap_.velocity={};
        snap_.pause_reason[0]=0;pose_error_=false;compensation_.clearConfirmation();
        cal_stopping_=false;comp_window_remaining_=0;learn_us_=in.now_us;
        writeGoals(current,trajectory_.rates(),out);out.torque=1;torque_on_=true;break;
    }
    case Kind::STOP: stop(out,"USER");break;
    case Kind::RESET:
        if(snap_.state!=State::FAULT || !snap_.reset_allowed) {reject("NOT_READY");break;}
        snap_.fault=Fault::NONE;snap_.state=State::HOLD;safety_.reset();stillness_.reset();out.write=false;break;
    case Kind::TORQUE:
        if(c.value==0) {
            // Disabling torque does not reset the powered servo's encoder.
            // Keep this boot's reference; COUNT_JUMP still invalidates it.
            stop(out,"TORQUE");out.write=false;out.torque=0;torque_on_=false;
            if(snap_.state!=State::FAULT)snap_.state=State::HOLD;
        } else {
            if(!stoppedState(snap_.state)) {reject("NOT_RUNNING");break;}
            if(!good) {reject("NO_FEEDBACK");break;}
            if(!still || !in.bus_ready) {reject("NOT_READY");break;}
            float g[4],r[4]={};copyPoseCounts(in.feedback,g);writeGoals(g,r,out);
            out.torque=1;torque_on_=true;
        }break;
    case Kind::FEED:
        if(snap_.state!=State::RUN && snap_.state!=State::PAUSED) {reject("NOT_RUNNING");break;}
        if(in.step_running) {reject("BUSY");break;}
        out.start_feed=true;out.feed_steps=c.value;break;
    case Kind::DEBUG:
        if(!stoppedState(snap_.state)) {reject("NOT_RUNNING");break;}
        if(!good) {reject("NO_FEEDBACK");break;}
        if(!still) {reject("BUSY");break;}
        stop(out,"DEBUG");snap_.state=State::DEBUG;out.write=false;break;
    case Kind::PARAM_SET: {
        float counts[4];compensation_.values(counts);for(auto& x:counts)x*=countsPerMm(params_);
        ParamContext ctx;ctx.state=snap_.state;ctx.current=snap_.estimate.valid?&snap_.estimate.pose:nullptr;
        ctx.comp_counts=cal_.valid?counts:nullptr;ctx.alpha=compensation_.alpha();
#ifdef RT_ALLOW_200HZ
        ctx.allow_200hz=true;
#endif
        Params candidate;bool invalidates=false;
        const char* e=updateParams(params_,c.revision,c.fields,ctx,candidate,invalidates);
        if(e) {reject(e);break;}
        if(zero_.valid && !snap_.estimate.valid) {reject("NOT_READY");break;}
        params_=candidate;compensation_.clearConfirmation();
        if(invalidates) {zero_.valid=cal_.valid=false;target_valid_=false;snap_.estimate={};compensation_.reset({});}
        break;
    }
    case Kind::PARAM_SAVE:
        if(!stoppedState(snap_.state)) reject("NOT_RUNNING");
        else if(c.revision!=params_.revision) reject("INVALID_CONFIG");
        break;
    case Kind::CAL_GET: if(!cal_.valid) reject("NOT_CALIBRATED");break;
    case Kind::TARGET: reject("NOT_RUNNING");break; // target mailbox only
    case Kind::HB: command_error_=heartbeat(c.session,in.now_us);break;
    case Kind::UNKNOWN: reject("UNKNOWN_COMMAND");break;
    default:break;
    }
}
void Controller::publish(const TickInput& in,TickOutput& out) {
    if(out.stop_stepper || !sessionState(snap_.state)) out.start_feed=false;
    snap_.zero_valid=zero_.valid;snap_.cal_valid=cal_.valid;snap_.has_target=target_valid_;
    snap_.param_rev=params_.revision;snap_.step_running=in.step_running&&!out.stop_stepper;
    snap_.step_position=in.step_position;snap_.feedback=in.feedback;
    snap_.heartbeat_age_ms=(in.now_us>=heartbeat_us_)?(in.now_us-heartbeat_us_)/1000:0;
    snap_.target_age_ms=target_valid_?(in.now_us-target_.received_us)/1000:0;
    snap_.q_ref=trajectory_.pose();snap_.velocity=trajectory_.velocity();
    compensation_.values(snap_.comp_mm);
    float ratio[4];if(compensationRatios(params_,trajectory_.pose(),ratio))for(int i=0;i<4;i++)snap_.comp_mm[i]*=ratio[i];
    for(int i=0;i<4;i++){snap_.alpha[i]=compensation_.alpha()[i];snap_.filtered[i]=compensation_.filtered()[i];snap_.learn_state[i]=compensation_.states()[i];}
    ++snap_.sample_id;out.snapshot=snap_;
}
TickOutput Controller::tick(const TickInput& in,const Command* cmd) {
    TickOutput out; command_error_=target_error_=nullptr;
    const float dt=previous_us_ && in.now_us>previous_us_?float(in.now_us-previous_us_)*1e-6f:1.0f/params_.control_hz;
    previous_us_=in.now_us;snap_.time_us=in.now_us;snap_.feedback=in.feedback;
    const bool good=fresh(in.feedback,in.now_us,params_);
    if(good) last_complete_us_=in.now_us; else snap_.estimate.valid=false;
    const bool still=stillness_.update(in.feedback,in.now_us,params_.settle_ms);
    const bool active=sessionState(snap_.state)||snap_.state==State::STOPPING;
    const Fault detected=safety_.check(in.feedback,in.now_us,params_,active,snap_.goal,
                                      snap_.state==State::CALIBRATING?CalibrationData{}:cal_);
    if(snap_.state==State::FAULT && zero_.valid && good && in.now_us-estimate_us_>=1000000/params_.estimator_hz) {
        snap_.estimate=estimatePose(params_,zero_,in.feedback,trajectory_.pose(),in.now_us);estimate_us_=in.now_us;
    }
    snap_.reset_allowed=snap_.state==State::FAULT && detected==Fault::NONE && good && still && !in.estop && in.bus_ready && (!zero_.valid || snap_.estimate.valid);
    if(in.estop) fault(Fault::ESTOP,255,out);
    if(detected!=Fault::NONE) fault(detected,safety_.axis(),out);
    if(active && in.now_us-last_complete_us_>=uint64_t(params_.feedback_age_ms)*1000) fault(Fault::FEEDBACK_LOST,255,out);
    if(pending_fault_!=Fault::NONE) {fault(pending_fault_,255,out);pending_fault_=Fault::NONE;}
    if(in.deadline_missed || dt>2.0f/params_.control_hz) ++deadline_streak_; else deadline_streak_=0;
    if(deadline_streak_>=3 && active) fault(Fault::DEADLINE,255,out);
    if(in.stop_requested) stop(out,"USER");
    // Core0 may receive HB just after Core1 sampled in.now_us. Do not let
    // unsigned subtraction turn that microsecond ordering into a huge timeout.
    if(sessionState(snap_.state) && in.now_us>=heartbeat_us_ && in.now_us-heartbeat_us_>=uint64_t(params_.heartbeat_ms)*1000) stop(out,"HEARTBEAT");
    const bool late=in.deadline_missed || dt<=0 || dt>2.0f/params_.control_hz;
    if(cmd && late && (cmd->kind==Kind::START || (cmd->kind==Kind::TORQUE && cmd->value==1))) command_error_="BUSY";
    else if(cmd && !in.stop_requested) command(*cmd,in,still,out);
    else if(cmd) command_error_="NOT_RUNNING";
    // Monitoring remains live in FAULT/HOLD and on torque takeover. Only
    // compensation learning and actuator output are gated by operating mode.
    compensation_.observe(in.now_us,in.feedback,params_);
    for(int i=0;i<4;i++){snap_.learn_allowed[i]=false;snap_.freeze_reason[i]=good?FreezeReason::MODE:FreezeReason::STALE;}
    // A turn-on transaction sends exactly the measured takeover point before motion.
    if(out.torque==1) {publish(in,out);return out;}
    if(snap_.state==State::DEBUG || snap_.state==State::FAULT) {publish(in,out);return out;}
    if(sessionState(snap_.state) && in.now_us>=heartbeat_us_ && in.now_us-heartbeat_us_>=uint64_t(params_.heartbeat_ms)*1000) stop(out,"HEARTBEAT");
    if(in.has_target) {
        const Target& t=in.target;snap_.rx_seq=t.seq;
        if(!t.session || t.session!=snap_.session || (snap_.state!=State::RUN && snap_.state!=State::PAUSED)) target_error_="NOT_RUNNING";
        else if(t.ttl_ms<50 || t.ttl_ms>2000) target_error_="INVALID_TTL";
        else if(t.received_us>in.now_us || in.now_us-t.received_us>=uint64_t(t.ttl_ms)*1000) target_error_="NOT_READY";
        else if(!insideWorkspace(params_,t.pose)) target_error_="OUT_OF_RANGE";
        else if(have_target_seq_ && !newerSeq(t.seq,target_.seq)) target_error_="NOT_READY";
        else {
            target_=t;target_valid_=have_target_seq_=true;snap_.q_target=t.pose;snap_.applied_seq=t.seq;
            if(snap_.state==State::PAUSED) snap_.state=State::RUN;
            if(!snap_.load_pause) snap_.pause_reason[0]=0;
        }
    }
    if(target_valid_ && in.now_us-target_.received_us>=uint64_t(target_.ttl_ms)*1000 && snap_.state==State::RUN) {
        if(snap_.load_pause) stop(out,"TARGET");
        else {
            snap_.state=State::PAUSED;
            // A short-lived target may expire before START takeover finishes.
            // Resume the remaining bounded alignment when the next target arrives.
            trajectory_.reset(trajectory_.pose(),trajectory_.goals(),trajectory_.aligning());
            std::strcpy(snap_.pause_reason,"TARGET");
        }
    }
    // First missing frame freezes both progress and learning. Never send cached feedback as a hold point.
    if(!good || in.deadline_missed || dt<=0 || dt>2.0f/params_.control_hz) {out.write=false;publish(in,out);return out;}
    bool estimated=false;
    if(zero_.valid && (estimate_us_==0 || in.now_us-estimate_us_>=1000000/params_.estimator_hz)) {
        snap_.estimate=estimatePose(params_,zero_,in.feedback,snap_.estimate.valid?snap_.estimate.pose:trajectory_.pose(),in.now_us);
        estimate_us_=in.now_us;estimated=true;
        if(!snap_.estimate.valid && sessionState(snap_.state)) {fault(Fault::MODEL,255,out);publish(in,out);return out;}
    }
    float comp[4];compensation_.values(comp);
    if(snap_.state==State::STOPPING && cal_stopping_) {
        bool stopped=true;
        for(int i=0;i<4;i++) {
            cal_rates_[i]=std::copysign(std::max(0.f,std::abs(cal_rates_[i])-params_.amax_count*dt),cal_rates_[i]);
            cal_goals_[i]+=cal_rates_[i]*dt;
            if(std::abs(cal_rates_[i])>.001f)stopped=false;
        }
        writeGoals(cal_goals_,cal_rates_,out);
        if(stopped && still){snap_.state=State::HOLD;cal_stopping_=false;}
    } else if(snap_.state==State::HOMING) {
        if(!trajectory_.step({},params_,zero_,comp,dt,false,true)) fault(Fault::MODEL,255,out);
        else {
            writeGoals(trajectory_.goals(),trajectory_.rates(),out);
            if(trajectory_.atRest() && xy(trajectory_.pose())<.01f && std::abs(trajectory_.pose().yaw_deg)<.01f && still) {
                snap_.state=State::CALIBRATING;
                for(int i=0;i<4;i++){cal_requested_[i]=snap_.goal[i];cal_goals_[i]=float(snap_.goal[i]);cal_rates_[i]=0;}
                calibration_.begin(in.now_us,zero_,cal_requested_,params_,cal_.revision,
                                   cal_.valid?nullptr:startup_profile_);cal_slewing_=false;
            }
        }
    } else if(snap_.state==State::CALIBRATING) {
        const auto step=calibration_.tick(in.now_us,in.feedback,snap_.estimate,params_,cal_slewing_);
        if(step.fault!=Fault::NONE) fault(step.fault,step.axis,out);
        else if(step.complete) {
            cal_=calibration_.result();compensation_.reset(cal_);
            compensation_.observe(in.now_us,in.feedback,params_);
            float g[4];for(int i=0;i<4;i++)g[i]=float(cal_.goal[i]);trajectory_.reset({},g);
            snap_.state=State::RUN;learn_us_=in.now_us;pose_error_=false;
        } else {
            if(step.write) {
                std::copy_n(step.goal,4,cal_requested_);std::copy_n(cal_goals_,4,cal_origin_);
                float travel=0;for(int i=0;i<4;i++)travel=std::max(travel,std::abs(cal_requested_[i]-cal_origin_[i]));
                cal_duration_=calibrationRampSeconds(travel,params_);cal_elapsed_=0;cal_slewing_=true;
            }
            if(cal_slewing_) {
                cal_elapsed_=std::min(cal_duration_,cal_elapsed_+dt);
                const float progress=cal_elapsed_/cal_duration_;
                const float s=progress*progress*(3-2*progress);
                for(int i=0;i<4;i++) {
                    float next=cal_origin_[i]+(cal_requested_[i]-cal_origin_[i])*s;
                    cal_rates_[i]=(next-cal_goals_[i])/dt;cal_goals_[i]=next;
                }
                writeGoals(cal_goals_,cal_rates_,out);cal_slewing_=cal_elapsed_<cal_duration_;
            }
        }
    } else if(snap_.state==State::RUN || snap_.state==State::PAUSED || snap_.state==State::STOPPING) {
        if(snap_.state==State::RUN && compensation_.highMask() && !snap_.load_pause) {
            snap_.load_pause=true;load_channels_=compensation_.highMask();pause_us_=in.now_us;
            std::strcpy(snap_.pause_reason,"LOAD");
        }
        if(snap_.load_pause) {
            load_channels_|=compensation_.highMask();
            if(!target_valid_) stop(out,"TARGET");
            if(in.now_us-pause_us_>=uint64_t(params_.recovery_timeout_ms)*1000) fault(Fault::LOAD_RECOVERY_TIMEOUT,255,out);
        }
        if(snap_.state==State::FAULT) {publish(in,out);return out;}
        const Pose oldVelocity=trajectory_.velocity();
        bool reference_still=xy(oldVelocity)<1.e-5f && std::abs(oldVelocity.yaw_deg)<1.e-5f;
        bool path_waiting=!target_valid_ || (distance(target_.pose,trajectory_.pose())<.001f && std::abs(target_.pose.yaw_deg-trajectory_.pose().yaw_deg)<.001f) || snap_.load_pause;
        // Keep the mapped endpoint fixed while taking over measured counts.
        // A zero task-space velocity does not mean the cables have settled yet.
        bool learning=(snap_.state==State::RUN && !trajectory_.aligning() && reference_still && still && path_waiting);
        bool slow=(params_.learn_while_moving && snap_.state==State::RUN && !trajectory_.aligning() && xy(oldVelocity)<=1 && std::abs(oldVelocity.yaw_deg)<=2);
        if(!slow) motion_gate_us_=0;else if(!motion_gate_us_)motion_gate_us_=in.now_us;
        learning=learning || (slow && motion_gate_us_ && in.now_us-motion_gate_us_>=200000);
        const uint64_t learnPeriod=1000000/params_.learn_hz;
        bool doLearn=in.now_us-learn_us_>=learnPeriod;
        CompCandidate candidate;
        if(doLearn) {
            // Make a 20 Hz proposal, then apply it as a bounded ramp over the following control ticks.
            float ratio[4];
            if(!compensationRatios(params_,trajectory_.pose(),ratio)) {fault(Fault::MODEL,255,out);publish(in,out);return out;}
            pending_comp_=compensation_.propose(float(learnPeriod)*1e-6f,learning,params_,ratio);
            learn_us_=in.now_us;
            if(pending_comp_.fault!=Fault::NONE) {fault(pending_comp_.fault,pending_comp_.axis,out);publish(in,out);return out;}
            comp_window_remaining_=float(learnPeriod)*1e-6f;
        }
        if(!learning) comp_window_remaining_=0;
        doLearn=learning && comp_window_remaining_>0;
        std::copy_n(compensation_.alpha(),4,candidate.alpha);
        if(doLearn) {
            const float fraction=std::min(1.0f,dt/comp_window_remaining_);
            for(int i=0;i<4;i++) if(compensation_.states()[i]!=LearnState::MONITOR)
                candidate.alpha[i]+=fraction*(pending_comp_.alpha[i]-candidate.alpha[i]);
            compensation_.values(comp,nullptr,&candidate);
        }
        for(int i=0;i<4;i++){snap_.learn_allowed[i]=learning;snap_.freeze_reason[i]=learning?FreezeReason::NONE:(snap_.state==State::RUN?FreezeReason::MOVING:FreezeReason::MODE);}
        if(snap_.state!=State::PAUSED) {
            const bool stopping=snap_.state==State::STOPPING || snap_.load_pause;
            const Pose destination=target_valid_?target_.pose:trajectory_.pose();
            Trajectory proposed=trajectory_;
            bool accepted=proposed.step(destination,params_,zero_,comp,dt,stopping);
            if(accepted && doLearn && params_.learn_while_moving &&
                (distance(proposed.velocity(),oldVelocity)>.0001f || std::abs(proposed.velocity().yaw_deg-oldVelocity.yaw_deg)>.0001f)) {
                accepted=false;motion_gate_us_=0;comp_window_remaining_=0;
            }
            if(accepted && doLearn && learning) {
                // Check the combined correction in observation space before committing all four axes.
                Feedback virtualFeedback=in.feedback;
                float currentComp[4];compensation_.values(currentComp);
                for(int i=0;i<4;i++) virtualFeedback.pos[i]+=int32_t(std::lround(-params_.length_sign[i]*countsPerMm(params_)*(comp[i]-currentComp[i])));
                auto e=estimatePose(params_,zero_,virtualFeedback,snap_.estimate.pose,in.now_us);
                if(!e.valid || distance(e.pose,snap_.estimate.pose)>.5f || std::abs(e.pose.yaw_deg-snap_.estimate.pose.yaw_deg)>.5f) accepted=false;
            }
            if(!accepted && doLearn) {compensation_.values(comp);proposed=trajectory_;accepted=proposed.step(destination,params_,zero_,comp,dt,stopping);doLearn=false;}
            if(accepted) {
                trajectory_=proposed;if(doLearn){compensation_.commit(candidate);comp_window_remaining_=std::max(0.f,comp_window_remaining_-dt);}
                writeGoals(trajectory_.goals(),trajectory_.rates(),out);
                const Pose v=trajectory_.velocity();
                if(distance(v,oldVelocity)>.0001f || std::abs(v.yaw_deg-oldVelocity.yaw_deg)>.0001f) motion_gate_us_=0;
            } else {
                stop(out,"LIMIT");
                if(!trajectory_.step(destination,params_,zero_,comp,dt,true))fault(Fault::COUNT_LIMIT,255,out);
                else writeGoals(trajectory_.goals(),trajectory_.rates(),out);
            }
        }
        if(snap_.state==State::STOPPING && trajectory_.atRest() && still) snap_.state=State::HOLD;
        if(snap_.load_pause && trajectory_.atRest() && still) {
            bool recovered=target_valid_ && in.now_us-target_.received_us<uint64_t(target_.ttl_ms)*1000;
            for(int i=0;i<4;i++) {
                float l=compensation_.filtered()[i];
                if((load_channels_&(1<<i)) && (l<params_.recover_low || l>params_.recover_high)) recovered=false;
                if(compensation_.states()[i]!=LearnState::MONITOR) recovered=false;
            }
            if(recovered) {snap_.load_pause=false;load_channels_=0;snap_.pause_reason[0]=0;}
        }
        if(estimated && cal_.valid && (snap_.state==State::RUN || snap_.state==State::PAUSED)) {
            Pose baseline=trajectory_.pose();baseline.x_mm+=cal_.pose.x_mm;baseline.y_mm+=cal_.pose.y_mm;baseline.yaw_deg+=cal_.pose.yaw_deg;
            bool mismatch=distance(snap_.estimate.pose,baseline)>4 || std::abs(snap_.estimate.pose.yaw_deg-baseline.yaw_deg)>4;
            if(!mismatch) pose_error_=false;
            else if(!pose_error_) {pose_error_=true;pose_error_us_=in.now_us;}
            else if(in.now_us-pose_error_us_>=200000) fault(Fault::POSE_ERROR,255,out);
        }
    }
    publish(in,out);return out;
}
}
