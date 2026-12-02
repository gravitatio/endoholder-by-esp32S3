#include "rt/schedule.h"
namespace rt {
bool Schedule::begin(uint64_t now) {
    if(now<next_) return false;
    late_=now-next_>=period_;
    next_+=((now-next_)/period_+1)*period_;
    return !late_;
}
void Schedule::finish(uint32_t us) {
    if(late_ || us>=period_) { ++misses_; ++consecutive_; }
    else consecutive_=0;
}
bool TargetMailbox::put(const Target& t) {
    if(have_ && value_.session==t.session && !newerSeq(t.seq,value_.seq)) return false;
    if(pending_) ++superseded_;
    value_=t; have_=pending_=true; return true;
}
}
