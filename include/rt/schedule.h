#pragma once
#include "rt/types.h"
namespace rt {
class Schedule {
public:
    void reset(uint64_t now,uint32_t hz) { period_=1000000/hz; next_=now+period_; consecutive_=0; }
    bool due(uint64_t now) const { return now>=next_; }
    bool begin(uint64_t now);
    void finish(uint32_t cycle_us);
    uint32_t misses() const { return misses_; }
    bool failed() const { return consecutive_>=3; }
    uint64_t next() const { return next_; }
private: uint64_t next_=0; uint32_t period_=10000,misses_=0,consecutive_=0; bool late_=false;
};
class TargetMailbox {
public:
    bool put(const Target& t);
    bool take(Target& t) { if(!pending_) return false; t=value_; pending_=false; return true; }
    void clear() { pending_=false; have_=false; }
    uint32_t superseded() const { return superseded_; }
private: Target value_; bool pending_=false,have_=false; uint32_t superseded_=0;
};
}
