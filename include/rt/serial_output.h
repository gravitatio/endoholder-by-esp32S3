#pragma once
#include "rt/protocol.h"
#include <algorithm>
#include <cstdarg>
#include <cstdio>
#include <cstring>
namespace rt {
class SerialOutput {
public:
    bool line(const char* s) {
        size_t n=strlen(s);
        if(n>TxMax || available()<n+1) return false;
        for(size_t i=0;i<n;++i) put(s[i]);
        put('\n');return true;
    }
    bool fmt(const char* format,...) {
        char buf[192];va_list args;va_start(args,format);
        int n=vsnprintf(buf,sizeof(buf),format,args);va_end(args);
        return n>=0 && size_t(n)<sizeof(buf) && line(buf);
    }
    size_t available() const { return sizeof(data_)-used_; }
    bool canSnapshot(size_t n) const {
        // Never queue a history of telemetry behind the 8 kB/s limiter: STARTING
        // must reach the host before its 250 ms heartbeat window closes. Allow
        // one fully funded snapshot pair after a short command reply (STATUS).
        return used_<=192 && available()>=n && tokens_>=float(used_+n);
    }
    bool empty() const { return used_==0; }
    template<class Port> void pump(uint64_t now,Port& serial) {
        // Token bucket covers replies, events and periodic snapshots together.
        tokens_=std::min(float(BurstBytes),tokens_+float(now-last_)*.008f);last_=now;
        if(!used_) return;
        const size_t n=std::min({size_t(tokens_),used_,sizeof(data_)-head_,size_t(std::max(0,serial.availableForWrite())),size_t(256)});
        if(!n) return;
        const size_t sent=serial.write(reinterpret_cast<const uint8_t*>(data_+head_),n);
        used_-=sent;head_=(head_+sent)%sizeof(data_);tokens_-=float(sent);
    }
private:
    void put(char c) { data_[(head_+used_)%sizeof(data_)]=c;++used_; }
    char data_[8192]={};size_t head_=0,used_=0;
    static constexpr size_t BurstBytes=2*(TxMax+1)+192;
    float tokens_=BurstBytes;uint64_t last_=0;
};
} // namespace rt
