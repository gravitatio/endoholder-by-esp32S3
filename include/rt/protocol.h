#pragma once
#include "rt/types.h"
namespace rt {
namespace wire {
bool uint32Field(const char*,uint32_t&);
bool int32Field(const char*,int32_t&);
bool floatField(const char*,float&);
}
constexpr size_t RxMax=512, TxMax=1024;
enum class Kind { UNKNOWN, HELLO, ZERO, START, TARGET, HB, STOP, STATUS, RESET, TORQUE,
                  FEED, PARAM_GET, CAL_GET, PARAM_SET, PARAM_SAVE, DEBUG };
struct Command {
    Kind kind=Kind::UNKNOWN;
    char name[32]="?";
    uint32_t seq=0,session=0,revision=0,ttl_ms=0;
    Pose pose;
    int32_t value=0; // FEED steps or TORQUE bit
    char fields[RxMax+1]={}; // PARAM_SET key=value list
};
// Errors are the exact protocol V2 strings, nullptr denotes success.
const char* parseCommand(const char* line, Command& out);
class LineReader {
public:
    enum class Result { More, Line, TooLong, Malformed };
    Result push(char byte);
    const char* line() const { return buf_; }
private:
    size_t used_=0;
    bool tooLong_=false,malformed_=false,cr_=false;
    char buf_[RxMax+1]={};
};
bool discrete(Kind kind);
class ReplyCache {
public:
    // Reserve on receipt; complete on actual execution. A pending retry is never redispatched.
    enum class Match { New, Pending, Replay, Conflict, Full };
    Match reserve(uint32_t seq,const char* request,const char*& reply);
    void complete(uint32_t seq,const char* reply);
private:
    struct Entry {
        bool used=false,ready=false; uint32_t seq=0;
        char request[RxMax+1]={},reply[160]={};
    } entries_[16];
    unsigned next_=0;
};
}
