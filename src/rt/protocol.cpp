#include "rt/protocol.h"
#include <cerrno>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <cstdio>

namespace rt {
namespace wire {
bool uint32Field(const char* s,uint32_t& value) {
    if (!s || !*s) return false;
    uint32_t n=0;
    for (;*s;++s) {
        if (*s<'0' || *s>'9') return false;
        const unsigned d=*s-'0';
        if (n>(UINT32_MAX-d)/10u) return false;
        n=n*10+d;
    }
    value=n;
    return true;
}
bool int32Field(const char* s,int32_t& value) {
    bool negative=*s=='-';
    if (negative || *s=='+') ++s;
    uint32_t magnitude;
    if (!uint32Field(s,magnitude) || magnitude>uint32_t(INT32_MAX)+negative) return false;
    value=negative ? int32_t(-int64_t(magnitude)) : int32_t(magnitude);
    return true;
}
bool floatField(const char* s,float& out) {
    const char* p=s;
    if (*p=='-' || *p=='+') ++p;
    const auto digit=[](char c){ return c>='0' && c<='9'; };
    bool digits=false;
    while (digit(*p)) {++p;digits=true;}
    if (*p=='.') {
        ++p;
        while (digit(*p)) {++p;digits=true;}
    }
    if (!digits) return false;
    if (*p=='e' || *p=='E') {
        ++p;
        if (*p=='-' || *p=='+') ++p;
        if (!digit(*p)) return false;
        while (digit(*p)) ++p;
    }
    if (*p) return false;
    errno=0;
    char* end=nullptr;
    const float v=std::strtof(s,&end);
    if (*end || errno==ERANGE || !std::isfinite(v)) return false;
    out=v;
    return true;
}
}

LineReader::Result LineReader::push(char byte) {
    if (byte=='\n') {
        buf_[used_]=0;
        const Result result=tooLong_ ? Result::TooLong : malformed_ ? Result::Malformed : Result::Line;
        used_=0; cr_=false; tooLong_=false; malformed_=false;
        return result;
    }
    if (cr_) malformed_=true;
    if (byte=='\r') { cr_=true; return Result::More; }
    if (static_cast<unsigned char>(byte)<32 || static_cast<unsigned char>(byte)>126)
        malformed_=true;
    if (used_<RxMax) buf_[used_++]=byte;
    else tooLong_=true;
    return Result::More;
}

namespace {
struct Layout {const char* name; Kind kind; unsigned arguments;};
constexpr Layout layouts[]={
    {"HELLO",Kind::HELLO,0},{"ZERO",Kind::ZERO,0},{"START",Kind::START,0},
    {"TARGET",Kind::TARGET,5},{"HB",Kind::HB,1},{"STOP",Kind::STOP,0},
    {"STATUS",Kind::STATUS,0},{"RESET",Kind::RESET,0},{"TORQUE",Kind::TORQUE,1},
    {"FEED",Kind::FEED,1},{"PARAM_GET",Kind::PARAM_GET,0},{"CAL_GET",Kind::CAL_GET,0},
    {"PARAM_SET",Kind::PARAM_SET,2},{"PARAM_SAVE",Kind::PARAM_SAVE,1},{"DEBUG",Kind::DEBUG,0}
};
char* take(char*& cursor) {
    char* start=cursor;
    if (cursor) {
        char* comma=std::strchr(cursor,',');
        if (comma) { *comma=0; cursor=comma+1; } else cursor=nullptr;
    }
    return start;
}
}
const char* parseCommand(const char* line,Command& out) {
    out=Command{};
    if (!line || !*line) return "PARSE";
    if (std::strlen(line)>RxMax) return "LINE_TOO_LONG";
    char storage[RxMax+1];
    std::strcpy(storage,line);
    char* cursor=storage;
    const char* name=take(cursor);
    if (!*name || std::strlen(name)>=sizeof(out.name)) return "PARSE";
    for (const char* c=name;*c;++c)
        if ((*c<'A' || *c>'Z') && *c!='_') return "PARSE";
    std::strcpy(out.name,name);
    const char* seq=take(cursor);
    if (!seq || !*seq) return "PARSE";
    if (!wire::uint32Field(seq,out.seq)) return "INVALID_NUMBER";
    const Layout* layout=nullptr;
    for(const Layout& l:layouts) if (std::strcmp(l.name,name)==0) { layout=&l; break; }
    if (!layout) return "UNKNOWN_COMMAND";
    out.kind=layout->kind;
    if (out.kind==Kind::PARAM_SET) {
        char* rev=take(cursor);
        if (!rev || !*rev || !cursor || !*cursor) return "PARSE";
        if (!wire::uint32Field(rev,out.revision)) return "INVALID_NUMBER";
        std::strcpy(out.fields,cursor);
        while(cursor) {
            char* assignment=take(cursor);
            char* eq=std::strchr(assignment,'=');
            if (!eq || eq==assignment || !eq[1] || std::strchr(eq+1,'=')) return "PARSE";
        }
        return nullptr;
    }
    const char* arg[5]={};
    for (unsigned i=0;i<layout->arguments;++i) {
        arg[i]=take(cursor);
        if (!arg[i] || !*arg[i]) return "PARSE";
    }
    if (cursor) return "PARSE";
    switch(out.kind) {
    case Kind::TARGET:
        if (!wire::uint32Field(arg[0],out.session) || !wire::floatField(arg[1],out.pose.x_mm) ||
            !wire::floatField(arg[2],out.pose.y_mm) || !wire::floatField(arg[3],out.pose.yaw_deg) ||
            !wire::uint32Field(arg[4],out.ttl_ms)) return "INVALID_NUMBER";
        return (out.ttl_ms>=50 && out.ttl_ms<=2000) ? nullptr : "INVALID_TTL";
    case Kind::HB: return wire::uint32Field(arg[0],out.session) ? nullptr : "INVALID_NUMBER";
    case Kind::PARAM_SAVE: return wire::uint32Field(arg[0],out.revision) ? nullptr : "INVALID_NUMBER";
    case Kind::TORQUE:
    case Kind::FEED:
        if (!wire::int32Field(arg[0],out.value)) return "INVALID_NUMBER";
        if (out.kind==Kind::TORQUE && out.value!=0 && out.value!=1) return "OUT_OF_RANGE";
        // Stepper stores the absolute number of remaining steps in a signed word.
        return out.kind==Kind::FEED && out.value==INT32_MIN ? "OUT_OF_RANGE" : nullptr;
    default: return nullptr;
    }
}
bool discrete(Kind k) {
    switch(k) {
    case Kind::START: case Kind::ZERO: case Kind::STOP: case Kind::RESET:
    case Kind::TORQUE: case Kind::FEED: case Kind::PARAM_SAVE: case Kind::PARAM_SET:
    case Kind::DEBUG: return true;
    default: return false;
    }
}
ReplyCache::Match ReplyCache::reserve(uint32_t seq,const char* request,const char*& reply) {
    reply=nullptr;
    if (!request || std::strlen(request)>RxMax) return Match::Full;
    for (const Entry& entry:entries_) if (entry.used && entry.seq==seq) {
        if (std::strcmp(entry.request,request)) return Match::Conflict;
        if (!entry.ready) return Match::Pending;
        reply=entry.reply;
        return Match::Replay;
    }
    for (unsigned i=0;i<16;++i) {
        const unsigned slot=(next_+i)%16;
        Entry& e=entries_[slot];
        if (e.used && !e.ready) continue;
        e.used=true; e.ready=false; e.seq=seq; std::strcpy(e.request,request);
        next_=(slot+1)%16;
        return Match::New;
    }
    return Match::Full;
}
void ReplyCache::complete(uint32_t seq,const char* response) {
    for (Entry& e:entries_) if (e.used && e.seq==seq && !e.ready) {
        if (!response || std::strlen(response)>=sizeof(e.reply)) return;
        std::strcpy(e.reply,response); e.ready=true; return;
    }
}
}
