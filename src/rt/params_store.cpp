#include "rt/params_store.h"
#include <cstring>
#include <algorithm>
namespace rt {
namespace storage_detail {
size_t payloadWords();
void pack(const Params&,uint32_t*);
bool unpack(const uint32_t*,Params&,size_t);
}
namespace {
constexpr uint32_t Magic=0x32544352u, Schema=4;
constexpr size_t MaxWords=80;
// Persistence checks parameter structure, not the next session's unknown calibration.
constexpr float NoCalibration[4]={};
uint32_t crc32(const void* data,size_t n) {
    const auto* bytes=static_cast<const uint8_t*>(data);
    uint32_t crc=0xffffffff;
    while(n--) {
        crc^=*bytes++;
        for(unsigned b=0;b<8;++b) crc=(crc>>1)^(crc&1 ? 0xedb88320u : 0);
    }
    return ~crc;
}
bool activeSlot(ParamStorage& io,uint8_t& active) {
    return io.read(2,&active,1)==1 && active<=1;
}
bool readSlot(ParamStorage& io,uint8_t slot,Params& p) {
    uint32_t words[MaxWords];
    const size_t expected=storage_detail::payloadWords()+5;
    const size_t bytes=io.read(slot,words,sizeof(words));
    const size_t n=bytes/4;
    if(expected>MaxWords || bytes%4 || n<5 || n>MaxWords ||
       words[0]!=Magic || words[2]!=n ||
       !((words[1]==Schema && n==expected) ||
         (words[1]==3 && n==expected-4) || (words[1]==2 && n==expected-7) ||
         (words[1]==1 && n==expected-10)) ||
       words[n-1]!=crc32(words,(n-1)*4)) return false;
    Params candidate;
    candidate.revision=words[3];
    if(!storage_detail::unpack(words+4,candidate,n-5)) return false;
    if(words[1]<Schema) {
        // Keep all saved fields; initialize only the newly appended regulation band.
        const float half=std::min({10.f,candidate.load_target*.5f,
                                   (candidate.load_high-candidate.load_target)*.5f});
        candidate.tension_low=candidate.load_target-half;
        candidate.tension_high=candidate.load_target+half;
        candidate.tension_recover_low=candidate.load_target-half*.5f;
        candidate.tension_recover_high=candidate.load_target+half*.5f;
    }
    if(validateParams(candidate,NoCalibration)) return false;
    p=candidate;
    return true;
}
}
bool loadParams(ParamStorage& io,Params& out) {
    uint8_t slot;
    if(activeSlot(io,slot) && readSlot(io,slot,out)) return true;
    out=Params{}; return false;
}
bool saveParams(ParamStorage& io,const Params& p) {
    if(validateParams(p,NoCalibration)) return false;
    uint8_t old=1;
    if(!activeSlot(io,old)) old=1;
    const uint8_t target=old^1u;
    uint32_t words[MaxWords]={};
    const size_t n=storage_detail::payloadWords()+5;
    if(n>MaxWords) return false;
    words[0]=Magic; words[1]=Schema; words[2]=uint32_t(n); words[3]=p.revision;
    storage_detail::pack(p,words+4);
    words[n-1]=crc32(words,(n-1)*4);
    if(!io.write(target,words,n*4)) return false;
    uint32_t check[MaxWords];
    if(io.read(target,check,sizeof(check))!=n*4 || std::memcmp(check,words,n*4)) return false;
    // The old record remains active until this single NVS key commits successfully.
    return io.write(2,&target,1);
}
}
