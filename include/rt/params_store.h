#pragma once
#include "rt/config.h"
namespace rt {
// Backend must commit each key atomically. Keys 0,1 store records; key 2 selects the active slot.
class ParamStorage {
public:
    virtual size_t read(uint8_t key,void* dest,size_t size)=0;
    virtual bool write(uint8_t key,const void* source,size_t size)=0;
    virtual ~ParamStorage()=default;
};
bool loadParams(ParamStorage&,Params&); // false => caller gets defaults and should report warning
bool saveParams(ParamStorage&,const Params&);
}
