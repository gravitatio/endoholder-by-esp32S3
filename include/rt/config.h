#pragma once
#include "rt/types.h"
namespace rt {
struct ParamContext {
    State state=State::IDLE;
    const Pose* current=nullptr;     // measured pose, if established
    const float* comp_counts=nullptr; // actual signed per-axis compensation, when calibrated
    const float* alpha=nullptr;
    bool allow_200hz=false;
};
const char* validateParams(const Params&,const float* comp_counts=nullptr);
// All output fields are written only after the entire transaction passes.
const char* updateParams(const Params& old,uint32_t base_revision,const char* fields,
                         const ParamContext&,Params& updated,bool& invalidate_zero);
size_t paramCount();
bool formatParam(const Params&,size_t index,char* out,size_t cap); // writable key=value entry
}
