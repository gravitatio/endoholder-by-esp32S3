#pragma once
#include "rt/types.h"
namespace rt {
bool stateLine(const Snapshot&,char*,size_t);
bool cableLine(const Snapshot&,char*,size_t);
bool calLine(uint32_t seq,const CalibrationData&,unsigned axis,char*,size_t);
}
