#pragma once
#include "rt/types.h"
namespace rt {
constexpr uint8_t VoltageMin=60,VoltageMax=140,TemperatureMax=70;
bool fresh(const Feedback&,uint64_t now,const Params&);
class Stillness {
public: bool update(const Feedback&,uint64_t now,uint32_t duration_ms); void reset() { active_=false; }
private: bool active_=false; uint64_t since_=0; int32_t anchor_[4]={};
};
class Safety {
public:
    Fault check(const Feedback&,uint64_t now,const Params&,bool active,const int32_t goal[4],const CalibrationData&);
    uint8_t axis() const { return axis_; }
    void reset() { *this=Safety{}; }
private:
    uint64_t overload_[4]={},tracking_[4]={},prev_us_[4]={}; int32_t prev_[4]={};
    bool over_[4]={},track_[4]={}; uint8_t axis_=255;
};
}
