#pragma once
// 上电预设 ZERO 的纯计算校验；不读写舵机，不改变实际位置。
#include <stdint.h>
#include "project_config.h"
#include "kinematics.h"

namespace zeroref {

inline bool loadPreset(bool enabled, const int32_t counts[4], float x, float y,
                       const kin::Model& model, int32_t outRef[4], float outLen[4]) {
    if (!enabled || !model.valid()) return false;
    for (int i = 0; i < 4; ++i) {
        if (counts[i] < -SERVO_MULTI_MAX_COUNTS || counts[i] > SERVO_MULTI_MAX_COUNTS)
            return false;
    }
    float len[4];
    if (!model.inverse(x, y, len)) return false;
    for (int i = 0; i < 4; ++i) {
        if (!std::isfinite(len[i]) || len[i] <= 0.0f) return false;
    }
    // 校验全部通过才提交，失败不留下部分参考。
    for (int i = 0; i < 4; ++i) {
        outRef[i] = counts[i];
        outLen[i] = len[i];
    }
    return true;
}

} // namespace zeroref
