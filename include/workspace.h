#pragma once
// MOVE目标活动范围：以原点为中心，正方形对角线与X/Y轴重合。
#include <cmath>
#include "project_config.h"

namespace workspace {

static constexpr char MOVE_RANGE_ERROR[] = "ERR,MOVE,OUT_OF_RANGE,运动范围超限";
static_assert(MOVE_WORKSPACE_SIDE_MM > 0.0f, "MOVE workspace side must be positive");

inline bool containsYaw(float yaw) {
    return std::isfinite(yaw) && yaw >= YAW_MIN_DEG && yaw <= YAW_MAX_DEG;
}

inline bool contains(float x, float y) {
    if (!std::isfinite(x) || !std::isfinite(y)) return false;
    // 用double求和，避免两个float的舍入把边界外一点吞回边界。
    return std::fabs((double)x) + std::fabs((double)y) <= (double)MOVE_WORKSPACE_HALF_DIAGONAL_MM;
}

} // namespace workspace
