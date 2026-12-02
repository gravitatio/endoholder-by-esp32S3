#pragma once
#include <stdint.h>
#include "device_math.h"

namespace moveplan {

struct ApproachPlan {
    uint32_t durationMs = MOVE_MIN_TIME_MS;
    uint16_t speed[4] = {MOVE_SPEED_REG_MIN, MOVE_SPEED_REG_MIN,
                         MOVE_SPEED_REG_MIN, MOVE_SPEED_REG_MIN};
};

inline ApproachPlan makeApproachPlan(const int32_t current[4], const int32_t goal[4], float yawTravelDeg = 0.0f) {
    ApproachPlan plan;
    int32_t distances[4];
    int32_t maxDistance = 0;
    for (int axis = 0; axis < 4; ++axis) {
        int32_t distance = goal[axis] - current[axis];
        if (distance < 0) distance = -distance;
        distances[axis] = distance;
        if (distance > maxDistance) maxDistance = distance;
    }

    uint32_t duration = (uint32_t)(maxDistance * 1000.0f /
                                   CALIB_MAX_COUNTS_PER_S * MOVE_MIN_TIME_FACTOR);
    if (duration < MOVE_MIN_TIME_MS) duration = MOVE_MIN_TIME_MS;
    const uint32_t yawDuration = (uint32_t)std::ceil(
        std::fabs(yawTravelDeg) * 1000.0f / YAW_MAX_DEG_PER_S);
    if (yawDuration > duration) duration = yawDuration;
    plan.durationMs = duration;

    for (int axis = 0; axis < 4; ++axis) {
        int32_t reg = dmath::speedRegFromCountsPerSecond(
            distances[axis] * 1000.0f / (float)duration);
        if (reg < MOVE_SPEED_REG_MIN) reg = MOVE_SPEED_REG_MIN;
        if (reg > MOVE_SPEED_REG_MAX) reg = MOVE_SPEED_REG_MAX;
        plan.speed[axis] = (uint16_t)reg;
    }
    return plan;
}

}
