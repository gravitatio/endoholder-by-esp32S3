#pragma once
// MOVE 辅助位置目标：起步四路放绳，到位后逐路小步收紧。
// 只处理反馈与目标，无串口/时钟依赖；阶段推进和超时由 main.cpp 负责。
#include <stdint.h>
#include "app_types.h"
#include "device_math.h"

namespace moveaux {

inline uint32_t scaledTimeout(uint32_t baseMs) {
    return baseMs > UINT32_MAX / MOVE_TIMEOUT_SCALE ? UINT32_MAX : baseMs * MOVE_TIMEOUT_SCALE;
}

inline const char* waitReasonName(MoveWaitReason reason) {
    switch (reason) {
    case MoveWaitReason::FEEDBACK:     return "FEEDBACK";
    case MoveWaitReason::POSITION:     return "POSITION";
    case MoveWaitReason::MOVING:       return "MOVING";
    case MoveWaitReason::SETTLING:     return "SETTLING";
    case MoveWaitReason::LOAD_CONFIRM: return "LOAD_CONFIRM";
    default:                          return "NONE";
    }
}

inline bool atGoal(const int16_t pos[4], const int32_t goal[4], MovePhase phase) {
    const int32_t tolerance = phase == MovePhase::APPROACHING
        ? MOVE_APPROACH_TOL_COUNTS : MOVE_DONE_TOL_COUNTS;
    for (int axis = 0; axis < 4; ++axis) {
        const int32_t error = (int32_t)pos[axis] - goal[axis];
        if (error < -tolerance || error > tolerance) return false;
    }
    return true;
}

inline bool motionDetected(const int16_t speed[4], const uint8_t moving[4]) {
    for (int axis = 0; axis < 4; ++axis)
        if (speed[axis] < -MOVE_STILL_SPEED_REG || speed[axis] > MOVE_STILL_SPEED_REG ||
            moving[axis] != 0) return true;
    return false;
}

// 静止必须由新鲜反馈确认；速度、移动标志或位置漂移任一不满足就重新等待。
class SettleGate {
public:
    void reset() { waiting_ = false; }

    // 只报告最近有效样本已确认的静止时长，不把后续无反馈的时间计入。
    uint32_t confirmedMs() const { return waiting_ ? lastSampleMs_ - sinceMs_ : 0; }

    bool update(const int16_t pos[4], const int16_t speed[4], const uint8_t moving[4],
                uint8_t freshMask, uint32_t nowMs) {
        if (freshMask != 0x0F) { reset(); return false; }
        if (motionDetected(speed, moving)) { reset(); return false; }
        bool restart = !waiting_ || (uint32_t)(nowMs - lastSampleMs_) > 2 * MOTION_TASK_PERIOD_MS;
        for (int i = 0; i < 4 && !restart; ++i) {
            const int32_t drift = (int32_t)pos[i] - anchor_[i];
            if (drift < -MOVE_STILL_TOL_COUNTS || drift > MOVE_STILL_TOL_COUNTS) restart = true;
        }
        if (restart) {
            for (int i = 0; i < 4; ++i) anchor_[i] = pos[i];
            sinceMs_ = nowMs;
            waiting_ = true;
        }
        lastSampleMs_ = nowMs;
        return (uint32_t)(nowMs - sinceMs_) >= MOVE_LOAD_SETTLE_MS;
    }

private:
    bool waiting_ = false;
    uint32_t sinceMs_ = 0, lastSampleMs_ = 0;
    int16_t anchor_[4] = {0, 0, 0, 0};
};

// 仅接收停稳后的Load样本；单次静态超限仍需连续采样确认。
class OverloadGuard {
public:
    void reset() {
        for (int i = 0; i < 4; ++i) ticks_[i] = 0;
    }

    // 返回连续超限的通道索引，-1 表示未触发。只累计本拍有效反馈。
    int update(const int16_t load[4], uint8_t freshMask) {
        int overloaded = -1;
        for (int i = 0; i < 4; ++i) {
            if (!(freshMask & (1u << i)) || load[i] < MOVE_LOAD_OVERLOAD) {
                ticks_[i] = 0;
                continue;
            }
            if (ticks_[i] < MOVE_OVERLOAD_TICKS) ++ticks_[i];
            if (ticks_[i] >= MOVE_OVERLOAD_TICKS && overloaded < 0) overloaded = i;
        }
        return overloaded;
    }

private:
    uint8_t ticks_[4] = {0, 0, 0, 0};
};

class Adjustment {
public:
    int16_t goal[4] = {0, 0, 0, 0};

    bool beginRelax(const int16_t pos[4], const int8_t lengthSign[4]) {
        int32_t candidate[4];
        for (int i = 0; i < 4; ++i) {
            candidate[i] = dmath::positionAfterCableDelta(pos[i], MOVE_PRE_RELAX_COUNTS, lengthSign[i]);
            if (candidate[i] != dmath::clampMultiTurn(candidate[i])) return false;
        }
        for (int i = 0; i < 4; ++i) goal[i] = (int16_t)candidate[i];
        return true;
    }

    bool atGoal(const int16_t pos[4]) const {
        for (int i = 0; i < 4; ++i)
            if (!axisAtGoal(i, pos[i])) return false;
        return true;
    }

    void beginTension(const int16_t pos[4]) {
        doneMask_ = 0;
        for (int i = 0; i < 4; ++i) {
            base_[i] = goal[i] = pos[i];
            steps_[i] = 0;
        }
    }

    bool advanceTension(const int16_t pos[4], const int16_t load[4],
                        const int8_t lengthSign[4], uint8_t settledMask) {
        for (int i = 0; i < 4; ++i) {
            if (doneMask_ & (1u << i)) continue;
            // 动作中不根据Load结束收绳；必须先到位，并由调用方确认停稳。
            if (!(settledMask & (1u << i)) || !axisAtGoal(i, pos[i])) continue;
            if (load[i] >= MOVE_LOAD_TENSION) {
                // 停稳后的静态Load已达阈值，保持反馈位置。
                goal[i] = pos[i];
                doneMask_ |= (uint8_t)(1u << i);
                continue;
            }
            if (steps_[i] >= MOVE_TENSION_MAX_COUNTS) {
                doneMask_ |= (uint8_t)(1u << i);
                continue;
            }
            int32_t steps = steps_[i] + MOVE_TENSION_COUNTS;
            if (steps > MOVE_TENSION_MAX_COUNTS) steps = MOVE_TENSION_MAX_COUNTS;
            const int32_t target = dmath::clampMultiTurn(
                dmath::positionAfterCableDelta(base_[i], -steps, lengthSign[i]));
            if (target == goal[i]) { // 多圈边界，已无可用收绳行程
                doneMask_ |= (uint8_t)(1u << i);
                continue;
            }
            steps_[i] = steps;
            goal[i] = (int16_t)target;
        }
        return doneMask_ == 0x0F;
    }

private:
    bool axisAtGoal(int i, int16_t pos) const {
        const int32_t delta = (int32_t)pos - goal[i];
        return delta >= -MOVE_DONE_TOL_COUNTS && delta <= MOVE_DONE_TOL_COUNTS;
    }

    int32_t base_[4] = {0, 0, 0, 0};
    int32_t steps_[4] = {0, 0, 0, 0};
    uint8_t doneMask_ = 0;
};

} // namespace moveaux
