#pragma once
// MOVE 辅助位置目标：起步四路放绳，终点按静态Load逐路小步收紧。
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
    case MoveWaitReason::TENSION_LIMIT: return "TENSION_LIMIT";
    default:                          return "NONE";
    }
}

inline int32_t positionTolerance(MovePhase phase) {
    if (phase == MovePhase::APPROACHING) return MOVE_APPROACH_TOL_COUNTS;
    return phase == MovePhase::PRE_RELAXING ? MOVE_RELAX_TOL_COUNTS : MOVE_TENSION_TOL_COUNTS;
}

inline bool atGoal(const int16_t pos[4], const int32_t goal[4], MovePhase phase) {
    const int32_t tolerance = positionTolerance(phase);
    for (int axis = 0; axis < 4; ++axis) {
        const int32_t error = (int32_t)pos[axis] - goal[axis];
        if (error < -tolerance || error > tolerance) return false;
    }
    return true;
}

inline bool motionDetected(const int16_t speed[4], const uint8_t moving[4],
                            MovePhase phase = MovePhase::PRE_RELAXING) {
    for (int axis = 0; axis < 4; ++axis)
        if (speed[axis] < -MOVE_STILL_SPEED_REG || speed[axis] > MOVE_STILL_SPEED_REG ||
            (phase != MovePhase::TENSIONING && moving[axis] != 0)) return true;
    return false;
}

// 静止必须由新鲜反馈确认；速度、移动标志或位置漂移任一不满足就重新等待。
// 短时丢包只暂停计时（不承认该时段，也不作废已攒下的确认时长）；连续丢失超过
// MOVE_SETTLE_GAP_TICKS 拍则清零重来，避免"数据未知太久"仍被当成静止。
class SettleGate {
public:
    void reset() { waiting_ = false; gapTicks_ = 0; lastNowMs_ = 0; }

    // 只报告最近有效样本已确认的静止时长，不把后续无反馈的时间计入。
    uint32_t confirmedMs() const { return waiting_ ? lastSampleMs_ - sinceMs_ : 0; }

    // 当前是否只是"因短时丢包而暂停"（未作废已确认的静止时长）。
    bool paused() const { return waiting_ && gapTicks_ > 0; }

    bool update(const int16_t pos[4], const int16_t speed[4], const uint8_t moving[4],
                uint8_t freshMask, uint32_t nowMs, MovePhase phase = MovePhase::PRE_RELAXING) {
        if (freshMask != 0x0F) {
            if (waiting_) {
                if (++gapTicks_ > MOVE_SETTLE_GAP_TICKS) { reset(); return false; }
                // 冻结：把整个已确认窗口后移，丢包期间不计入静止时长。
                const uint32_t gap = nowMs - lastNowMs_;
                sinceMs_ += gap;
                lastSampleMs_ += gap;
            }
            lastNowMs_ = nowMs;
            return false;
        }
        gapTicks_ = 0;
        lastNowMs_ = nowMs;
        if (motionDetected(speed, moving, phase)) { reset(); return false; }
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
    uint32_t sinceMs_ = 0, lastSampleMs_ = 0, lastNowMs_ = 0;
    uint8_t gapTicks_ = 0;
    int16_t anchor_[4] = {0, 0, 0, 0};
};

static_assert(MOVE_LOAD_HARD_ABORT > MOVE_LOAD_OVERLOAD,
              "At-goal holding load must sit between the moving threshold and the hard abort");
static_assert(MOVE_SETTLE_GAP_TICKS < FEEDBACK_STALE_TICKS,
              "Settle gap tolerance must stay below the feedback-stale window");

// 仅接收停稳后的Load样本；单次静态超限仍需连续采样确认。
// 丢包拍不清零（短时丢失不抹掉已累计的证据），超过 MOVE_SETTLE_GAP_TICKS 才清零。
// convergedMask 置位的通道已经在到位窗口内：此时的高负载是保持张力，只有达到
// MOVE_LOAD_HARD_ABORT 才算过载；未到位的通道仍用 MOVE_LOAD_OVERLOAD。
class OverloadGuard {
public:
    void reset() {
        for (int i = 0; i < 4; ++i) { ticks_[i] = 0; gap_[i] = 0; }
    }

    // 返回连续超限的通道索引，-1 表示未触发。只累计本拍有效反馈。
    int update(const int16_t load[4], uint8_t freshMask, uint8_t convergedMask = 0) {
        int overloaded = -1;
        for (int i = 0; i < 4; ++i) {
            if (!(freshMask & (1u << i))) {
                if (++gap_[i] > MOVE_SETTLE_GAP_TICKS) ticks_[i] = 0;
                continue;
            }
            gap_[i] = 0;
            const int16_t limit = (convergedMask & (1u << i)) ? MOVE_LOAD_HARD_ABORT
                                                             : MOVE_LOAD_OVERLOAD;
            if (load[i] < limit) {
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
    uint8_t gap_[4] = {0, 0, 0, 0};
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

    void beginTension(const int16_t pos[4], const int32_t* activeGoal = nullptr) {
        limitMask_ = 0;
        for (int i = 0; i < 4; ++i) {
            base_[i] = pos[i];
            goal[i] = activeGoal ? (int16_t)activeGoal[i] : pos[i];
            steps_[i] = 0;
        }
    }

    // Shift the physical target while preserving cumulative tightening travel.
    bool shiftGoal(const int16_t target[4]) {
        for (int i = 0; i < 4; ++i)
            if (target[i] != dmath::clampMultiTurn(target[i])) return false;
        for (int i = 0; i < 4; ++i) {
            base_[i] += (int32_t)target[i] - goal[i];
            goal[i] = target[i];
        }
        return true;
    }

    uint8_t limitMask() const { return limitMask_; }

    bool advanceTension(const int16_t pos[4], const int16_t load[4],
                        const int8_t lengthSign[4], uint8_t settledMask) {
        limitMask_ = 0;
        bool allLoaded = true;
        for (int i = 0; i < 4; ++i) {
            if (!(settledMask & (1u << i))) {
                allLoaded = false;
                continue;
            }
            // 保留产生拉力的原目标；改写为反馈位置会消除位置误差并卸掉输出。
            if (load[i] >= MOVE_LOAD_TENSION) continue;
            allLoaded = false;
            if (!axisAtGoal(i, pos[i], MOVE_TENSION_TOL_COUNTS)) continue;
            if (steps_[i] >= MOVE_TENSION_MAX_COUNTS) {
                limitMask_ |= (uint8_t)(1u << i);
                continue;
            }
            int32_t steps = steps_[i] + MOVE_TENSION_COUNTS;
            if (steps > MOVE_TENSION_MAX_COUNTS) steps = MOVE_TENSION_MAX_COUNTS;
            const int32_t target = dmath::clampMultiTurn(
                dmath::positionAfterCableDelta(base_[i], -steps, lengthSign[i]));
            if (target == goal[i]) { // 多圈边界，已无可用收绳行程
                limitMask_ |= (uint8_t)(1u << i);
                continue;
            }
            steps_[i] = steps;
            goal[i] = (int16_t)target;
        }
        return allLoaded;
    }

private:
    bool axisAtGoal(int i, int16_t pos, int32_t tolerance) const {
        const int32_t delta = (int32_t)pos - goal[i];
        return delta >= -tolerance && delta <= tolerance;
    }

    int32_t base_[4] = {0, 0, 0, 0};
    int32_t steps_[4] = {0, 0, 0, 0};
    uint8_t limitMask_ = 0;
};

} // namespace moveaux
