#pragma once
// START 停稳后最低Load保持：只产出位置目标，由调用方写总线；禁止在MOVE中调用。
#include "move_aux.h"

namespace moveaux {

enum class HoldResult : uint8_t { NONE, TARGET_CHANGED, RESTORED, TIMEOUT, LIMIT, OVERLOAD };

static_assert(LOAD_HOLD_MIN > 0 && LOAD_HOLD_MIN < MOVE_LOAD_TENSION,
              "Load hold minimum must be below the tension recovery target");
static_assert(LOAD_HOLD_LOW_TICKS > 0 && LOAD_HOLD_LOW_TICKS <= 255,
              "Load hold confirmation count must fit uint8_t");

class LoadHold {
public:
    void arm(const int16_t pos[4], const int16_t* activeGoal = nullptr) {
        stop();
        int32_t goals[4];
        for (int i = 0; i < 4; ++i) goals[i] = activeGoal ? activeGoal[i] : pos[i];
        adjustment_.beginTension(pos, goals);
        enabled_ = LOAD_HOLD_ENABLE;
        stepIndex_ = 0;
        waitStartMs_ = 0;
        timeoutMs_ = scaledTimeout(MOVE_AUX_TIMEOUT_MS);
        reason_ = MoveWaitReason::NONE;
        overloadedAxis_ = -1;
    }
    void stop() {
        enabled_ = adjusting_ = false;
        settled_.reset();
        overload_.reset();
        resetLow();
    }
    bool retarget(const int16_t target[4], uint32_t nowMs,
                  uint32_t timeoutMs = scaledTimeout(MOVE_AUX_TIMEOUT_MS)) {
        if (!enabled_ || !adjustment_.shiftGoal(target)) return false;
        adjusting_ = true;
        waitStartMs_ = nowMs;
        timeoutMs_ = timeoutMs;
        ++stepIndex_;
        settled_.reset(); overload_.reset(); resetLow();
        return true;
    }
    bool enabled() const { return enabled_; }
    bool adjusting() const { return adjusting_; }
    const int16_t* goal() const { return adjustment_.goal; }
    uint8_t limitMask() const { return adjustment_.limitMask(); }
    int overloadedAxis() const { return overloadedAxis_; }
    uint32_t stepIndex() const { return stepIndex_; }
    uint32_t waitMs(uint32_t nowMs) const { return nowMs - waitStartMs_; }
    uint32_t timeoutMs() const { return timeoutMs_; }
    uint32_t settledMs() const { return settled_.confirmedMs(); }
    MoveWaitReason waitReason() const { return reason_; }

    HoldResult update(const int16_t pos[4], const int16_t load[4], const int16_t speed[4],
                      const uint8_t moving[4], uint8_t freshMask, uint32_t nowMs,
                      const int8_t lengthSign[4]) {
        if (!enabled_) return HoldResult::NONE;
        if (adjusting_ && waitMs(nowMs) > timeoutMs()) return fail(HoldResult::TIMEOUT);
        if (!adjusting_) waitStartMs_ = nowMs;
        // 与终点张紧一致：允许低弹性绳受力后的moving标志，但必须低速且位置稳定。
        if (!settled_.update(pos, speed, moving, freshMask, nowMs, MovePhase::TENSIONING)) {
            reason_ = freshMask != 0x0F ? MoveWaitReason::FEEDBACK
                : motionDetected(speed, moving, MovePhase::TENSIONING) ? MoveWaitReason::MOVING
                : MoveWaitReason::SETTLING;
            // 短时丢包只暂停：不清空已确认的低载样本，否则偶发丢包会让补紧永远凑不满。
            if (!settled_.paused()) resetLow();
            overload_.reset();
            return HoldResult::NONE;
        }
        overloadedAxis_ = overload_.update(load, freshMask);
        if (overloadedAxis_ >= 0) return fail(HoldResult::OVERLOAD);
        for (int i = 0; i < 4; ++i) {
            if (load[i] >= MOVE_LOAD_OVERLOAD) {
                reason_ = MoveWaitReason::LOAD_CONFIRM;
                resetLow();
                return HoldResult::NONE;
            }
        }
        // Corrective targets retain preload error. After settling, use Load here;
        // the caller must verify the resulting pose before accepting RESTORED.
        if (!adjusting_) {
            bool lowConfirmed = false;
            for (int i = 0; i < 4; ++i) {
                if (load[i] >= LOAD_HOLD_MIN) lowTicks_[i] = 0;
                else if (lowTicks_[i] < LOAD_HOLD_LOW_TICKS) ++lowTicks_[i];
                if (lowTicks_[i] >= LOAD_HOLD_LOW_TICKS) lowConfirmed = true;
            }
            if (!lowConfirmed) { reason_ = MoveWaitReason::NONE; return HoldResult::NONE; }
            adjusting_ = true;
            waitStartMs_ = nowMs;
            timeoutMs_ = scaledTimeout(MOVE_AUX_TIMEOUT_MS);
            resetLow();
        }
        int16_t previous[4];
        for (int i = 0; i < 4; ++i) previous[i] = adjustment_.goal[i];
        const bool restored = adjustment_.advanceTension(pos, load, lengthSign, freshMask);
        if (adjustment_.limitMask()) {
            for (int i = 0; i < 4; ++i) adjustment_.goal[i] = previous[i];
            reason_ = MoveWaitReason::TENSION_LIMIT;
            return fail(HoldResult::LIMIT);
        }
        if (restored) {
            adjusting_ = false;
            reason_ = MoveWaitReason::NONE;
            // 不调用beginTension：继续监测时保留原目标与累计预算，禁止反复无限收绳。
            return HoldResult::RESTORED;
        }
        reason_ = MoveWaitReason::POSITION;
        for (int i = 0; i < 4; ++i) {
            if (previous[i] != adjustment_.goal[i]) {
                ++stepIndex_;
                waitStartMs_ = nowMs;
                timeoutMs_ = scaledTimeout(MOVE_AUX_TIMEOUT_MS);
                settled_.reset();
                overload_.reset();
                return HoldResult::TARGET_CHANGED;
            }
        }
        return HoldResult::NONE;
    }
private:
    HoldResult fail(HoldResult result) {
        enabled_ = adjusting_ = false;
        return result; // 保留故障现场供调用方输出，再由调用方刹停舵机。
    }
    void resetLow() { for (int i = 0; i < 4; ++i) lowTicks_[i] = 0; }

    bool enabled_ = false, adjusting_ = false;
    uint8_t lowTicks_[4] = {};
    uint32_t stepIndex_ = 0, waitStartMs_ = 0;
    uint32_t timeoutMs_ = scaledTimeout(MOVE_AUX_TIMEOUT_MS);
    int overloadedAxis_ = -1;
    MoveWaitReason reason_ = MoveWaitReason::NONE;
    Adjustment adjustment_;
    SettleGate settled_;
    OverloadGuard overload_;
};

} // namespace moveaux
