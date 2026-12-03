#pragma once
// servo_bus.h — FTServo SMS_STS 封装层（多圈绝对位置版）
// 唯一拥有者：ServoMotion 任务（Core1，20 ms 拍）。DEBUG 透传前必须 shutdown()，
// 此后本层不再触碰 Serial1；退出 DEBUG 再 init() 重新接管。
//
// 位置语义（多圈绝对位置模式）：
//   pos[i] —— 舵机反馈的多圈绝对位置，已按符号-幅值解码（-30719..30719）。
//             上电后舵机只反映单圈绝对位置（0..4095），掉电圈数不保存。
//   ZERO 由上层记录 pos[] 快照作为参考；上层换算见 main.cpp。
//   不再有软件解卷、解卷帧、跨圈方向位补偿——圈数由舵机固件维护。
//
// 多圈模式由内存表地址 9/11（最小/最大角度限制）同为 0 启用；
// init() 会检测并按需写入 EPROM（SERVO_MULTI_TURN_ENABLE），读回校验。
// 若某路未能启用，multiTurnMask() 对应位为 0；MOVE/ZERO 由上层拒绝。

#include <Arduino.h>
#include <SCServo.h>
#include "project_config.h"
#include "servo_feedback.h"

class ServoBus {
public:
    bool init();       // Serial1 + syncRead + Ping + 多圈模式检测/启用；返回四路全通
    bool initRealtime(); // Read-only configuration check; no EPROM changes.
    bool realtimeConfigOk() const { return realtimeConfigOk_; }
    bool realtimeConfigMismatch() const { return realtimeConfigMismatch_; }
    void shutdown();   // 释放 syncRead 缓冲并结束 Serial1（DEBUG 透传前调用）

    bool ping(uint8_t id);
    bool setTorque(uint8_t id, bool on);
    bool setTorqueAll(bool on);

    int readVoltage(uint8_t id);  // 失败返回 -1
    int readTemp(uint8_t id);     // 失败返回 -1

    // 反馈采集：每 MOTION_TASK 拍调用一次。逐路解码；单路丢包只冻结该路。
    bool syncFeedback();
    bool feedbackStale() const { return failTicks_ >= FEEDBACK_STALE_TICKS; }
    bool haveRaw() const { return haveLastAll_; }
    bool axisFresh(int i) const { return ((lastMask_ >> i) & 1u) != 0; }

    // 多圈模式状态（0x0F = 四路全部启用）
    bool multiTurnOk() const { return multiTurnMask_ == 0x0F; }
    uint8_t multiTurnMask() const { return multiTurnMask_; }
    // 上电瞬间读回失败时重试：只补未启用的通道（已启用通道不重复写 EPROM）。
    // 返回 true 表示本次有新通道恢复。
    bool retryMultiTurn();
    // 上电（init 时）位置快照：未 ZERO 时 JOG/PAIR 软限位的参考
    int32_t posAtInit(int i) const { return bootPos_[i]; }

    // 写入：pos 为多圈绝对目标（符号-幅值由库自动置 bit15），|pos| ≤ 30719
    bool writePos(uint8_t id, int16_t pos, uint16_t speed);
    bool syncWritePos(const int16_t pos[4], uint16_t speed);           // 四路同包广播（同速）
    bool syncWritePos(const int16_t pos[4], const uint16_t speed[4]);  // 四路同包广播（逐路配速，同 T 到位）
    bool syncWritePos(const int16_t pos[4], const uint16_t speed[4], const uint8_t acceleration[4]);
    ServoSample samples[4];
    uint64_t sample_us[4]={};
    uint8_t phase[4]={},mode[4]={};

    // 诊断计数
    uint32_t busErrors() const { return busErrors_; }

    int16_t pos[4];   // 多圈绝对位置（已解码）
    int16_t load[4];
    int16_t speed[4]; // 当前速度，已按bit15方向位解码；上层结合速度幅值与连续位置判断停稳
    uint8_t moving[4]; // 地址66：0=到达目标且停止，1=移动中

private:
    bool initialize(bool configure);
    bool realtimeConfigOk_=false;
    bool realtimeConfigMismatch_=false;
    uint8_t syncReadBlock(int16_t pos[4], int16_t ld[4], int16_t speed[4], uint8_t moving[4]);
    bool enableMultiTurnOne(uint8_t id);
    bool multiTurnActiveOne(uint8_t id);

    SMS_STS bus_;
    uint8_t  lastMask_     = 0;
    bool     haveLastAll_  = false;
    bool     haveEver_[4]  = {false, false, false, false};
    uint8_t  failTicks_    = 0;
    uint32_t busErrors_    = 0;
    uint8_t  multiTurnMask_ = 0;
    int32_t  bootPos_[4]   = {0, 0, 0, 0};
};
