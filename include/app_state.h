#pragma once
// app_state.h — 跨核共享状态与队列消息结构（dev_plan P5）
// 枚举定义在纯头文件 app_types.h（协议解析核心进 native 单测需要，见 protocol_core）。
// 职责边界：Core0=USB 唯一写者、自服务 HELP/FEED/STOP 步进侧；
//           Core1=Serial1/FTServo 唯一拥有者，执行 PING/ZERO/JOG/PAIR/TORQUE/MOVE/STOP 舵机侧/DIAG_COLLECT。

#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include <freertos/portmacro.h>
#include "app_types.h"
#include "project_config.h"
#include "protocol_core.h"

// Core0→Core1 命令（cmdQueue 载荷）——与解析核心共用同一结构定义（消除双定义漂移风险）
using pcore::CmdMsg;

// Core1→Core0 事件（eventQueue 载荷）
struct EventMsg {
    Event type;
    int32_t a;
    int32_t pos;
    MoveFaultSnapshot moveFault; // MOVE/HOLD超时、过载和收绳行程不足时保存故障当拍数据
};

// 跨核共享状态：Core0 读（DIAG），Core1 每拍刷新；mux 保护
struct SharedState {
    SharedState()
        : mode(Mode::STANDBY), zeroed(false), fbValid(false),
          feedbackStale(true), multiTurnMask(0),
          x(0.0f), y(0.0f), z(0.0f),
          feedPos(0), feedRunning(false),
          busErrors(0), badReads(0), eventDropped(0) {
        mux = portMUX_INITIALIZER_UNLOCKED;
        for (int i = 0; i < 4; ++i) {
            zeroRef[i] = 0; zeroLen[i] = 0.0f;
            pos[i] = 0; load[i] = 0; voltage[i] = 0; temp[i] = 0;
        }
    }

    Mode mode;
    bool zeroed;
    bool fbValid;           // 四路反馈新鲜且绳长相容
    bool feedbackStale;
    uint8_t multiTurnMask;
    LoadHoldState holdState = LoadHoldState::OFF; // Core1采集DIAG时保存补紧状态
    float x, y, z;          // 正解位姿（z 为球面高度）

    // 进给轴（Core0/Stepper 直接维护）
    int32_t feedPos;
    bool feedRunning;

    // 舵机侧（Core1 维护）
    int32_t zeroRef[4];     // ZERO 参考原始计数
    float  zeroLen[4];      // ZERO 参考绳长（inverse(夹具姿态)）
    int32_t busErrors;      // 总线错误累计
    int32_t badReads;       // 坏读累计（|Δ|>2048 丢弃）
    int32_t pos[4];         // 多圈绝对计数
    int32_t load[4];
    uint16_t voltage[4];
    uint8_t  temp[4];
    uint32_t eventDropped;  // eventQueue 满丢最旧计数

    portMUX_TYPE mux;
};

extern SharedState gState;
