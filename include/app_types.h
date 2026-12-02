#pragma once
// app_types.h — 模式/命令/事件枚举（纯 C++，无任何板级依赖）
// 抽出独立头文件的理由：协议解析核心（protocol_core）需要进 native 单测，
// 而 app_state.h 引入 Arduino/freertos 头文件 → 枚举必须放在纯头文件里。

#include <stdint.h>

// 模式（guide §7 四状态；STANDBY 上电默认、任意模式可命令返回）
enum class Mode : uint8_t { STANDBY = 0, INIT, START, DEBUG };

enum class MovePhase : uint8_t { PRE_RELAXING, APPROACHING, TENSIONING };
enum class LoadHoldState : uint8_t { OFF, WAITING, MONITORING, ADJUSTING };

// 数值对应串口 TIMEOUT_1..4；阶段内序号另存于故障快照。
enum class MoveWaitStep : uint8_t {
    NONE = 0, PRE_RELAXING = 1, APPROACHING = 2, TENSION_SETTLING = 3, TENSION_STEP = 4
};

// 最近一次运动任务检查中阻止推进的条件，不把停止后的反馈当作故障原因。
enum class MoveWaitReason : uint8_t { NONE = 0, FEEDBACK, POSITION, MOVING, SETTLING, LOAD_CONFIRM, TENSION_LIMIT };

// MOVE 在真正开始执行前被拒绝的原因（与执行中失败区分，避免命令像丢了一样）。
enum class MoveRejectReason : uint8_t {
    NONE = 0, MODE, BUSY, NOT_ZEROED, NO_MULTITURN, NO_FEEDBACK, GEOMETRY, RANGE, RELAX_LIMIT, NOT_READY, YAW_RANGE
};

enum class StartFailure : uint8_t {
    ABORTED, BUSY, NOT_ZEROED, NO_MULTITURN, NO_FEEDBACK, WRITE_FAIL,
    TIMEOUT, OVERLOAD, CHECK_FAIL, FK_FAIL, INVALID_GEOMETRY
};

// 随故障事件传递的当拍快照；停止后 Load/位置会变，不能用后续 DIAG 代替。
struct MoveFaultSnapshot {
    float yawActual;
    float yawTarget;
    bool yawValid;
    MovePhase phase;
    MoveWaitStep waitStep;
    MoveWaitReason lastWaitReason;
    uint32_t stepIndex;
    uint32_t waitMs;
    uint32_t timeoutMs;
    uint32_t settledMs;
    int16_t position[4];
    int16_t goal[4];
    int16_t load[4];
    int16_t speed[4];
    uint8_t moving[4];
    uint8_t freshMask;
    bool residualValid;
    float lenResidual[4]; // 实测等效绳长 − 最后一次有效位姿反解绳长，mm
};

// Core0→Core1 命令（cmdQueue 载荷；HELP/FEED 为 Core0 自服务、不进队列）
enum class Cmd : uint8_t {
    NONE = 0,
    HELP,
    FEED,         // a=steps（0=连续）
    PING,         // id 1..4
    ZERO,         // x,y 默认 0,0
    JOG,          // id 1..4, delta 正=收绳
    PAIR,         // first_id∈{1,2}, delta 正=收绳
    TORQUE,       // id 1..4 或 0=all; a=0/1
    MOVE,         // x,y mm, yaw degrees
    STOP,
    MODE_CHANGE,  // mode
    DIAG_COLLECT,
};

// Core1→Core0 事件（eventQueue 载荷）
enum class Event : uint8_t {
    NONE = 0,
    MOVE_DONE,
    START_FAILED,
    HOLD_POSE_FAIL,
    MOVE_TIMEOUT,
    MOVE_CHECK_FAIL,
    STALL,             // a=舵机 id
    MODE_DEBUG_READY,
    MODE_STANDBY_READY,
    ZERO_DONE,         // a=0 成功 / -1 几何失败 / -2 无反馈 / -3 非多圈 / -4 模型参数无效
    DIAG_READY,
    PING_DONE,         // a=四路在位掩码（bit0..3 = ID 1..4）
    JOG_NO_FB,         // JOG/PAIR 时无新鲜反馈，未执行
    JOG_RANGE,         // a=0 JOG / 1 PAIR：目标超出软限位或多圈范围
    MODE_READY,        // a=Mode：模式已由 Core1 落定（INIT/START/STANDBY 的回执）
    MOVE_OVERLOAD,     // a=过载舵机 id，pos=当拍 Load；与真正超时区分
    HOLD_STARTED,
    HOLD_DONE,
    HOLD_TIMEOUT,
    HOLD_LIMIT,        // a=累计行程/多圈边界受限的通道掩码
    HOLD_OVERLOAD,     // a=舵机ID，pos=当拍Load
    MOVE_RANGE,        // Core1执行前重复校验活动空间失败
    MOVE_REJECTED,     // a=MoveRejectReason：开始执行前的拒绝，未动作、未关闭后台补紧
    MOVE_NO_FEEDBACK,  // 连续丢包超过 MOVE_FEEDBACK_LOST_MS，按通信故障中止
    MOVE_LANDING_FAIL, // 到位后正解与实际请求偏差超限（已尝试纠正）
    MOVE_FK_FAIL,      // 正解不成立：四路绳长彼此不一致或超出模型（断电/方向/几何问题）
    JOG_TIMEOUT,       // a=舵机ID：JOG/PAIR 超过预算，软件监视结束
    JOG_WRITE_FAIL,    // 写目标无应答（与超行程区分）
    ZERO_PRESET_MISMATCH, // a=超差通道掩码：上电首帧反馈与预设计数不一致
};
