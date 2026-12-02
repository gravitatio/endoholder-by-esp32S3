// main.cpp — 双核集成（多圈绝对位置版）
// 位置语义：舵机处于多圈绝对位置模式（内存表地址 9/11 = 0），pos[i] 为 ±30719 的有符号
//   绝对计数；圈数由舵机固件维护，固件不再做软件解卷。掉电圈数不保存，预设参考须匹配计数坐标。
// Core0 usbProtocolTask（1ms, prio2）：USB 唯一写者；解析→路由（HELP/FEED 自服务，
//   其余入队 Core1）；消费事件；DEBUG 透传 + +++ 转义。
// Core1 servoMotionTask（20ms, prio4）：Serial1/FTServo 唯一拥有者；模式落定、ZERO/JOG/PAIR/
//   MOVE/STOP/DIAG；每拍同步读反馈→正运动学。
// stepperISR（硬件定时器 2000µs）：只写 GPIO 寄存器。
// 跨核：gState.mode 由 Core1 唯一写；Core0 只读，并用 parseMode（含在途模式切换）解析命令。

#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/queue.h>
#include <cmath>
#include "project_config.h"
#include "app_state.h"
#include "protocol.h"
#include "protocol_core.h"
#include "kinematics.h"
#include "kinematics_yaw.h"
#include "zero_reference.h"
#include "device_math.h"
#include "move_plan.h"
#include "workspace.h"
#include "move_aux.h"
#include "load_hold.h"
#include "servo_bus.h"
#include "stepper.h"

// ---------- 队列 ----------
static SharedState gState;
static QueueHandle_t cmdQueue;   // Core0→Core1：CmdMsg
static QueueHandle_t eventQueue; // Core1→Core0：EventMsg
static QueueHandle_t stepQueue;  // ISR→Core0：StepEventMsg

// ---------- Core1 运动上下文 ----------
struct MotionCtx {
    ServoBus bus;
    kin::Model model{MODEL_R, MODEL_r, MODEL_h, MODEL_L};
    yawkin::Model yawModel{model, YAW_RADIUS_MM};
    yawkin::Pose pose{}; // internal angle, relative to ZERO (degrees)
    yawkin::Pose target{}, holdTarget{};
    bool poseValid = false;
    bool havePose = false;
    bool starting = false;
    float yawOrigin = 0;
    uint32_t operationStartMs = 0;
    uint8_t holdCorrections = 0;
    bool busActive = false;

    // MOVE 正式移动状态；起步放绳和终点张紧仍是独立阶段。
    volatile bool moveActive = false;
    int32_t moveGoalAbs[4]  = {0, 0, 0, 0};
    uint32_t moveDeadlineMs = 0;
    uint32_t moveWaitStartMs = 0;
    MoveWaitStep moveWaitStep = MoveWaitStep::NONE;
    uint32_t moveWaitStepIndex = 0;
    MoveWaitReason moveWaitReason = MoveWaitReason::NONE;
    // 反馈看门狗：连续无完整四路反馈的起始时刻（0=当前完整）
    uint32_t moveFbLostSinceMs = 0;
    bool moveFbLost = false;
    // 有界的保预紧落点纠正次数；纠正后重新复核Load
    uint8_t approachPass = 0;

    // 张力辅助状态
    MovePhase movePhase = MovePhase::APPROACHING;
    moveaux::Adjustment moveAux;
    moveaux::OverloadGuard moveOverload;
    moveaux::SettleGate moveSettled;
    moveaux::LoadHold loadHold;

    // JOG/PAIR 监视
    volatile bool jogActive = false;
    uint8_t jogFirst = 0;
    bool jogPair = false;
    int32_t jogGoalA = 0; // 多圈绝对目标（有符号）
    int32_t jogGoalB = 0;
    int32_t jogAnchorA = 0; // 堵转判定的位移锚点：有位移就跟随
    int32_t jogAnchorB = 0;
    uint32_t jogStartMs = 0;
    uint32_t lastBusTryMs = 0;
    uint32_t jogDeadlineMs = 0;
    uint8_t stallTicks = 0;

    // 周期诊断：电压/温度按路轮询，避免 DIAG 一次阻塞 8 次读
    uint8_t vcIndex = 0;
    // 上电预设 ZERO 与首帧反馈的一致性检查只做一次
    bool presetChecked = false;
    // 多圈模式补检
    uint32_t lastMtRetryMs = 0;
    uint8_t mtRetries = 0;
};
static MotionCtx gCtx;

// ---------- DEBUG 透传状态（Core0）----------
static bool dbgPass = false;
static int  escCount = 0;
static bool escArmed = false;

struct DiagReport {
    bool active = false;
    uint8_t nextLine = 0;
    Mode mode = Mode::STANDBY;
    bool yawReady = false;
    float yaw = 0, targetYaw = 0;
    bool zeroed = false;
    bool fbValid = false;
    bool feedbackStale = true;
    uint8_t multiTurnMask = 0;
    LoadHoldState holdState = LoadHoldState::OFF;
    float x = 0.0f, y = 0.0f, z = 0.0f;
    int32_t pos[4] = {0, 0, 0, 0};
    int32_t load[4] = {0, 0, 0, 0};
    uint16_t voltage[4] = {0, 0, 0, 0};
    uint8_t temp[4] = {0, 0, 0, 0};
    int32_t busErrors = 0;
    int32_t stepPos = 0;
    bool stepRunning = false;
    uint32_t stepDropped = 0;
    uint32_t eventDropped = 0;
    int32_t zeroRef[4] = {0, 0, 0, 0};
    float zeroLen[4] = {0.0f, 0.0f, 0.0f, 0.0f};
};
static DiagReport gDiag;

// 解析用模式：包含已入队但 Core1 尚未落定的模式切换（INIT\nZERO 连发不再被旧模式拒绝）
static Mode parseMode = Mode::STANDBY;
static uint32_t queuedModeSequence = 0;

// An older mode reply must not replace a newer queued INIT/START/etc.
static void refreshParseMode() {
    portENTER_CRITICAL(&gState.mux);
    if (gState.appliedModeSequence == queuedModeSequence) parseMode = gState.mode;
    portEXIT_CRITICAL(&gState.mux);
}

// ---------- 工具 ----------
static bool feedbackOk() {
    return gCtx.bus.haveRaw() && !gCtx.bus.feedbackStale();
}

// 立即以当前位置为四路目标（刹停在途运动）；无新鲜反馈时不写，防冲错位置
static void holdServos() {
    if (!feedbackOk()) return;
    int16_t cur[4];
    for (int i = 0; i < 4; ++i) cur[i] = gCtx.bus.pos[i];
    gCtx.bus.syncWritePos(cur, SERVO_HOLD_SPEED);
}

static void setMode(Mode m) {
    portENTER_CRITICAL(&gState.mux);
    gState.mode = m;
    portEXIT_CRITICAL(&gState.mux);
}

static void currentLen(float len[4]) {
    for (int i = 0; i < 4; ++i)
        len[i] = dmath::cableLengthFromPosition(gCtx.bus.pos[i], gState.zeroRef[i],
                                               gState.zeroLen[i], SERVO_CABLE_LENGTH_SIGN[i],
                                               gCtx.bus.load[i], gState.zeroLoad[i],
                                               SERVO_COMPLIANCE_ENABLE
                                                   ? SERVO_COMPLIANCE_MM_PER_LOAD[i] : 0.0f);
}

static void postEvent(const EventMsg& ev) {
    if (xQueueSend(eventQueue, &ev, 0) != pdTRUE) {
        EventMsg drop;
        xQueueReceive(eventQueue, &drop, 0);
        xQueueSend(eventQueue, &ev, 0);
        portENTER_CRITICAL(&gState.mux);
        ++gState.eventDropped;
        portEXIT_CRITICAL(&gState.mux);
    }
}

static void sendEvent(Event type, int32_t a = 0, int32_t pos = 0) {
    EventMsg ev{};
    ev.type = type;
    ev.a = a;
    ev.pos = pos;
    postEvent(ev);
}

// JOG/PAIR 软限位参考：已 ZERO 用参考计数，否则用上电位置
static int32_t travelRef(int i) {
    return gState.zeroed ? gState.zeroRef[i] : gCtx.bus.posAtInit(i);
}

static bool travelOk(int i, int32_t target) {
    if (!gCtx.bus.multiTurnOk()) return target >= SERVO_COUNT_MIN && target <= SERVO_COUNT_MAX;
    if (SERVO_TRAVEL_LIMIT_COUNTS <= 0) return true;
    const int32_t ref = travelRef(i);
    return target >= ref - SERVO_TRAVEL_LIMIT_COUNTS &&
           target <= ref + SERVO_TRAVEL_LIMIT_COUNTS;
}

static void abortMove(Event reason = Event::MOVE_TIMEOUT, int overloadedAxis = -1);
static void startApproachFromHere();

static void invalidateYaw() {
    portENTER_CRITICAL(&gState.mux);
    gState.yawReady = false;
    gState.startPending = false;
    portEXIT_CRITICAL(&gState.mux);
}

static void cancelStart() {
    if (gCtx.starting) {
        gCtx.starting = false;
        invalidateYaw();
        sendEvent(Event::START_FAILED, (int32_t)StartFailure::ABORTED);
    }
}

static bool poseClose(const yawkin::Pose& actual, const yawkin::Pose& target) {
    return std::fabs(actual.x-target.x) <= FWD_KIN_TOL_MM &&
           std::fabs(actual.y-target.y) <= FWD_KIN_TOL_MM &&
           std::fabs(actual.yaw-target.yaw) <= YAW_DONE_TOL_DEG;
}

// Add geometric correction to the loaded target, preserving its tension bias.
static bool correctedGoals(const yawkin::Pose& target, const int16_t active[4], int16_t out[4]) {
    if (!gCtx.poseValid || std::hypot(target.x-gCtx.pose.x,target.y-gCtx.pose.y) > MOVE_LANDING_RETRY_MM ||
        std::fabs(target.yaw-gCtx.pose.yaw) > YAW_CORRECTION_MAX_DEG) return false;
    float want[4], actual[4];
    if (!gCtx.yawModel.inverse(target,want) || !gCtx.yawModel.inverse(gCtx.pose,actual)) return false;
    int32_t candidate[4];
    for (int i=0;i<4;++i) {
        candidate[i]=(int32_t)std::lround(active[i]+SERVO_CABLE_LENGTH_SIGN[i]*K_COUNTS_PER_MM*(want[i]-actual[i]));
        if (candidate[i]!=dmath::clampMultiTurn(candidate[i])) return false;
    }
    for (int i=0;i<4;++i) out[i]=(int16_t)candidate[i];
    return true;
}

static void beginStart() {
    StartFailure reason = StartFailure::BUSY;
    bool rejected = true;
    if (gCtx.moveActive || gCtx.jogActive || gCtx.starting) {}
    else if (!gCtx.model.valid()) reason=StartFailure::INVALID_GEOMETRY;
    else if (!gState.zeroed) reason=StartFailure::NOT_ZEROED;
    else if (!gCtx.busActive || !gCtx.bus.multiTurnOk()) reason=StartFailure::NO_MULTITURN;
    else if (!gCtx.bus.syncFeedback()) reason=StartFailure::NO_FEEDBACK;
    else rejected=false;
    if (rejected) { sendEvent(Event::START_FAILED,(int32_t)reason); return; }
    gCtx.loadHold.stop();
    invalidateYaw();
    holdServos();
    if (!gCtx.bus.setTorqueAll(true)) {
        sendEvent(Event::START_FAILED,(int32_t)StartFailure::WRITE_FAIL);
        return;
    }
    setMode(Mode::START);
    gCtx.starting=gCtx.moveActive=true;
    gCtx.poseValid=false;
    gCtx.operationStartMs=millis();
    gCtx.moveFbLost=false;
    gCtx.approachPass=0;
    gCtx.movePhase=MovePhase::TENSIONING;
    gCtx.moveWaitStep=MoveWaitStep::TENSION_SETTLING;
    gCtx.moveWaitStepIndex=0;
    gCtx.moveWaitReason=MoveWaitReason::SETTLING;
    gCtx.moveAux.beginTension(gCtx.bus.pos);
    gCtx.moveSettled.reset(); gCtx.moveOverload.reset();
    gCtx.moveWaitStartMs=millis();
    gCtx.moveDeadlineMs=millis()+moveaux::scaledTimeout(MOVE_AUX_TIMEOUT_MS);
    portENTER_CRITICAL(&gState.mux);
    gState.startPending=true;
    portEXIT_CRITICAL(&gState.mux);
}

// ---------- Core1：命令执行 ----------
static void handleCmd(const CmdMsg& cmd) {
    switch (cmd.type) {
    case Cmd::MODE_CHANGE: {
        if (cmd.mode == Mode::START) {
            beginStart();
            portENTER_CRITICAL(&gState.mux);
            gState.appliedModeSequence = cmd.modeSequence;
            portEXIT_CRITICAL(&gState.mux);
            break;
        }
        cancelStart();
        invalidateYaw();
        gCtx.loadHold.stop();
        gCtx.moveActive = false;
        gCtx.jogActive = false;
        // Core1 是 gState.mode 的唯一写者；模式副作用全部在此收口。
        if (cmd.mode == Mode::INIT) {
            Stepper::stop();
            holdServos();
            gCtx.bus.setTorqueAll(false); // 五步流程：进 INIT 即松转矩
            setMode(Mode::INIT);
            sendEvent(Event::MODE_READY, (int32_t)Mode::INIT);
        } else if (cmd.mode == Mode::STANDBY) {
            bool recovered = false;
            if (!gCtx.busActive) {
                // 从 DEBUG 透传恢复：重新接管总线 + Ping 四路。
                gCtx.busActive = gCtx.bus.init();
                // 多圈模式下圈数由舵机维护，Serial1 重开不丢参考；仅当模式不可用时作废 ZERO
                if (!gCtx.bus.multiTurnOk()) {
                    portENTER_CRITICAL(&gState.mux);
                    gState.zeroed = false;
                    gState.fbValid = false;
                    portEXIT_CRITICAL(&gState.mux);
                }
                recovered = true;
            } else {
                holdServos();
            }
            setMode(Mode::STANDBY);
            sendEvent(recovered ? Event::MODE_STANDBY_READY : Event::MODE_READY,
                      (int32_t)Mode::STANDBY);
        } else { // DEBUG
            Stepper::stop();
            holdServos();          // 先刹停再交出发送权，避免透传期间继续冲目标
            gCtx.bus.shutdown();
            gCtx.busActive = false;
            setMode(Mode::DEBUG);
            sendEvent(Event::MODE_DEBUG_READY);
        }
        portENTER_CRITICAL(&gState.mux);
        gState.appliedModeSequence = cmd.modeSequence;
        portEXIT_CRITICAL(&gState.mux);
        break;
    }
    case Cmd::PING: {
        int mask = 0;
        for (int i = 0; i < 4; ++i)
            if (gCtx.bus.ping(SERVO_IDS[i])) mask |= (1 << i);
        sendEvent(Event::PING_DONE, mask);
        break;
    }
    case Cmd::ZERO: {
        if (!gCtx.model.valid()) { sendEvent(Event::ZERO_DONE, -4); break; }
        // 多圈模式不可用时无法建立绝对参考（掉电后只有单圈值）
        if (!gCtx.bus.multiTurnOk()) { sendEvent(Event::ZERO_DONE, -3); break; }
        // 必须四路全部解码成功才建参考：丢包路的 pos 是陈旧值
        if (!gCtx.bus.syncFeedback() || !gCtx.bus.haveRaw() || gCtx.bus.feedbackStale()) {
            sendEvent(Event::ZERO_DONE, -2);
            break;
        }
        float len[4];
        if (!gCtx.model.inverse(cmd.x, cmd.y, len)) { sendEvent(Event::ZERO_DONE,-1); break; }
        invalidateYaw();
        gCtx.pose = {cmd.x,cmd.y,0};
        gCtx.havePose = false;
        gCtx.poseValid = false;
        portENTER_CRITICAL(&gState.mux);
        for (int i = 0; i < 4; ++i) {
            gState.zeroRef[i] = gCtx.bus.pos[i];
            gState.zeroLen[i] = len[i];
            gState.zeroLoad[i] = gCtx.bus.load[i];
        }
        gState.zeroed = true;
        portEXIT_CRITICAL(&gState.mux);
        sendEvent(Event::ZERO_DONE, 0);
        break;
    }
    case Cmd::JOG:
    case Cmd::PAIR: {
        const bool pair = (cmd.type == Cmd::PAIR);
        const int first  = cmd.id - 1;
        const int second = first + 2;
        gCtx.bus.syncFeedback();
        if (!gCtx.bus.axisFresh(first) || (pair && !gCtx.bus.axisFresh(second))) {
            sendEvent(Event::JOG_NO_FB, pair ? 1 : 0);
            break;
        }
        // JOG/PAIR 正 delta=收绳，换为统一的绳长增量（正=放绳）后计算设备目标。
        int32_t tgtA = dmath::positionAfterCableDelta(gCtx.bus.pos[first], -cmd.a,
                                                     SERVO_CABLE_LENGTH_SIGN[first]);
        if (!travelOk(first, tgtA)) { sendEvent(Event::JOG_RANGE, pair ? 1 : 0); break; }
        int32_t tgtB = tgtA;
        if (pair) {
            tgtB = dmath::positionAfterCableDelta(gCtx.bus.pos[second], -cmd.a,
                                                 SERVO_CABLE_LENGTH_SIGN[second]);
            if (!travelOk(second, tgtB)) { sendEvent(Event::JOG_RANGE, 1); break; }
        }
        gCtx.bus.setTorque(SERVO_IDS[first], true); // INIT 下转矩关，点动自动恢复
        if (!gCtx.bus.writePos(SERVO_IDS[first], (int16_t)tgtA, SERVO_JOG_SPEED)) {
            sendEvent(Event::JOG_WRITE_FAIL, SERVO_IDS[first]);
            break;
        }
        gCtx.jogGoalA = tgtA;
        gCtx.jogGoalB = tgtB;
        if (pair) {
            gCtx.bus.setTorque(SERVO_IDS[second], true);
            if (!gCtx.bus.writePos(SERVO_IDS[second], (int16_t)tgtB, SERVO_JOG_SPEED)) {
                sendEvent(Event::JOG_WRITE_FAIL, SERVO_IDS[second]);
                break;
            }
        }
        gCtx.jogActive = true;
        gCtx.jogFirst  = first;
        gCtx.jogPair   = pair;
        gCtx.stallTicks = 0;
        // 堵转判定的位移锚点从本次点动起点开始算
        gCtx.jogAnchorA = gCtx.bus.pos[first];
        gCtx.jogAnchorB = pair ? gCtx.bus.pos[second] : gCtx.jogAnchorA;
        gCtx.jogStartMs = millis();
        const int64_t mag = cmd.a < 0 ? -(int64_t)cmd.a : (int64_t)cmd.a;
        uint32_t ms = (uint32_t)(mag * 1000 / SERVO_JOG_COUNTS_PER_S);
        gCtx.jogDeadlineMs = millis() + ms * JOG_TIMEOUT_FACTOR + JOG_TIMEOUT_MARGIN_MS;
        break;
    }
    case Cmd::TORQUE: {
        if (cmd.id == 0) gCtx.bus.setTorqueAll(cmd.a != 0);
        else gCtx.bus.setTorque(SERVO_IDS[cmd.id - 1], cmd.a != 0);
        break;
    }
    case Cmd::MOVE: {
        if (!workspace::containsYaw(cmd.yaw)) {
            sendEvent(Event::MOVE_REJECTED,(int32_t)MoveRejectReason::YAW_RANGE); break;
        }
        if (!gState.yawReady || gCtx.starting) {
            sendEvent(Event::MOVE_REJECTED,(int32_t)MoveRejectReason::NOT_READY); break;
        }
        // 所有拒绝都在"开始执行"之前，必须给出原因事件，不能让上位机等一个不会来的结果。
        if (!workspace::contains(cmd.x, cmd.y)) {
            sendEvent(Event::MOVE_RANGE);
            break;
        }
        // 竞态保险（Core0 已有 busy / multi-turn / feedback 前置校验）
        if (gState.mode != Mode::START) {
            sendEvent(Event::MOVE_REJECTED, (int32_t)MoveRejectReason::MODE);
            break;
        }
        if (gCtx.moveActive) {
            sendEvent(Event::MOVE_REJECTED, (int32_t)MoveRejectReason::BUSY);
            break;
        }
        if (!gState.zeroed) {
            sendEvent(Event::MOVE_REJECTED, (int32_t)MoveRejectReason::NOT_ZEROED);
            break;
        }
        if (!gCtx.busActive || !gCtx.bus.multiTurnOk()) {
            sendEvent(Event::MOVE_REJECTED, (int32_t)MoveRejectReason::NO_MULTITURN);
            break;
        }
        if (!feedbackOk()) {
            sendEvent(Event::MOVE_REJECTED, (int32_t)MoveRejectReason::NO_FEEDBACK);
            break;
        }
        if (!gCtx.bus.syncFeedback()) {
            sendEvent(Event::MOVE_REJECTED, (int32_t)MoveRejectReason::NO_FEEDBACK);
            break;
        }
        float len[4];
        const yawkin::Pose target{cmd.x,cmd.y,gCtx.yawOrigin+cmd.yaw};
        if (!gCtx.yawModel.inverse(target, len)) {
            sendEvent(Event::MOVE_REJECTED, (int32_t)MoveRejectReason::GEOMETRY);
            break;
        }
        bool inRange = true;
        for (int i = 0; i < 4; ++i) {
            int32_t goal = dmath::positionFromCableLength(len[i], gState.zeroLen[i],
                                                         gState.zeroRef[i], SERVO_CABLE_LENGTH_SIGN[i]);
            int32_t clamped = dmath::clampMultiTurn(goal);
            if (clamped != goal) inRange = false;
            gCtx.moveGoalAbs[i] = clamped;
        }
        if (!inRange) {
            // 超出多圈范围（几何检查已挡住，双保险）
            sendEvent(Event::MOVE_REJECTED, (int32_t)MoveRejectReason::RANGE);
            break;
        }
        if (!gCtx.moveAux.beginRelax(gCtx.bus.pos, SERVO_CABLE_LENGTH_SIGN)) {
            sendEvent(Event::MOVE_REJECTED, (int32_t)MoveRejectReason::RELAX_LIMIT);
            break;
        }

        // 全部检查通过后才关后台补紧：被拒绝的 MOVE 不应让补紧永久停摆。
        gCtx.loadHold.stop();
        gCtx.target = target;
        gCtx.operationStartMs = millis();
        portENTER_CRITICAL(&gState.mux);
        gState.targetYaw = cmd.yaw;
        portEXIT_CRITICAL(&gState.mux);
        gCtx.moveActive = true;
        gCtx.approachPass = 0;
        gCtx.moveFbLost = false;
        gCtx.movePhase = MovePhase::PRE_RELAXING;
        gCtx.moveWaitStep = MoveWaitStep::PRE_RELAXING;
        gCtx.moveWaitStepIndex = 1;
        gCtx.moveWaitReason = MoveWaitReason::POSITION;
        gCtx.moveSettled.reset();
        gCtx.moveOverload.reset();
        gCtx.moveWaitStartMs = millis();
        gCtx.moveDeadlineMs = gCtx.moveWaitStartMs + moveaux::scaledTimeout(MOVE_AUX_TIMEOUT_MS);
        // 无论起始 Load 多小，都先放绳；固定目标仅下发一次，后续等四路反馈到位。
        gCtx.bus.syncWritePos(gCtx.moveAux.goal, SERVO_JOG_SPEED);
        break;
    }
    case Cmd::STOP: {
        cancelStart();
        gCtx.loadHold.stop();
        gCtx.moveActive = false;
        gCtx.jogActive  = false;
        holdServos();
        break;
    }
    case Cmd::DIAG_COLLECT: {
        portENTER_CRITICAL(&gState.mux);
        gState.holdState = gCtx.starting ? LoadHoldState::WAITING
            : !gCtx.loadHold.enabled() ? LoadHoldState::OFF
            : gCtx.loadHold.adjusting() ? LoadHoldState::ADJUSTING : LoadHoldState::MONITORING;
        for (int i = 0; i < 4; ++i) {
            gState.pos[i]  = gCtx.bus.pos[i];
            gState.load[i] = gCtx.bus.load[i];
        }
        gState.busErrors = (int32_t)gCtx.bus.busErrors();
        gState.feedbackStale = gCtx.bus.feedbackStale();
        gState.multiTurnMask = gCtx.bus.multiTurnMask();
        portEXIT_CRITICAL(&gState.mux);
        // 电压/温度由运动任务每拍轮询一路并缓存；这里不再同步阻塞 8 次读，
        // 避免 MOVE 执行期间 DIAG 把控制拍拖到 80 ms。
        sendEvent(Event::DIAG_READY);
        break;
    }
    default:
        break;
    }
}

// ---------- Core1：MOVE 正式移动规划 ----------
// 放绳完成后一次下发最终目标；四路只按全行程比例配速，不在中间目标停稳。
static uint32_t approachTimeout(const moveplan::ApproachPlan& plan) {
    const uint32_t base = (uint32_t)(plan.durationMs * MOVE_TIMEOUT_FACTOR) +
        MOVE_TIMEOUT_MARGIN_MS + MOVE_LOAD_SETTLE_MS +
        (MOVE_OVERLOAD_TICKS - 1) * MOTION_TASK_PERIOD_MS;
    return moveaux::scaledTimeout(base);
}

static void startApproachFromHere() {
    int32_t current[4];
    for (int axis = 0; axis < 4; ++axis) current[axis] = gCtx.bus.pos[axis];

    const moveplan::ApproachPlan plan =
        moveplan::makeApproachPlan(current, gCtx.moveGoalAbs, gCtx.target.yaw-gCtx.pose.yaw);
    gCtx.movePhase = MovePhase::APPROACHING;
    gCtx.moveWaitStep = MoveWaitStep::APPROACHING;
    gCtx.moveWaitStepIndex = 1;
    gCtx.moveWaitReason = MoveWaitReason::POSITION;
    gCtx.moveSettled.reset();
    gCtx.moveOverload.reset();
    int16_t target[4];
    for (int axis = 0; axis < 4; ++axis) target[axis] = (int16_t)gCtx.moveGoalAbs[axis];
    gCtx.bus.syncWritePos(target, plan.speed);
    gCtx.moveWaitStartMs = millis();
    gCtx.moveDeadlineMs = gCtx.moveWaitStartMs + approachTimeout(plan);
}

static void finishMove() {
    if (!gCtx.poseValid) { abortMove(Event::MOVE_FK_FAIL); return; }
    if (gCtx.starting) {
        gCtx.yawOrigin=gCtx.pose.yaw;
        gCtx.target=gCtx.pose;
        gCtx.starting=false;
        portENTER_CRITICAL(&gState.mux);
        gState.startPending=false;
        gState.yawReady=true;
        gState.yaw=gState.targetYaw=0;
        portEXIT_CRITICAL(&gState.mux);
    } else if (!poseClose(gCtx.pose,gCtx.target)) {
        int16_t corrected[4];
        if (MOVE_LANDING_RETRY_ENABLE && gCtx.approachPass < POSE_CORRECTION_MAX_PASSES &&
            correctedGoals(gCtx.target,gCtx.moveAux.goal,corrected)) {
            for(int i=0;i<4;++i) gCtx.moveGoalAbs[i]=corrected[i];
            ++gCtx.approachPass;
            startApproachFromHere();
            return;
        }
        abortMove(Event::MOVE_LANDING_FAIL);
        return;
    } else {
        gCtx.moveActive=false;
        gCtx.holdTarget=gCtx.target;
        gCtx.holdCorrections=0;
        gCtx.loadHold.arm(gCtx.bus.pos,gCtx.moveAux.goal);
        sendEvent(Event::MOVE_DONE);
        return;
    }
    // Initial START: keep the loaded targets, expose zero only once.
    gCtx.moveActive=false;
    gCtx.holdTarget=gCtx.target;
    gCtx.holdCorrections=0;
    gCtx.loadHold.arm(gCtx.bus.pos,gCtx.moveAux.goal);
    sendEvent(Event::MODE_READY,(int32_t)Mode::START);
}

static void abortMove(Event reason, int overloadedAxis) {
    EventMsg ev{};
    ev.type = reason;
    ev.moveFault.yawActual=gCtx.pose.yaw-gCtx.yawOrigin;
    ev.moveFault.yawTarget=gCtx.target.yaw-gCtx.yawOrigin;
    ev.moveFault.yawValid=gCtx.poseValid && gState.yawReady;
    if (reason == Event::MOVE_FK_FAIL && gCtx.havePose && feedbackOk()) {
        float observed[4], reference[4];
        currentLen(observed);
        if (gCtx.yawModel.inverse(gCtx.pose, reference)) {
            ev.moveFault.residualValid = true;
            for (int i = 0; i < 4; ++i)
                ev.moveFault.lenResidual[i] = observed[i] - reference[i];
        }
    }
    if (reason==Event::MOVE_LANDING_FAIL) {
        ev.a=(int32_t)std::lround((gCtx.pose.x-gCtx.target.x)*100);
        ev.pos=(int32_t)std::lround((gCtx.pose.y-gCtx.target.y)*100);
    }
    if (gCtx.starting) {
        ev.type=Event::START_FAILED;
        ev.a=(int32_t)(reason==Event::MOVE_NO_FEEDBACK ? StartFailure::NO_FEEDBACK :
            reason==Event::MOVE_OVERLOAD ? StartFailure::OVERLOAD :
            reason==Event::MOVE_CHECK_FAIL ? StartFailure::CHECK_FAIL :
            reason==Event::MOVE_FK_FAIL ? StartFailure::FK_FAIL : StartFailure::TIMEOUT);
        gCtx.starting=false;
        invalidateYaw();
    }
    if (overloadedAxis >= 0 && ev.type!=Event::START_FAILED) {
        ev.a = SERVO_IDS[overloadedAxis];
        ev.pos = gCtx.bus.load[overloadedAxis];
    }
    ev.moveFault.phase = gCtx.movePhase;
    ev.moveFault.waitStep = gCtx.moveWaitStep;
    ev.moveFault.stepIndex = gCtx.moveWaitStepIndex;
    ev.moveFault.lastWaitReason = gCtx.moveWaitReason;
    ev.moveFault.waitMs = millis() - gCtx.moveWaitStartMs;
    ev.moveFault.timeoutMs = gCtx.moveDeadlineMs - gCtx.moveWaitStartMs;
    ev.moveFault.settledMs = gCtx.moveSettled.confirmedMs();
    for (int i = 0; i < 4; ++i) {
        ev.moveFault.position[i] = gCtx.bus.pos[i];
        ev.moveFault.goal[i] = (int16_t)(gCtx.movePhase == MovePhase::APPROACHING
            ? gCtx.moveGoalAbs[i] : gCtx.moveAux.goal[i]);
        ev.moveFault.load[i] = gCtx.bus.load[i];
        ev.moveFault.speed[i] = gCtx.bus.speed[i];
        ev.moveFault.moving[i] = gCtx.bus.moving[i];
        if (gCtx.bus.axisFresh(i)) ev.moveFault.freshMask |= (uint8_t)(1u << i);
    }
    gCtx.moveActive = false;
    holdServos(); // 有可用反馈时撤销在途目标，避免超时后仍追踪旧目标
    postEvent(ev);
}

static void advanceMove() {
    using Phase = MovePhase;

    if ((uint32_t)(millis()-gCtx.operationStartMs) >
        (gCtx.starting ? START_TENSION_TIMEOUT_MS : MOVE_OPERATION_TIMEOUT_MS)) {
        abortMove(); return;
    }
    uint8_t freshMask = 0;
    for (int i = 0; i < 4; ++i)
        if (gCtx.bus.axisFresh(i)) freshMask |= (uint8_t)(1u << i);

    if (freshMask != 0x0F) {
        // 反馈不完整的拍不推进阶段、也不消耗运动预算（截止时间整体后移），
        // 否则总线抖动会被记成 TIMEOUT_1/3/4。通信故障单独由看门狗报告。
        gCtx.moveDeadlineMs += MOTION_TASK_PERIOD_MS;
        gCtx.moveWaitReason = MoveWaitReason::FEEDBACK;
        const uint32_t now = millis();
        gCtx.moveSettled.update(gCtx.bus.pos, gCtx.bus.speed, gCtx.bus.moving,
                                freshMask, now, gCtx.movePhase); // 只冻结，不清零
        gCtx.moveOverload.update(gCtx.bus.load, freshMask);       // 同上：计入丢包间隔
        if (!gCtx.moveFbLost) { gCtx.moveFbLost = true; gCtx.moveFbLostSinceMs = now; }
        if ((uint32_t)(now - gCtx.moveFbLostSinceMs) >= MOVE_FEEDBACK_LOST_MS) {
            gCtx.moveFbLost = false;
            abortMove(Event::MOVE_NO_FEEDBACK);
        }
        return;
    }
    gCtx.moveFbLost = false;

    if ((int32_t)(millis() - gCtx.moveDeadlineMs) > 0) {
        abortMove();
        return;
    }

    // 张紧先确认实际停稳再判断Load，不以未到目标的位置误差阻挡Load判定。
    int32_t goal[4];
    for (int i = 0; i < 4; ++i) {
        goal[i] = gCtx.movePhase == Phase::APPROACHING
            ? gCtx.moveGoalAbs[i] : gCtx.moveAux.goal[i];
    }
    const bool correcting = gCtx.movePhase == Phase::APPROACHING && gCtx.approachPass > 0;
    const Phase settlePhase = correcting ? Phase::TENSIONING : gCtx.movePhase;
    if (gCtx.movePhase != Phase::TENSIONING && !correcting &&
        !moveaux::atGoal(gCtx.bus.pos, goal, gCtx.movePhase)) {
        gCtx.moveWaitReason = MoveWaitReason::POSITION;
        gCtx.moveSettled.reset();
        gCtx.moveOverload.reset();
        return;
    }
    if (!gCtx.moveSettled.update(gCtx.bus.pos, gCtx.bus.speed, gCtx.bus.moving,
                                freshMask, millis(), settlePhase)) {
        gCtx.moveWaitReason = MoveWaitReason::SETTLING;
        if (moveaux::motionDetected(gCtx.bus.speed, gCtx.bus.moving, settlePhase))
            gCtx.moveWaitReason = MoveWaitReason::MOVING;
        gCtx.moveOverload.reset();
        return;
    }

    // ── PRE_RELAXING：起步四路各放绳，等固定目标实际到位 ────────────────
    if (gCtx.movePhase == Phase::PRE_RELAXING) {
        startApproachFromHere();
        return;
    }

    // ── TENSIONING：到达原几何目标后，再逐路小步收绳 ────────────────────
    if (gCtx.movePhase == Phase::TENSIONING) {
        const int overloaded=gCtx.moveOverload.update(gCtx.bus.load,freshMask,0x0F);
        if (overloaded>=0) { abortMove(Event::MOVE_OVERLOAD,overloaded); return; }
        for(int i=0;i<4;++i) if(gCtx.bus.load[i]>=MOVE_LOAD_HARD_ABORT) {
            gCtx.moveWaitReason=MoveWaitReason::LOAD_CONFIRM; return;
        }
        int16_t previousGoal[4];
        for (int i = 0; i < 4; ++i) previousGoal[i] = gCtx.moveAux.goal[i];
        const bool allDone = gCtx.moveAux.advanceTension(gCtx.bus.pos, gCtx.bus.load,
                                                       SERVO_CABLE_LENGTH_SIGN, 0x0F);
        if (gCtx.moveAux.limitMask() != 0) {
            for (int i = 0; i < 4; ++i) gCtx.moveAux.goal[i] = previousGoal[i];
            gCtx.moveWaitReason = MoveWaitReason::TENSION_LIMIT;
            abortMove(Event::MOVE_CHECK_FAIL);
            return;
        }
        bool changed = false;
        for (int i = 0; i < 4; ++i)
            if (previousGoal[i] != gCtx.moveAux.goal[i]) changed = true;
        if (changed) gCtx.bus.syncWritePos(gCtx.moveAux.goal, SERVO_JOG_SPEED);
        if (allDone) {
            finishMove();
        } else if (changed) {
            // 每次追加目标都重新确认实际停稳，再评估静态Load。
            gCtx.moveWaitStep = MoveWaitStep::TENSION_STEP;
            ++gCtx.moveWaitStepIndex;
            gCtx.moveWaitReason = MoveWaitReason::POSITION;
            gCtx.moveSettled.reset();
            gCtx.moveWaitStartMs = millis();
            gCtx.moveDeadlineMs = gCtx.moveWaitStartMs + moveaux::scaledTimeout(MOVE_AUX_TIMEOUT_MS);
        } else {
            gCtx.moveWaitReason = MoveWaitReason::POSITION;
        }
        return;
    }

    // ── APPROACHING：只在最终目标到位停稳后检查静态Load ────────────────
    gCtx.moveWaitReason = MoveWaitReason::LOAD_CONFIRM;
    // 已经进入到位窗口的通道：此时的高负载是保持张力，只有硬上限才判过载。
    uint8_t converged = 0;
    const int32_t convTol = moveaux::positionTolerance(Phase::APPROACHING);
    for (int i = 0; i < 4; ++i) {
        int32_t err = (int32_t)gCtx.bus.pos[i] - goal[i];
        if (err < 0) err = -err;
        if (correcting || err <= convTol) converged |= (uint8_t)(1u << i);
    }
    const int overloaded = gCtx.moveOverload.update(gCtx.bus.load, freshMask, converged);
    if (overloaded >= 0) {
        abortMove(Event::MOVE_OVERLOAD, overloaded);
        return;
    }
    for(int i=0;i<4;++i) if(gCtx.bus.load[i]>=MOVE_LOAD_HARD_ABORT) return;
    // Corrective approaches also recheck tension before declaring DONE.
    // 正式移动只下发一次；终点停稳后以当前实际位置为张紧基准。
    gCtx.movePhase = Phase::TENSIONING;
    gCtx.moveWaitStep = MoveWaitStep::TENSION_SETTLING;
    gCtx.moveWaitStepIndex = 0;
    gCtx.moveWaitReason = MoveWaitReason::SETTLING;
    gCtx.moveAux.beginTension(gCtx.bus.pos, gCtx.moveGoalAbs);
    gCtx.moveSettled.reset();
    gCtx.moveWaitStartMs = millis();
    gCtx.moveDeadlineMs = gCtx.moveWaitStartMs + moveaux::scaledTimeout(MOVE_AUX_TIMEOUT_MS);
}

// ---------- Core1：START空闲时的最低Load保持（MOVE中不运行）----------
static void advanceLoadHold() {
    if (gState.mode != Mode::START || gCtx.moveActive || gCtx.jogActive ||
        !gState.zeroed || !gCtx.bus.multiTurnOk()) return;
    uint8_t freshMask = 0;
    for (int i = 0; i < 4; ++i)
        if (gCtx.bus.axisFresh(i)) freshMask |= (uint8_t)(1u << i);
    const bool wasAdjusting = gCtx.loadHold.adjusting();
    const uint32_t now = millis();
    using Result = moveaux::HoldResult;
    const Result result = gCtx.loadHold.update(gCtx.bus.pos, gCtx.bus.load, gCtx.bus.speed,
                                               gCtx.bus.moving, freshMask, now, SERVO_CABLE_LENGTH_SIGN);
    if (!wasAdjusting && gCtx.loadHold.adjusting()) sendEvent(Event::HOLD_STARTED);
    if (gCtx.loadHold.enabled() && freshMask==0x0F &&
        gCtx.loadHold.settledMs()>=MOVE_LOAD_SETTLE_MS &&
        (result==Result::RESTORED || (result==Result::NONE && !gCtx.loadHold.adjusting() &&
                                    gCtx.loadHold.waitReason()==MoveWaitReason::NONE))) {
        if (!gCtx.poseValid || !poseClose(gCtx.pose,gCtx.holdTarget)) {
            int16_t corrected[4];
            if (gCtx.holdCorrections < POSE_CORRECTION_MAX_PASSES &&
                correctedGoals(gCtx.holdTarget,gCtx.loadHold.goal(),corrected)) {
                int32_t current[4], goal[4];
                for (int i = 0; i < 4; ++i) {
                    current[i] = gCtx.bus.pos[i];
                    goal[i] = corrected[i];
                }
                const auto plan = moveplan::makeApproachPlan(current, goal,
                    gCtx.holdTarget.yaw - gCtx.pose.yaw);
                if (gCtx.loadHold.retarget(corrected, now, approachTimeout(plan))) {
                    ++gCtx.holdCorrections;
                    gCtx.bus.syncWritePos(corrected, plan.speed);
                    return;
                }
            }
            gCtx.loadHold.stop(); holdServos(); sendEvent(Event::HOLD_POSE_FAIL);
            return;
        }
    }
    if (result == Result::TARGET_CHANGED) {
        gCtx.bus.syncWritePos(gCtx.loadHold.goal(), SERVO_JOG_SPEED);
    } else if (result == Result::RESTORED) {
        sendEvent(Event::HOLD_DONE);
    } else if (result == Result::TIMEOUT || result == Result::LIMIT || result == Result::OVERLOAD) {
        EventMsg ev{};
        ev.type = result == Result::TIMEOUT ? Event::HOLD_TIMEOUT
            : result == Result::LIMIT ? Event::HOLD_LIMIT : Event::HOLD_OVERLOAD;
        if (result == Result::LIMIT) ev.a = gCtx.loadHold.limitMask();
        if (result == Result::OVERLOAD) {
            const int axis = gCtx.loadHold.overloadedAxis();
            ev.a = SERVO_IDS[axis];
            ev.pos = gCtx.bus.load[axis];
        }
        MoveFaultSnapshot& fault = ev.moveFault;
        fault.yawActual=gCtx.pose.yaw-gCtx.yawOrigin;
        fault.yawTarget=gCtx.holdTarget.yaw-gCtx.yawOrigin;
        fault.yawValid=gCtx.poseValid && gState.yawReady;
        fault.phase = MovePhase::TENSIONING;
        fault.waitStep = gCtx.loadHold.stepIndex() ? MoveWaitStep::TENSION_STEP : MoveWaitStep::TENSION_SETTLING;
        fault.stepIndex = gCtx.loadHold.stepIndex();
        fault.lastWaitReason = gCtx.loadHold.waitReason();
        fault.waitMs = gCtx.loadHold.waitMs(now);
        fault.timeoutMs = gCtx.loadHold.timeoutMs();
        fault.settledMs = gCtx.loadHold.settledMs();
        fault.freshMask = freshMask;
        for (int i = 0; i < 4; ++i) {
            fault.position[i] = gCtx.bus.pos[i];
            fault.goal[i] = gCtx.loadHold.goal()[i];
            fault.load[i] = gCtx.bus.load[i];
            fault.speed[i] = gCtx.bus.speed[i];
            fault.moving[i] = gCtx.bus.moving[i];
        }
        holdServos();
        postEvent(ev); // 控制器已关闭，不因下一拍仍低载而自动重试。
    }
}

// ---------- Core1：JOG/PAIR 监视（到位/堵转/超时）----------
static void advanceJog() {
    if (!gCtx.jogActive) return;
    const uint32_t now = millis();
    const int32_t stallLoad = (int32_t)(SERVO_STALL_LOAD_PCT * 1023L / 100L);
    const int watched = gCtx.jogPair ? 2 : 1;

    // 丢包的拍不判断堵转、也不消耗预算（否则总线抖动会被记成一次堵转/超时）。
    bool anyGap = false;
    for (int k = 0; k < watched; ++k)
        if (!gCtx.bus.axisFresh(gCtx.jogFirst + k * 2)) anyGap = true;
    if (anyGap) {
        gCtx.jogDeadlineMs += MOTION_TASK_PERIOD_MS;
        return;
    }

    int nAt = 0;
    int stallAxis = -1;
    for (int k = 0; k < watched; ++k) {
        const int idx = gCtx.jogFirst + k * 2;
        const int32_t goal = (k == 0) ? gCtx.jogGoalA : gCtx.jogGoalB;
        int32_t d = (int32_t)gCtx.bus.pos[idx] - goal; // 多圈绝对值，直接比差
        if (d < 0) d = -d;
        if (d <= JOG_DONE_TOL_COUNTS) { ++nAt; continue; }
        // 真正堵转 = 有输出但几乎没有位移。起步加速段（acc=0）的电流尖峰不算。
        int32_t& anchor = (k == 0) ? gCtx.jogAnchorA : gCtx.jogAnchorB;
        int32_t moved = (int32_t)gCtx.bus.pos[idx] - anchor;
        if (moved < 0) moved = -moved;
        if (moved > SERVO_STALL_MOVE_TOL_COUNTS) { anchor = gCtx.bus.pos[idx]; continue; }
        if ((uint32_t)(now - gCtx.jogStartMs) < SERVO_STALL_ARM_MS) continue;
        if (gCtx.bus.load[idx] >= stallLoad && stallAxis < 0) stallAxis = idx;
    }
    if (nAt == watched) { gCtx.jogActive = false; return; }
    if (stallAxis >= 0) {
        if (++gCtx.stallTicks >= SERVO_STALL_TICKS) {
            gCtx.jogActive = false;
            sendEvent(Event::STALL, SERVO_IDS[stallAxis]); // 报实际堵转通道，不是对边首路
        }
    } else {
        gCtx.stallTicks = 0;
    }
    if ((int32_t)(now - gCtx.jogDeadlineMs) > 0) {
        gCtx.jogActive = false;
        sendEvent(Event::JOG_TIMEOUT, SERVO_IDS[gCtx.jogFirst]);
    }
}

// ---------- Core1：周期反馈与共享状态 ----------
static void updateFb() {
    bool fresh=true;
    for(int i=0;i<4;++i) fresh=fresh && gCtx.bus.axisFresh(i);
    gCtx.poseValid=false;
    float len[4];
    currentLen(len);
    // Relaxed cable payout is not a valid geometric pose observation.
    if (gState.zeroed && fresh && !(gCtx.moveActive && gCtx.movePhase==MovePhase::PRE_RELAXING)) {
        yawkin::Pose actual;
        if (gCtx.yawModel.forward(len,gCtx.pose,YAW_FK_RESIDUAL_MM,actual)) {
            gCtx.pose=actual; gCtx.poseValid=true; gCtx.havePose=true;
        }
    }
    kin::Vec3 center;
    if (gCtx.poseValid && !gCtx.model.center(gCtx.pose.x,gCtx.pose.y,center)) gCtx.poseValid=false;
    portENTER_CRITICAL(&gState.mux);
    gState.feedbackStale=gCtx.bus.feedbackStale();
    gState.multiTurnMask=gCtx.bus.multiTurnMask();
    gState.busErrors=(int32_t)gCtx.bus.busErrors();
    gState.fbValid=gCtx.poseValid;
    for(int i=0;i<4;++i) { gState.pos[i]=gCtx.bus.pos[i]; gState.load[i]=gCtx.bus.load[i]; }
    if(gCtx.poseValid) {
        gState.x=center.x; gState.y=center.y; gState.z=center.z;
        gState.yaw=gCtx.pose.yaw-gCtx.yawOrigin;
    }
    portEXIT_CRITICAL(&gState.mux);
}

// 上电预设 ZERO 与首帧反馈比较一次：多圈圈数掉电不保存，若平台不在参考姿态，
// 预设计数坐标会差整圈，后续 MOVE 会以错误的绳长基准执行。默认只告警。
static void checkPresetOnce() {
    if (gCtx.presetChecked || !gCtx.bus.haveRaw()) return;
    gCtx.presetChecked = true;
#if ZERO_PRESET_VERIFY_MODE
    if (!gState.zeroed) return;
    uint8_t mask = 0;
    for (int i = 0; i < 4; ++i) {
        int32_t d = (int32_t)gCtx.bus.pos[i] - gState.zeroRef[i];
        if (d < 0) d = -d;
        if (d > ZERO_PRESET_VERIFY_COUNTS) mask |= (uint8_t)(1u << i);
    }
    if (!mask) return;
    sendEvent(Event::ZERO_PRESET_MISMATCH, mask);
#if ZERO_PRESET_VERIFY_MODE == 2
    portENTER_CRITICAL(&gState.mux);
    gState.zeroed = false;
    gState.yawReady = false;
    portEXIT_CRITICAL(&gState.mux);
#endif
#endif
}

static void servoMotionTask(void*) {
    gCtx.busActive = gCtx.bus.init();
    TickType_t lastTick = xTaskGetTickCount();
    for (;;) {
        CmdMsg cmd;
        while (xQueueReceive(cmdQueue, &cmd, 0) == pdTRUE) handleCmd(cmd);
        TickType_t now = xTaskGetTickCount();
        if (now - lastTick >= pdMS_TO_TICKS(MOTION_TASK_PERIOD_MS)) {
            lastTick = now;
            if (gCtx.busActive) {
                gCtx.bus.syncFeedback();
                updateFb();
                checkPresetOnce();
                if (gCtx.moveActive) advanceMove();
                else advanceLoadHold();
                advanceJog();

                // 多圈模式补检：上电瞬间读回失败不应让 MOVE/ZERO 永久不可用。
                if (!gCtx.bus.multiTurnOk() && gCtx.mtRetries < SERVO_MULTITURN_RETRY_MAX) {
                    const uint32_t ms = millis();
                    if (ms - gCtx.lastMtRetryMs >= SERVO_MULTITURN_RETRY_MS) {
                        gCtx.lastMtRetryMs = ms;
                        ++gCtx.mtRetries;
                        if (gCtx.bus.retryMultiTurn()) {
                            portENTER_CRITICAL(&gState.mux);
                            gState.multiTurnMask = gCtx.bus.multiTurnMask();
                            portEXIT_CRITICAL(&gState.mux);
                            if (gCtx.bus.multiTurnOk()) gCtx.mtRetries = SERVO_MULTITURN_RETRY_MAX;
                        }
                    }
                }

                // 电压/温度按路轮询，每拍一路，DIAG 直接读缓存，不再阻塞控制拍。
                // 运动在途时不读：保持控制拍紧凑，读数在空闲时 4 拍内刷新一轮。
                if (!gCtx.moveActive && !gCtx.jogActive) {
                    const int vi = gCtx.vcIndex;
                    const int v = gCtx.bus.readVoltage(SERVO_IDS[vi]);
                    const int t = gCtx.bus.readTemp(SERVO_IDS[vi]);
                    portENTER_CRITICAL(&gState.mux);
                    gState.voltage[vi] = v < 0 ? 0 : (uint16_t)v;
                    gState.temp[vi]    = t < 0 ? 0 : (uint8_t)t;
                    portEXIT_CRITICAL(&gState.mux);
                    gCtx.vcIndex = (uint8_t)((vi + 1) & 3);
                }
            } else if (gState.mode != Mode::DEBUG) {
                uint32_t ms = millis();
                if (ms - gCtx.lastBusTryMs >= 2000) {
                    gCtx.lastBusTryMs = ms;
                    gCtx.busActive = gCtx.bus.init();
                    gCtx.mtRetries = 0;
                }
            }
        }
        vTaskDelay(1);
    }
}

// ---------- Core0：DEBUG 透传 ----------
static void passthroughUsbToServo() {
    while (Serial.available() && Serial1.availableForWrite()) {
        char c = (char)Serial.read();
        if (c == '+') {
            if (++escCount >= 3) { escArmed = true; escCount = 0; }
            continue;
        }
        while (escCount > 0) { Serial1.write('+'); --escCount; }
        if (escArmed) {
            escArmed = false;
            if (c == '\r' || c == '\n') {
                // +++ 确认：退出透传；模式切换交给 Core1（唯一写者）
                dbgPass = false;
                CmdMsg m{};
                m.type = Cmd::MODE_CHANGE;
                m.mode = Mode::STANDBY;
                m.modeSequence = queuedModeSequence + 1;
                while (xQueueSend(cmdQueue, &m, pdTRUE) != pdTRUE) vTaskDelay(1);
                queuedModeSequence = m.modeSequence;
                parseMode = Mode::STANDBY; // 队列有序：后续命令排在 MODE_CHANGE 之后
                continue;
            }
        }
        Serial1.write(c);
    }
}

static void captureDiagReport() {
    DiagReport report{};
    portENTER_CRITICAL(&gState.mux);
    report.mode = gState.mode;
    report.yawReady=gState.yawReady;
    report.yaw=gState.yaw;
    report.targetYaw=gState.targetYaw;
    report.zeroed = gState.zeroed;
    report.fbValid = gState.fbValid;
    report.feedbackStale = gState.feedbackStale;
    report.multiTurnMask = gState.multiTurnMask;
    report.holdState = gState.holdState;
    report.x = gState.x;
    report.y = gState.y;
    report.z = gState.z;
    report.busErrors = gState.busErrors;
    report.eventDropped = gState.eventDropped;
    for (int i = 0; i < 4; ++i) {
        report.pos[i] = gState.pos[i];
        report.load[i] = gState.load[i];
        report.voltage[i] = gState.voltage[i];
        report.temp[i] = gState.temp[i];
        report.zeroRef[i] = gState.zeroRef[i];
        report.zeroLen[i] = gState.zeroLen[i];
    }
    portEXIT_CRITICAL(&gState.mux);
    report.stepPos = Stepper::getPosition();
    report.stepRunning = Stepper::isRunning();
    report.stepDropped = Stepper::droppedEvents();
    report.active = true;
    report.nextLine = 0;
    gDiag = report;
}

static void emitDiagLine() {
    if (!gDiag.active) return;
    const uint8_t line = gDiag.nextLine++;
    switch (line) {
    case 0:
        Serial.println("DIAG");
        break;
    case 1:
        Serial.printf("STAT,%s,%d,", pcore::modeName(gDiag.mode), gDiag.zeroed ? 1 : 0);
        if (gDiag.fbValid)
            Serial.printf("%.2f,%.2f,%.2f,", gDiag.x, gDiag.y, gDiag.z);
        else
            Serial.print("?,?,?,");
        Serial.printf("%ld,%s\r\n", (long)gDiag.stepPos,
                      gDiag.stepRunning ? "RUN" : "IDLE");
        break;
    case 2:
    case 3:
    case 4:
    case 5: {
        const int i = line - 2;
        Serial.printf("S%d,pos=%ld,load=%ld,volt=%u,temp=%u\r\n",
                      SERVO_IDS[i], (long)gDiag.pos[i], (long)gDiag.load[i],
                      gDiag.voltage[i], gDiag.temp[i]);
        break;
    }
    case 6:
        Serial.printf("BUS,errors=%ld,stale=%d,multi=%d\r\n",
                      (long)gDiag.busErrors,
                      gDiag.feedbackStale ? 1 : 0, (int)gDiag.multiTurnMask);
        break;
    case 7:
        Serial.printf("STEP,pos=%ld,state=%s,drop=%lu\r\n", (long)gDiag.stepPos,
                      gDiag.stepRunning ? "RUN" : "IDLE",
                      (unsigned long)gDiag.stepDropped);
        break;
    case 8:
        Serial.print("REF,");
        for (int i = 0; i < 4; ++i) {
            Serial.print(gDiag.zeroRef[i]);
            Serial.print(i < 3 ? "," : "");
        }
        Serial.print(" len=");
        for (int i = 0; i < 4; ++i) {
            Serial.print(gDiag.zeroLen[i], 2);
            Serial.print(i < 3 ? "," : "");
        }
        Serial.println(" mm");
        break;
    case 9:
        Serial.printf("HOLD,state=%s,min=%d,target=%d\r\n",
                      gDiag.holdState == LoadHoldState::WAITING ? "WAITING"
                      : gDiag.holdState == LoadHoldState::MONITORING ? "MONITORING"
                      : gDiag.holdState == LoadHoldState::ADJUSTING ? "ADJUSTING" : "OFF",
                      LOAD_HOLD_MIN, MOVE_LOAD_TENSION);
        break;
    case 10:
        Serial.printf("YAW,ready=%d,valid=%d,deg=",gDiag.yawReady?1:0,(gDiag.yawReady && gDiag.fbValid)?1:0);
        if(gDiag.yawReady && gDiag.fbValid) Serial.print(gDiag.yaw,2); else Serial.print("?");
        Serial.print(",target=");
        if(gDiag.yawReady) Serial.print(gDiag.targetYaw,2); else Serial.print("?");
        Serial.println();
        break;
    case 11:
        Serial.printf("DROPPED,evt=%lu\r\n", (unsigned long)gDiag.eventDropped);
        break;
    default:
        Serial.println("END");
        gDiag.active = false;
        break;
    }
}

// ---------- Core0：事件消费 ----------
static void handleEvent(const EventMsg& ev) {
    switch (ev.type) {
    case Event::MODE_DEBUG_READY: {
        // Core1 已 shutdown（Serial1.end）并落定 mode=DEBUG；Core0 重新打开做透传
        Serial1.begin(SERVO_UART_BAUD, SERIAL_8N1, SERVO_UART_RX_PIN, SERVO_UART_TX_PIN);
        while (Serial1.available()) Serial1.read();
        dbgPass = true;
        escArmed = false;
        escCount = 0;
        refreshParseMode();
        Serial.println("OK,DEBUG");
        Serial.println("EVT,MODE,DEBUG_READY");
        break;
    }
    case Event::MODE_READY:
        refreshParseMode();
        Serial.print("OK,");
        Serial.println(pcore::modeName((Mode)ev.a));
        break;
    case Event::MODE_STANDBY_READY:
        refreshParseMode();
        Serial.println("OK,STANDBY");
        Serial.println("EVT,MODE,STANDBY_READY");
        break;
    case Event::PING_DONE:
        Serial.print("OK,PING,");
        for (int i = 0; i < 4; ++i) Serial.print((ev.a >> i) & 1);
        Serial.println();
        break;
    case Event::ZERO_DONE:
        if (ev.a == -4) Serial.println("ERR,ZERO,INVALID_GEOMETRY");
        else if (ev.a == -2) Serial.println("ERR,ZERO,NO_FEEDBACK");
        else if (ev.a == -3) Serial.println("ERR,ZERO,NO_MULTITURN");
        else if (ev.a == -1) Serial.println("ERR,ZERO,OUT_OF_GEOM");
        else {
            Serial.println("OK,ZERO");
            Serial.print("REF,");
            for (int i = 0; i < 4; ++i) {
                Serial.print(gState.zeroRef[i]);
                Serial.print(i < 3 ? "," : " ");
            }
            Serial.print("len=");
            for (int i = 0; i < 4; ++i) {
                Serial.print(gState.zeroLen[i], 2);
                Serial.print(i < 3 ? "," : "");
            }
            Serial.println(" mm");
            Serial.println("NOTE: 确认夹具仍处于参考姿态（理绳可能碰动）");
        }
        break;
    case Event::DIAG_READY:
        captureDiagReport();
        break;
    case Event::JOG_NO_FB:
        Serial.println(ev.a ? "ERR,PAIR,NO_FEEDBACK" : "ERR,JOG,NO_FEEDBACK");
        break;
    case Event::JOG_RANGE:
        Serial.println(ev.a ? "ERR,PAIR,OUT_OF_RANGE" : "ERR,JOG,OUT_OF_RANGE");
        break;
    case Event::JOG_WRITE_FAIL:
        Serial.printf("ERR,JOG,WRITE_FAIL,id=%ld\r\n", (long)ev.a);
        break;
    case Event::JOG_TIMEOUT:
        Serial.printf("EVT,JOG,TIMEOUT,id=%ld\r\n", (long)ev.a);
        break;
    case Event::MOVE_REJECTED:
        // 开始执行前被拒绝：未动作，后台补紧保持不变。
        Serial.printf("EVT,MOVE,REJECTED,reason=%s\r\n",
                      proto::moveRejectName((MoveRejectReason)ev.a));
        break;
    case Event::ZERO_PRESET_MISMATCH:
        Serial.printf("EVT,ZERO,PRESET_MISMATCH,mask=%ld\r\n", (long)ev.a);
        Serial.println("NOTE: 上电反馈与预设计数不一致，请确认平台姿态后重新 ZERO");
        break;
    case Event::START_FAILED:
    case Event::MOVE_TIMEOUT:
    case Event::MOVE_CHECK_FAIL:
    case Event::MOVE_OVERLOAD:
    case Event::MOVE_NO_FEEDBACK:
    case Event::MOVE_LANDING_FAIL:
    case Event::MOVE_FK_FAIL:
    case Event::HOLD_TIMEOUT:
    case Event::HOLD_LIMIT:
    case Event::HOLD_OVERLOAD: {
        if(ev.type==Event::START_FAILED) {
            refreshParseMode();
        }
        char out[64];
        proto::eventLine(out, sizeof(out), ev);
        Serial.println(out);
        const MoveFaultSnapshot& fault = ev.moveFault;
        if (fault.waitStep == MoveWaitStep::NONE) break;
        const char* phase = fault.phase == MovePhase::PRE_RELAXING ? "PRE_RELAXING"
            : fault.phase == MovePhase::APPROACHING ? "APPROACHING" : "TENSIONING";
        const char* source = ev.type==Event::START_FAILED ? "START" : (ev.type == Event::HOLD_TIMEOUT || ev.type == Event::HOLD_LIMIT ||
                              ev.type == Event::HOLD_OVERLOAD) ? "HOLD" : "MOVE";
        Serial.printf("%s_FAULT,phase=%s,step=%u,step_no=%lu,wait_ms=%lu,limit_ms=%lu\r\n", source, phase,
                      (unsigned)fault.waitStep, (unsigned long)fault.stepIndex,
                      (unsigned long)fault.waitMs, (unsigned long)fault.timeoutMs);
        Serial.printf("%s_WAIT,last=%s,settled_ms=%lu,need_ms=%lu\r\n", source,
                      moveaux::waitReasonName(fault.lastWaitReason),
                      (unsigned long)fault.settledMs, (unsigned long)MOVE_LOAD_SETTLE_MS);
        for (int i = 0; i < 4; ++i)
            Serial.printf("M%d,pos=%d,goal=%d,err=%ld,load=%d,fresh=%d,speed=%d,moving=%d\r\n",
                          SERVO_IDS[i], fault.position[i], fault.goal[i],
                          (long)fault.goal[i] - fault.position[i], fault.load[i],
                          (fault.freshMask >> i) & 1u, fault.speed[i], fault.moving[i]);
        if (fault.yawValid)
            Serial.printf("%s_YAW,actual=%.2f,target=%.2f,err=%.2f deg\r\n",source,
                          fault.yawActual,fault.yawTarget,fault.yawTarget-fault.yawActual);
        else if (ev.type == Event::START_FAILED) Serial.println("START_YAW,actual=?,target=?,err=?");
        else Serial.printf("%s_YAW,actual=?,target=%.2f,err=?\r\n",source,fault.yawTarget);
        if (ev.type == Event::MOVE_FK_FAIL ||
            (ev.type == Event::START_FAILED && ev.a == (int32_t)StartFailure::FK_FAIL)) {
            if (fault.residualValid)
                Serial.printf("FK,reference=LAST_VALID,len_err=%.2f,%.2f,%.2f,%.2f mm\r\n",
                              fault.lenResidual[0], fault.lenResidual[1],
                              fault.lenResidual[2], fault.lenResidual[3]);
            else Serial.println("FK,reference=UNAVAILABLE,len_err=?");
        }
        break;
    }
    default: {
        char out[48];
        proto::eventLine(out, sizeof(out), ev);
        Serial.println(out);
        break;
    }
    }
}

// ---------- Core0：命令分发 ----------
static void handleLine(const char* line) {
    refreshParseMode();
    pcore::ParseResult pr = pcore::parseLine(line, parseMode);
    if (pr.outcome == pcore::ParseOutcome::ERROR) {
        Serial.println(pr.text);
        return;
    }
    if (pr.outcome == pcore::ParseOutcome::SELF) {
        switch (pr.cmd.type) {
        case Cmd::HELP: {
            char out[768];
            proto::helpText(out, sizeof(out));
            Serial.print(out);
            Serial.println();
            break;
        }
        case Cmd::FEED:
            Stepper::feed(pr.cmd.a);
            Serial.println("OK,FEED");
            break;
        default:
            break;
        }
        return;
    }
    // QUEUE 命令
    if (pr.cmd.type == Cmd::MOVE) {
        // 前置检查只读 Core1 发布的快照：直接读 gCtx.bus 的非 volatile 字段
        // 可能在双核下看到过期值，表现为莫名的 NO_FEEDBACK / NO_MULTITURN。
        portENTER_CRITICAL(&gState.mux);
        const bool zeroed = gState.zeroed;
        const bool ready = gState.yawReady && !gState.startPending;
        const bool stale = gState.feedbackStale;
        const uint8_t mtMask = gState.multiTurnMask;
        portEXIT_CRITICAL(&gState.mux);
        if (!ready) { Serial.println("ERR,MOVE,NOT_READY"); return; }
        if (!zeroed) { Serial.println("ERR,MOVE,NOT_ZEROED"); return; }
        if (mtMask != 0x0F) { Serial.println("ERR,MOVE,NO_MULTITURN"); return; }
        if (stale) { Serial.println("ERR,MOVE,NO_FEEDBACK"); return; }
        float len[4];
        if (!gCtx.model.inverse(pr.cmd.x, pr.cmd.y, len)) {
            Serial.println("ERR,MOVE,OUT_OF_GEOM");
            return;
        }
        if (gCtx.moveActive) { Serial.println("ERR,MOVE,BUSY"); return; }
    }
    if ((pr.cmd.type == Cmd::JOG || pr.cmd.type == Cmd::PAIR) && gCtx.jogActive) {
        Serial.print("ERR,");
        Serial.print(pcore::cmdName(pr.cmd.type));
        Serial.println(",BUSY");
        return;
    }
    if (pr.cmd.type == Cmd::DIAG_COLLECT && gDiag.active) {
        Serial.println("ERR,DIAG,BUSY");
        return;
    }
    if (pr.cmd.type == Cmd::STOP) Stepper::stop();
    if (pr.cmd.type == Cmd::MODE_CHANGE) pr.cmd.modeSequence = queuedModeSequence + 1;
    if (xQueueSend(cmdQueue, &pr.cmd, 0) != pdTRUE) {
        Serial.print("ERR,");
        Serial.print(pcore::cmdName(pr.cmd.type));
        Serial.println(",BUSY");
        return;
    }
    if (pr.cmd.type == Cmd::MODE_CHANGE) {
        // 排队的模式立即作为后续命令的解析依据（INIT\nZERO 连发）
        parseMode = pr.cmd.mode;
        queuedModeSequence = pr.cmd.modeSequence;
        return; // OK,<MODE> 由 MODE_READY / MODE_*_READY 事件回执
    }
    if (pr.cmd.type == Cmd::MOVE) { Serial.println("OK,MOVE,QUEUED"); return; }
    Serial.print("OK,");
    Serial.println(pcore::cmdName(pr.cmd.type));
}

// ---------- Core0：主任务 ----------
static void usbProtocolTask(void*) {
    static char lineBuf[PROTOCOL_LINE_CAPACITY];
    bool lineOverflow = false;
    size_t len = 0;
    for (;;) {
        if (dbgPass) {
            passthroughUsbToServo();
            while (Serial1.available()) Serial.write(Serial1.read());
            vTaskDelay(1);
            continue;
        }
        while (Serial.available()) {
            char c = (char)Serial.read();
            if (c == '\r' || c == '\n') {
                if (lineOverflow) {
                    Serial.println("ERR,LINE_TOO_LONG");
                    lineOverflow=false; len=0;
                } else if (len > 0) {
                    lineBuf[len] = 0;
                    handleLine(lineBuf);
                    len = 0;
                }
            } else if (len < sizeof(lineBuf) - 1) {
                lineBuf[len++] = c;
            } else { lineOverflow=true; }
        }
        EventMsg ev;
        while (xQueueReceive(eventQueue, &ev, 0) == pdTRUE) handleEvent(ev);
        StepEventMsg sev;
        while (xQueueReceive(stepQueue, &sev, 0) == pdTRUE) {
            char out[48];
            proto::feedEventLine(out, sizeof(out),
                                 sev.type == StepEvent::FEED_DONE ? "DONE" : "ABORTED",
                                 sev.pos);
            Serial.println(out);
        }
        emitDiagLine();
        vTaskDelay(pdMS_TO_TICKS(USB_TASK_PERIOD_MS));
    }
}

// ---------- setup ----------
void setup() {
    // 仅上电执行一次，且先于两核任务；总线重试/模式切换不重载，以保留手动 ZERO。
    gState.zeroed = zeroref::loadPreset(ZERO_PRESET_ENABLE, ZERO_PRESET_COUNTS,
                                      ZERO_PRESET_X_MM, ZERO_PRESET_Y_MM, gCtx.model,
                                      gState.zeroRef, gState.zeroLen);
    gCtx.pose={ZERO_PRESET_X_MM,ZERO_PRESET_Y_MM,0};
    cmdQueue   = xQueueCreate(CMD_QUEUE_LEN, sizeof(CmdMsg));
    eventQueue = xQueueCreate(EVENT_QUEUE_LEN, sizeof(EventMsg));
    stepQueue  = xQueueCreate(EVENT_QUEUE_LEN, sizeof(StepEventMsg));

    Stepper::init(stepQueue);

    Serial.begin(USB_BAUD);
    unsigned long t0 = millis();
    while (!Serial && millis() - t0 < 2000) delay(10);

    if (ZERO_PRESET_ENABLE) {
        Serial.println(gState.zeroed ? "OK,ZERO,PRESET" : "ERR,ZERO_PRESET,INVALID_CONFIG");
    }

    xTaskCreatePinnedToCore(usbProtocolTask, "usb", 4096, nullptr, USB_TASK_PRIO, nullptr, 0);
    xTaskCreatePinnedToCore(servoMotionTask, "motion", 4096, nullptr, MOTION_TASK_PRIO, nullptr, 1);

    Serial.println("RCM-ENDOHOLDER READY (STANDBY)");
}

void loop() {
    vTaskDelay(portMAX_DELAY);
}
