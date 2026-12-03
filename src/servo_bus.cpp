// servo_bus.cpp — ServoBus 实现（多圈绝对位置版）
// 位置读写：Goal/Present Position 为符号-幅值（bit15 方向，幅值 0..30719）。
// 库事实：WritePosEx/RegWritePosEx/SyncWritePosEx 会对负值自动 Position|=(1<<15)。
// 反馈侧的 syncRead 原始 16 位不做符号处理，由本层用 dmath::decodeSignMag 解码。

#include "servo_bus.h"
#include "device_math.h"
#include "servo_configuration.h"
#include <esp_timer.h>

namespace {
constexpr uint8_t  kSyncReadBytes = SMS_STS_MOVING - SMS_STS_PRESENT_POSITION_L + 1; // 56..66，含移动标志
constexpr uint8_t  kServoCount    = 4;
constexpr uint32_t kSyncTimeOutMs = SERVO_SYNC_TIMEOUT_MS;
constexpr uint8_t  kAllDecoded    = 0x0F;
}

bool ServoBus::init() {
    return initialize(true);
}
bool ServoBus::initRealtime() { return initialize(false); }
bool ServoBus::initialize(bool configure) {
    bus_.syncReadEnd(); // 防重复分配泄漏（重进 init 场景：退出 DEBUG）
    Serial1.end();
    Serial1.begin(SERVO_UART_BAUD, SERIAL_8N1, SERVO_UART_RX_PIN, SERVO_UART_TX_PIN);
    bus_.pSerial   = &Serial1;
    bus_.IOTimeOut = SERVO_IO_TIMEOUT_MS; // 字节间超时 ms
    bus_.syncReadBegin(kServoCount, kSyncReadBytes, kSyncTimeOutMs);

    for (int i = 0; i < kServoCount; ++i) {
        pos[i]      = 0;
        load[i]     = 0;
        speed[i]    = 0;
        moving[i]   = 1; // 未获得有效反馈前，不声称已经停止
        bootPos_[i] = 0;
        haveEver_[i] = false;
        samples[i]={}; sample_us[i]=0;
    }
    haveLastAll_ = false;
    failTicks_   = 0;
    busErrors_   = 0;

    int ok = 0;
    bool pinged[kServoCount]={};
    for (int i = 0; i < kServoCount; ++i) {
        pinged[i]=ping(SERVO_IDS[i]);
        if (pinged[i]) ++ok;
    }

    // 多圈模式：检测并按需写 EPROM（地址 9/11 = 0），逐路读回校验，失败者置 0
    uint8_t mask = 0;
    realtimeConfigMismatch_=false;
    realtimeConfigOk_=true;
    if (configure) {
        for (int i=0;i<kServoCount;++i) {
            const bool mt=SERVO_MULTI_TURN_ENABLE?enableMultiTurnOne(SERVO_IDS[i]):multiTurnActiveOne(SERVO_IDS[i]);
            if(mt)mask|=uint8_t(1u<<i);
        }
        realtimeConfigOk_=mask==0x0F;
    } else {
        for (int i=0;i<4;++i) {
            const int mn=bus_.readWord(SERVO_IDS[i],SMS_STS_MIN_ANGLE_LIMIT_L);
            const int mx=bus_.readWord(SERVO_IDS[i],SMS_STS_MAX_ANGLE_LIMIT_L);
            int ph=bus_.readByte(SERVO_IDS[i],18), md=bus_.readByte(SERVO_IDS[i],33);
            phase[i]=uint8_t(ph); mode[i]=uint8_t(md);
            if(mn==0 && mx==0)mask|=uint8_t(1u<<i);
            realtimeConfigOk_ &= servo_config::ready(pinged[i],mn,mx,ph,md);
            realtimeConfigMismatch_ |= servo_config::mismatch(mn,mx,ph,md);
        }
    }
    multiTurnMask_ = mask;

    // 上电位置快照（软限位参考）；失败保持 0，JOG 侧另有新鲜度检查
    const bool feedback_ok=syncFeedback();
    if (feedback_ok) {
        for (int i = 0; i < kServoCount; ++i) bootPos_[i] = pos[i];
    }
    return ok == kServoCount && (configure || (realtimeConfigOk_ && feedback_ok));
}

void ServoBus::shutdown() {
    bus_.syncReadEnd();
    Serial1.end();
    haveLastAll_ = false;
}

bool ServoBus::enableMultiTurnOne(uint8_t id) {
    int mn = bus_.readWord(id, SMS_STS_MIN_ANGLE_LIMIT_L);
    int mx = bus_.readWord(id, SMS_STS_MAX_ANGLE_LIMIT_L);
    if (mn == 0 && mx == 0) return true;      // 已是多圈模式
    if (mn < 0 || mx < 0) return false;       // 无应答

    bus_.unLockEprom(id);                     // 地址 55 = 0（解锁 EPROM）
    bus_.writeWord(id, SMS_STS_MIN_ANGLE_LIMIT_L, 0);
    bus_.writeWord(id, SMS_STS_MAX_ANGLE_LIMIT_L, 0);
    bus_.LockEprom(id);                       // 地址 55 = 1（加锁）
    delay(10);

    return multiTurnActiveOne(id);            // 以读回为准（response level 0 时应答不可靠）
}

bool ServoBus::multiTurnActiveOne(uint8_t id) {
    return bus_.readWord(id, SMS_STS_MIN_ANGLE_LIMIT_L) == 0 &&
           bus_.readWord(id, SMS_STS_MAX_ANGLE_LIMIT_L) == 0;
}

bool ServoBus::retryMultiTurn() {
    if (multiTurnOk()) return false;
    bool recovered = false;
    for (int i = 0; i < kServoCount; ++i) {
        if (multiTurnMask_ & (uint8_t)(1u << i)) continue;
        const bool mt = SERVO_MULTI_TURN_ENABLE ? enableMultiTurnOne(SERVO_IDS[i])
                                                : multiTurnActiveOne(SERVO_IDS[i]);
        if (mt) {
            multiTurnMask_ |= (uint8_t)(1u << i);
            recovered = true;
        }
    }
    return recovered;
}

bool ServoBus::ping(uint8_t id) {
    return bus_.Ping(id) == (int)id;
}

bool ServoBus::setTorque(uint8_t id, bool on) {
    return bus_.EnableTorque(id, on ? 1 : 0) > 0;
}

bool ServoBus::setTorqueAll(bool on) {
    bool ok = true;
    for (int i = 0; i < kServoCount; ++i)
        if (!setTorque(SERVO_IDS[i], on)) ok = false;
    return ok;
}

int ServoBus::readVoltage(uint8_t id) { return bus_.ReadVoltage(id); }
int ServoBus::readTemp(uint8_t id)    { return bus_.ReadTemper(id); }

bool ServoBus::syncFeedback() {
    int16_t raw[4] = {0, 0, 0, 0};
    int16_t ld[4]  = {0, 0, 0, 0};
    int16_t sp[4]  = {0, 0, 0, 0};
    uint8_t mv[4]  = {1, 1, 1, 1};
    const uint8_t mask = syncReadBlock(raw, ld, sp, mv);

    const bool allOk = (mask == kAllDecoded);
    lastMask_ = mask;
    if (allOk) {
        failTicks_ = 0;
    } else {
        ++busErrors_;
        if (failTicks_ < 0xFF) ++failTicks_;
    }

    for (int i = 0; i < kServoCount; ++i) {
        if (!(mask & (1u << i))) continue; // 该路丢包：冻结本路
        pos[i]  = (int16_t)dmath::decodeSignMag(raw[i]); // 多圈绝对值，bit15=负
        load[i] = ld[i];
        speed[i] = sp[i];
        moving[i] = mv[i];
        haveEver_[i] = true;
    }
    haveLastAll_ = haveEver_[0] && haveEver_[1] && haveEver_[2] && haveEver_[3];
    return allOk;
}

bool ServoBus::writePos(uint8_t id, int16_t p, uint16_t speed) {
    if (p < -SERVO_MULTI_MAX_COUNTS || p > SERVO_MULTI_MAX_COUNTS) return false;
    return bus_.WritePosEx(id, p, speed, SERVO_MOVE_ACC) > 0;
}

bool ServoBus::syncWritePos(const int16_t p[4], uint16_t speed) {
    const uint16_t sp[4] = {speed, speed, speed, speed};
    return syncWritePos(p, sp);
}

bool ServoBus::syncWritePos(const int16_t p[4], const uint16_t speed[4]) {
    const uint8_t acceleration[4]={SERVO_MOVE_ACC,SERVO_MOVE_ACC,SERVO_MOVE_ACC,SERVO_MOVE_ACC};
    return syncWritePos(p,speed,acceleration);
}
bool ServoBus::syncWritePos(const int16_t p[4], const uint16_t speed[4], const uint8_t acceleration[4]) {
    u8  ids[kServoCount];
    s16 pos[kServoCount];
    u16 sp[kServoCount];
    u8  ac[kServoCount];
    for (int i = 0; i < kServoCount; ++i) {
        if (p[i] < -SERVO_MULTI_MAX_COUNTS || p[i] > SERVO_MULTI_MAX_COUNTS) return false;
        ids[i] = SERVO_IDS[i];
        pos[i] = p[i];
        sp[i]  = speed[i];
        ac[i]  = acceleration[i];
    }
    // 注意：SyncWritePosEx 会修改传入 Position[]（负数置方向位），故传副本
    bus_.SyncWritePosEx(ids, kServoCount, pos, sp, ac);
    return true; // syncWrite 无应答（广播），不判失败
}

uint8_t ServoBus::syncReadBlock(int16_t pos[4], int16_t ld[4], int16_t speed[4], uint8_t moving[4]) {
    u8 ids[kServoCount] = {SERVO_IDS[0], SERVO_IDS[1], SERVO_IDS[2], SERVO_IDS[3]};
    u8 rx[kSyncReadBytes];
    if (bus_.syncReadPacketTx(ids, kServoCount, SMS_STS_PRESENT_POSITION_L, kSyncReadBytes) <= 0)
        return 0;
    uint8_t mask = 0;
    for (int i = 0; i < kServoCount; ++i) {
        if (!bus_.syncReadPacketRx(ids[i], rx)) continue; // 该路无包/CRC 错
        samples[i]=decodeServoFeedback(rx);
        sample_us[i]=uint64_t(esp_timer_get_time());
        pos[i] = int16_t(bus_.syncReadRxPacketToWrod(0));      // 位置：原始 16 位（含 bit15）
        speed[i] = int16_t(bus_.syncReadRxPacketToWrod(15));   // 当前速度，bit15方向位
        int16_t l = int16_t(bus_.syncReadRxPacketToWrod(10));  // 负载，bit10 方向位
        ld[i] = l < 0 ? int16_t(-l) : l;
        for (int offset = 62; offset < SMS_STS_MOVING; ++offset)
            (void)bus_.syncReadRxPacketToByte(); // 跳过电压、温度、异步标志、状态
        moving[i] = (uint8_t)bus_.syncReadRxPacketToByte(); // 地址66
        mask |= (uint8_t)(1u << i);
    }
    return mask;
}
