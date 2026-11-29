// stepper.cpp — Stepper 实现
// 相序（位序 AIN1,AIN2,BIN1,BIN2）：1010 → 0110 → 0101 → 1001；反向逆序；停止 0000 释放绕组。
// 引脚：AIN1=12 AIN2=11 BIN1=13 BIN2=14（PWMA=10/PWMB=21 上电拉高，不参与相序）。

#include "stepper.h"

namespace {
// 每一步的置位/清位掩码，唯一引脚来源为 project_config.h。
struct Phase { uint32_t set; uint32_t clr; };
const Phase kPhase[4] = {
    { (1u << STEP_AIN1) | (1u << STEP_BIN1), (1u << STEP_AIN2) | (1u << STEP_BIN2) }, // 1010
    { (1u << STEP_AIN2) | (1u << STEP_BIN1), (1u << STEP_AIN1) | (1u << STEP_BIN2) }, // 0110
    { (1u << STEP_AIN2) | (1u << STEP_BIN2), (1u << STEP_AIN1) | (1u << STEP_BIN1) }, // 0101
    { (1u << STEP_AIN1) | (1u << STEP_BIN2), (1u << STEP_AIN2) | (1u << STEP_BIN1) }, // 1001
};
const uint32_t kAllPins = (1u << STEP_AIN1) | (1u << STEP_AIN2) | (1u << STEP_BIN1) | (1u << STEP_BIN2);
}

QueueHandle_t Stepper::sEventQueue = nullptr;
portMUX_TYPE Stepper::sMux = portMUX_INITIALIZER_UNLOCKED;
volatile bool    Stepper::sRunning   = false;
volatile int32_t Stepper::sPos       = 0;
volatile int32_t Stepper::sRemaining = 0;
volatile uint32_t Stepper::sDropped  = 0;
int8_t Stepper::sDir     = 1;
int8_t Stepper::sStepIdx = 0;

void IRAM_ATTR Stepper::writePhase(int idx) {
    GPIO.out_w1ts = kPhase[idx].set;
    GPIO.out_w1tc = kPhase[idx].clr;
}

void IRAM_ATTR Stepper::releaseCoils() {
    GPIO.out_w1tc = kAllPins; // 0000 释放绕组
}

void IRAM_ATTR Stepper::isr() {
    portENTER_CRITICAL_ISR(&sMux);
    if (!sRunning) {
        portEXIT_CRITICAL_ISR(&sMux);
        return;
    }
    if (sRemaining > 0) {
        sPos += sDir;
        sStepIdx = (sStepIdx + sDir + 4) & 3;
        writePhase(sStepIdx);
        if (--sRemaining == 0) {
            sRunning = false;
            releaseCoils();
            portEXIT_CRITICAL_ISR(&sMux);
            StepEventMsg m{StepEvent::FEED_DONE, sPos};
            if (xQueueSendFromISR(sEventQueue, &m, nullptr) != pdTRUE) ++sDropped;
            return;
        }
    } else {
        // 连续模式
        sPos += sDir;
        sStepIdx = (sStepIdx + sDir + 4) & 3;
        writePhase(sStepIdx);
    }
    portEXIT_CRITICAL_ISR(&sMux);
}

void Stepper::init(QueueHandle_t eventQueue) {
    sEventQueue = eventQueue;

    pinMode(STEP_AIN1, OUTPUT);
    pinMode(STEP_AIN2, OUTPUT);
    pinMode(STEP_BIN1, OUTPUT);
    pinMode(STEP_BIN2, OUTPUT);
    digitalWrite(STEP_AIN1, LOW);
    digitalWrite(STEP_AIN2, LOW);
    digitalWrite(STEP_BIN1, LOW);
    digitalWrite(STEP_BIN2, LOW);
    // 上电拉高 PWMA/PWMB（防 TB6612 漂移）
    pinMode(STEP_PWMA, OUTPUT);
    pinMode(STEP_PWMB, OUTPUT);
    digitalWrite(STEP_PWMA, HIGH);
    digitalWrite(STEP_PWMB, HIGH);

    hw_timer_t* timer = timerBegin(0, 80, true);   // 80 MHz / 80 = 1 MHz
    timerAttachInterrupt(timer, &Stepper::isr, true);
    timerAlarmWrite(timer, STEP_PERIOD_US, true); // 2000 µs 自动重载
    timerAlarmEnable(timer);
}

void Stepper::feed(int32_t steps) {
    portENTER_CRITICAL(&sMux);
    if (steps > 0) {
        sDir = 1;
        sRemaining = steps;
    } else if (steps < 0) {
        sDir = -1;
        sRemaining = (steps == INT32_MIN) ? INT32_MAX : -steps; // 防溢出（INT32_MIN 取负仍为负）
    } else {
        sRemaining = 0; // 连续
    }
    sRunning = true;
    portEXIT_CRITICAL(&sMux);
}

void Stepper::stop() {
    bool wasRunning = false;
    portENTER_CRITICAL(&sMux);
    if (sRunning) {
        wasRunning = true;
        sRunning   = false;
        sRemaining = 0;
    }
    portEXIT_CRITICAL(&sMux);
    releaseCoils();
    if (wasRunning && sEventQueue) {
        StepEventMsg m{StepEvent::FEED_ABORTED, sPos};
        if (xQueueSend(sEventQueue, &m, 0) != pdTRUE) ++sDropped;
    }
}

uint32_t Stepper::droppedEvents() {
    portENTER_CRITICAL(&sMux);
    uint32_t d = sDropped;
    portEXIT_CRITICAL(&sMux);
    return d;
}

bool Stepper::isRunning() {
    portENTER_CRITICAL(&sMux);
    bool r = sRunning;
    portEXIT_CRITICAL(&sMux);
    return r;
}

int32_t Stepper::getPosition() {
    portENTER_CRITICAL(&sMux);
    int32_t p = sPos;
    portEXIT_CRITICAL(&sMux);
    return p;
}
