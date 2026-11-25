#pragma once
// stepper.h — TB6612 两相四线步进层（dev_plan P4）
// 硬件定时器常开：80 MHz / 80 = 1 MHz，alarm 2000 → 500 Hz 全步。
// ISR 只写 GPIO 寄存器（GPIO.out_w1ts/out_w1tc），不调用 USB/舵机总线/非 IRAM 函数。
// feed(steps)：带符号，正=正向相序；0=连续运行直到 stop()。
// 事件（发往 eventQueue，由协议层转文本）：
//   StepEvent::FEED_DONE    → EVT,FEED,DONE,pos=<n>
//   StepEvent::FEED_ABORTED → EVT,FEED,ABORTED,pos=<n>

#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/portmacro.h>
#include "project_config.h"

enum class StepEvent : uint8_t {
    NONE = 0,
    FEED_DONE,
    FEED_ABORTED,
};

struct StepEventMsg {
    StepEvent type;
    int32_t   pos;
};

class Stepper {
public:
    static bool init(QueueHandle_t eventQueue);
    static bool feed(int32_t steps); // 0 = 连续
    static void stop();              // 停 + 释放绕组（0000）；在途则发 FEED_ABORTED
    static bool isRunning();
    static int32_t getPosition();
    static uint32_t droppedEvents(); // stepQueue 满丢事件累计（DIAG）

private:
    static void IRAM_ATTR isr();
    static void IRAM_ATTR writePhase(int idx);  // ISR 调用 → 必须 IRAM
    static void IRAM_ATTR releaseCoils();       // ISR 调用 → 必须 IRAM

    static hw_timer_t* sTimer;
    static QueueHandle_t sEventQueue;
    static portMUX_TYPE sMux;
    static volatile bool    sRunning;
    static volatile int32_t sPos;
    static volatile int32_t sRemaining; // >0 计步；==0 且 sRunning → 连续
    static volatile uint32_t sDropped;  // 事件队列满丢弃计数
    static int8_t  sDir;    // +1 正向 / -1 反向
    static int8_t  sStepIdx;
};
