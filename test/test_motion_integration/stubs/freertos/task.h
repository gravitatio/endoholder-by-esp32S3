#pragma once
#include "FreeRTOS.h"
#include "Arduino.h"
inline uint32_t xTaskGetTickCount() { return millis(); }
inline void vTaskDelay(uint32_t) {}
inline void xTaskCreatePinnedToCore(void(*)(void*),const char*,int,void*,int,void*,int) {}
