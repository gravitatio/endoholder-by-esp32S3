#pragma once
#include <cstdint>
#include <cstddef>
using TickType_t=uint32_t;
constexpr int pdTRUE=1, pdFALSE=0;
constexpr uint32_t portMAX_DELAY=0xffffffffu;
inline uint32_t pdMS_TO_TICKS(uint32_t v) { return v; }
