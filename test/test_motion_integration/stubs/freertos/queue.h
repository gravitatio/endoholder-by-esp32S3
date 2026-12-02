#pragma once
#include "FreeRTOS.h"
#include <deque>
#include <vector>
#include <cstring>
struct FakeQueue { size_t capacity, width; std::deque<std::vector<unsigned char>> items; };
using QueueHandle_t=FakeQueue*;
inline QueueHandle_t xQueueCreate(size_t n,size_t w) { return new FakeQueue{n,w,{}}; }
inline int xQueueSend(QueueHandle_t q,const void* p,uint32_t) {
 if(q->items.size()>=q->capacity) return pdFALSE;
 const auto* b=static_cast<const unsigned char*>(p); q->items.emplace_back(b,b+q->width); return pdTRUE;
}
inline int xQueueReceive(QueueHandle_t q,void* p,uint32_t) {
 if(q->items.empty()) return pdFALSE;
 std::memcpy(p,q->items.front().data(),q->width); q->items.pop_front(); return pdTRUE;
}
