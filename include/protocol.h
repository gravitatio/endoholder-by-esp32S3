#pragma once
// protocol.h — 行协议回复格式化（Core0/USB 侧，不碰 Serial1）
// 解析入口见 protocol_core.h/.cpp。
// 格式：OK,<CMD>[,...] / ERR,<CMD>,<CODE> / EVT,... / DIAG,...  CRLF

#include "app_state.h"

namespace proto {

// 格式化（写入 out，cap 为容量；返回值遵循 snprintf，超长截断）
size_t eventLine(char* out, size_t cap, const EventMsg& e);
size_t feedEventLine(char* out, size_t cap, const char* kind, int32_t pos);
size_t helpText(char* out, size_t cap);
// MOVE 开始执行前被拒绝的原因（EVT,MOVE,REJECTED,reason=...）
const char* moveRejectName(MoveRejectReason reason);

} // namespace proto
