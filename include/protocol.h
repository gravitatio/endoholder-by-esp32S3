#pragma once
// protocol.h — 行协议回复格式化（dev_plan P5；Core0/USB 侧，不碰 Serial1）
// 解析核心已抽至 protocol_core.h/.cpp（纯 C++，进 native 单测）；本头保持兼容转发。
// 格式：OK,<CMD>[,...] / ERR,<CMD>,<CODE> / EVT,... / DIAG,...  CRLF

#include <Arduino.h>
#include "app_state.h"
#include "protocol_core.h"

namespace proto {

using ParseOutcome = pcore::ParseOutcome;
using ParseResult  = pcore::ParseResult;
using pcore::modeName;
using pcore::cmdName;

// 转发到解析核心（命令大小写不敏感；参数以空格分隔）
inline ParseResult parseLine(const char* line, Mode current) {
    return pcore::parseLine(line, current);
}

const char* eventName(Event e);

// 格式化（写入 out，cap 为容量；返回值=实际长度，超长截断）
size_t eventLine(char* out, size_t cap, const EventMsg& e);
size_t feedEventLine(char* out, size_t cap, const char* kind, int32_t pos);
size_t helpText(char* out, size_t cap);

} // namespace proto
