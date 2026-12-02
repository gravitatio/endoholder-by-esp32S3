#pragma once
// protocol_core.h — 行协议解析核心（纯 C++，无 Arduino 依赖，可进 native 单测）
// 输入：一行命令文本（已剥 CR/LF）与当前模式；输出：SELF/QUEUE/ERROR 三态。
// 命令权限：
//   STANDBY: JOG/PAIR/ZERO/FEED/STOP + PING/DIAG/HELP + 任意模式切换
//   INIT:    JOG/PAIR/TORQUE/ZERO（FEED 禁用）
//   START:   MOVE（需已 ZERO，由调用方校验）+ FEED/STOP（JOG/PAIR 回 ERR,MODE）
//   DEBUG:   透传中不解析命令（+++ 退出）

#include "app_types.h"

namespace pcore {

struct CmdMsg {
    Cmd  type;
    Mode mode;
    uint32_t modeSequence; // assigned by USB only for queued mode changes
    int  id;
    int32_t a;
    float x, y, yaw; // MOVE yaw: degrees relative to completed START
};

enum class ParseOutcome : uint8_t { SELF, QUEUE, ERROR };

struct ParseResult {
    ParseOutcome outcome;
    CmdMsg cmd;
    const char* text; // ERROR 时指向静态错误行（如 "ERR,JOG,DELTA_TOO_LARGE"）
};

ParseResult parseLine(const char* line, Mode current);

const char* modeName(Mode m);
const char* cmdName(Cmd c);

} // namespace pcore
