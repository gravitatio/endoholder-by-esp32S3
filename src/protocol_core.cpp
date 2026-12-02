// protocol_core.cpp — 行协议解析核心实现（纯 C++：无 Arduino/freertos 依赖）
#include "protocol_core.h"
#include "workspace.h"
#include <cstdlib>
#include <cstring>
#include "project_config.h" // JOG_MAX_DELTA_COUNTS（JOG/PAIR |delta| 上限）

namespace pcore {

// ---------- 基础工具 ----------

static bool eqCI(const char* a, const char* b) {
    while (*a && *b) {
        char ca = *a, cb = *b;
        if (ca >= 'a' && ca <= 'z') ca -= 32;
        if (cb >= 'a' && cb <= 'z') cb -= 32;
        if (ca != cb) return false;
        ++a; ++b;
    }
    return *a == 0 && *b == 0;
}

const char* modeName(Mode m) {
    switch (m) {
    case Mode::STANDBY: return "STANDBY";
    case Mode::INIT:    return "INIT";
    case Mode::START:   return "START";
    case Mode::DEBUG:   return "DEBUG";
    }
    return "?";
}

const char* cmdName(Cmd c) {
    switch (c) {
    case Cmd::HELP:         return "HELP";
    case Cmd::FEED:         return "FEED";
    case Cmd::PING:         return "PING";
    case Cmd::ZERO:         return "ZERO";
    case Cmd::JOG:          return "JOG";
    case Cmd::PAIR:         return "PAIR";
    case Cmd::TORQUE:       return "TORQUE";
    case Cmd::MOVE:         return "MOVE";
    case Cmd::STOP:         return "STOP";
    case Cmd::MODE_CHANGE:  return "MODE";
    case Cmd::DIAG_COLLECT: return "DIAG";
    default:                return "?";
    }
}

// ---------- 模式权限 ----------

// 返回 nullptr=允许；否则为 "ERR,..." 静态字符串
static const char* modeErr(Mode m, const char* cmd) {
    if (m == Mode::DEBUG) {
        // DEBUG 下由 +++ 退出，不解析命令（透传）
        if (eqCI(cmd, "INIT") || eqCI(cmd, "START") || eqCI(cmd, "DEBUG") ||
            eqCI(cmd, "STANDBY"))
            return "ERR,MODE";
        return "ERR,DEBUG";
    }
    if (eqCI(cmd, "MOVE") && m != Mode::START) return "ERR,MOVE,MODE";
    if (eqCI(cmd, "JOG")) {
        if (m == Mode::START) return "ERR,JOG,MODE";
        return nullptr; // STANDBY/INIT
    }
    if (eqCI(cmd, "PAIR")) {
        if (m == Mode::START) return "ERR,PAIR,MODE";
        return nullptr; // STANDBY/INIT
    }
    if (eqCI(cmd, "TORQUE") && m != Mode::INIT) return "ERR,TORQUE,MODE";
    if (eqCI(cmd, "ZERO") && m != Mode::STANDBY && m != Mode::INIT)
        return "ERR,ZERO,MODE";
    if (eqCI(cmd, "FEED") && m == Mode::INIT) return "ERR,FEED,MODE";
    return nullptr;
}

// ---------- 解析 ----------

ParseResult parseLine(const char* line, Mode current) {
    ParseResult r{ParseOutcome::ERROR, CmdMsg{}, nullptr};
    r.cmd.type = Cmd::NONE;

    if (std::strlen(line) >= PROTOCOL_LINE_CAPACITY) {
        r.text = "ERR,LINE_TOO_LONG";
        return r;
    }
    char buf[PROTOCOL_LINE_CAPACITY];
    std::strncpy(buf, line, sizeof(buf) - 1);
    buf[sizeof(buf) - 1] = 0;

    char* tok[5] = {};
    int n = 0;
    char* p = buf;
    while (*p && n < 5) {
        while (*p == ' ') ++p;
        if (!*p) break;
        tok[n++] = p;
        while (*p && *p != ' ') ++p;
        if (*p) { *p = 0; ++p; }
    }
    if (n == 0) { r.text = "ERR,EMPTY"; return r; }

    const char* merr = modeErr(current, tok[0]);
    if (merr) { r.text = merr; return r; }

    // ---- HELP：Core0 自服务 ----
    if (eqCI(tok[0], "HELP")) {
        r.outcome = ParseOutcome::SELF;
        r.cmd.type = Cmd::HELP;
        return r;
    }
    // ---- FEED <steps>（0=连续）----
    if (eqCI(tok[0], "FEED")) {
        if (n < 2) { r.text = "ERR,FEED,PARSE"; return r; }
        char* end = nullptr;
        long v = std::strtol(tok[1], &end, 10);
        if (!end || *end != 0) { r.text = "ERR,FEED,PARSE"; return r; }
        r.outcome = ParseOutcome::SELF;
        r.cmd.type = Cmd::FEED;
        r.cmd.a = (int32_t)v;
        return r;
    }

    // ---- PING <id> ----
    if (eqCI(tok[0], "PING")) {
        if (n < 2) { r.text = "ERR,PING,PARSE"; return r; }
        char* end = nullptr;
        long v = std::strtol(tok[1], &end, 10);
        if (!end || *end != 0 || v < 1 || v > 4) { r.text = "ERR,PING,PARSE"; return r; }
        r.outcome = ParseOutcome::QUEUE;
        r.cmd.type = Cmd::PING;
        r.cmd.id = (int)v;
        return r;
    }

    // ---- 模式切换 ----
    if (eqCI(tok[0], "INIT") || eqCI(tok[0], "START") ||
        eqCI(tok[0], "DEBUG") || eqCI(tok[0], "STANDBY")) {
        r.outcome = ParseOutcome::QUEUE;
        r.cmd.type = Cmd::MODE_CHANGE;
        if (eqCI(tok[0], "INIT")) r.cmd.mode = Mode::INIT;
        else if (eqCI(tok[0], "START")) r.cmd.mode = Mode::START;
        else if (eqCI(tok[0], "DEBUG")) r.cmd.mode = Mode::DEBUG;
        else r.cmd.mode = Mode::STANDBY;
        return r;
    }

    // ---- ZERO [x y] ----
    if (eqCI(tok[0], "ZERO")) {
        if (n > 3) { r.text = "ERR,ZERO,PARSE"; return r; }
        r.outcome = ParseOutcome::QUEUE;
        r.cmd.type = Cmd::ZERO;
        r.cmd.x = 0.0f;
        r.cmd.y = 0.0f;
        if (n >= 2) {
            char* end = nullptr;
            r.cmd.x = std::strtof(tok[1], &end);
            if (!end || *end != 0) { r.outcome = ParseOutcome::ERROR; r.text = "ERR,ZERO,PARSE"; return r; }
        }
        if (n >= 3) {
            char* end = nullptr;
            r.cmd.y = std::strtof(tok[2], &end);
            if (!end || *end != 0) { r.outcome = ParseOutcome::ERROR; r.text = "ERR,ZERO,PARSE"; return r; }
        }
        return r;
    }

    // ---- JOG <id> <delta> / PAIR <first> <delta> ----
    if (eqCI(tok[0], "JOG") || eqCI(tok[0], "PAIR")) {
        const bool isJog = eqCI(tok[0], "JOG");
        if (n < 3) { r.text = isJog ? "ERR,JOG,PARSE" : "ERR,PAIR,PARSE"; return r; }
        char* end = nullptr;
        long id = std::strtol(tok[1], &end, 10);
        if (!end || *end != 0 || id < 1 || id > (isJog ? 4 : 2)) {
            r.text = isJog ? "ERR,JOG,PARSE" : "ERR,PAIR,PARSE"; return r;
        }
        long d = std::strtol(tok[2], &end, 10);
        if (!end || *end != 0) { r.text = isJog ? "ERR,JOG,PARSE" : "ERR,PAIR,PARSE"; return r; }
        if (d > JOG_MAX_DELTA_COUNTS || d < -JOG_MAX_DELTA_COUNTS) {
            r.text = isJog ? "ERR,JOG,DELTA_TOO_LARGE" : "ERR,PAIR,DELTA_TOO_LARGE";
            return r;
        }
        r.outcome = ParseOutcome::QUEUE;
        r.cmd.type = isJog ? Cmd::JOG : Cmd::PAIR;
        r.cmd.id = (int)id;
        r.cmd.a = (int32_t)d;
        return r;
    }

    // ---- TORQUE <id|all> <0|1> ----
    if (eqCI(tok[0], "TORQUE")) {
        if (n < 3) { r.text = "ERR,TORQUE,PARSE"; return r; }
        int id = 0; // 0=all
        if (!eqCI(tok[1], "ALL")) {
            char* end = nullptr;
            long v = std::strtol(tok[1], &end, 10);
            if (!end || *end != 0 || v < 1 || v > 4) { r.text = "ERR,TORQUE,PARSE"; return r; }
            id = (int)v;
        }
        char* end = nullptr;
        long on = std::strtol(tok[2], &end, 10);
        if (!end || *end != 0 || (on != 0 && on != 1)) { r.text = "ERR,TORQUE,PARSE"; return r; }
        r.outcome = ParseOutcome::QUEUE;
        r.cmd.type = Cmd::TORQUE;
        r.cmd.id = id;
        r.cmd.a = (int32_t)on;
        return r;
    }

    // ---- MOVE <x> <y> <yaw_deg> ----
    if (eqCI(tok[0], "MOVE")) {
        if (n != 4) { r.text = "ERR,MOVE,PARSE"; return r; }
        char* end = nullptr;
        r.cmd.x = std::strtof(tok[1], &end);
        if (!end || *end != 0) { r.text = "ERR,MOVE,PARSE"; return r; }
        r.cmd.y = std::strtof(tok[2], &end);
        if (!end || *end != 0) { r.text = "ERR,MOVE,PARSE"; return r; }
        if (!workspace::contains(r.cmd.x, r.cmd.y)) {
            r.text = workspace::MOVE_RANGE_ERROR;
            return r; // 越界不入队，不触发起步放绳或打断后台补紧。
        }
        r.cmd.yaw = std::strtof(tok[3], &end);
        if (!end || *end != 0) { r.text = "ERR,MOVE,PARSE"; return r; }
        if (!workspace::containsYaw(r.cmd.yaw)) { r.text = "ERR,MOVE,YAW_RANGE"; return r; }
        r.outcome = ParseOutcome::QUEUE;
        r.cmd.type = Cmd::MOVE;
        return r;
    }

    // ---- STOP ----
    if (eqCI(tok[0], "STOP")) {
        r.outcome = ParseOutcome::QUEUE;
        r.cmd.type = Cmd::STOP;
        return r;
    }

    // ---- DIAG ----
    if (eqCI(tok[0], "DIAG")) {
        r.outcome = ParseOutcome::QUEUE;
        r.cmd.type = Cmd::DIAG_COLLECT;
        return r;
    }

    r.text = "ERR,UNKNOWN";
    return r;
}

} // namespace pcore
