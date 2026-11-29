// protocol.cpp — 行协议回复格式化（Core0/USB 侧）
// 解析核心已抽至 src/protocol_core.cpp（纯 C++，可进 native 单测）。
// 注：STOP 返回 QUEUE；Core0 在入队前需先调 Stepper::stop() 停步进（Core1 侧刹停舵机在途运动）。

#include "protocol.h"
#include "workspace.h"
#include <cstdio>

namespace proto {

const char* moveRejectName(MoveRejectReason reason) {
    switch (reason) {
    case MoveRejectReason::MODE:          return "MODE";
    case MoveRejectReason::BUSY:          return "BUSY";
    case MoveRejectReason::NOT_ZEROED:    return "NOT_ZEROED";
    case MoveRejectReason::NO_MULTITURN:  return "NO_MULTITURN";
    case MoveRejectReason::NO_FEEDBACK:   return "NO_FEEDBACK";
    case MoveRejectReason::GEOMETRY:      return "OUT_OF_GEOM";
    case MoveRejectReason::RANGE:         return "OUT_OF_RANGE";
    case MoveRejectReason::RELAX_LIMIT:   return "RELAX_LIMIT";
    default:                              return "UNKNOWN";
    }
}

size_t eventLine(char* out, size_t cap, const EventMsg& e) {
    // 仅 MOVE/STALL 类通用事件；PING_DONE/ZERO_DONE/DIAG_READY/MODE_* 由 Core0 自定义回显
    switch (e.type) {
    case Event::STALL:
        return std::snprintf(out, cap, "EVT,STALL,%ld", (long)e.a);
    case Event::MOVE_DONE:
        return std::snprintf(out, cap, "EVT,MOVE,DONE");
    case Event::MOVE_TIMEOUT:
        if (e.moveFault.waitStep >= MoveWaitStep::PRE_RELAXING &&
            e.moveFault.waitStep <= MoveWaitStep::TENSION_STEP)
            return std::snprintf(out, cap, "EVT,MOVE,TIMEOUT_%u", (unsigned)e.moveFault.waitStep);
        return std::snprintf(out, cap, "EVT,MOVE,TIMEOUT");
    case Event::MOVE_OVERLOAD:
        return std::snprintf(out, cap, "EVT,MOVE,OVERLOAD,id=%ld,load=%ld", (long)e.a, (long)e.pos);
    case Event::MOVE_CHECK_FAIL:
        return std::snprintf(out, cap, "EVT,MOVE,CHECK_FAIL");
    case Event::MOVE_NO_FEEDBACK:
        return std::snprintf(out, cap, "EVT,MOVE,NO_FEEDBACK");
    case Event::MOVE_LANDING_FAIL:
        // a/pos 为 dx/dy，单位 0.01 mm
        return std::snprintf(out, cap, "EVT,MOVE,LANDING_FAIL,dx=%ld,dy=%ld",
                             (long)e.a, (long)e.pos);
    case Event::MOVE_FK_FAIL:
        // a/pos 为原始正解 x/y（0.01 mm），四路残差见随后的 FK 行
        return std::snprintf(out, cap, "EVT,MOVE,FK_FAIL,x=%ld,y=%ld",
                             (long)e.a, (long)e.pos);
    case Event::MOVE_RANGE:
        return std::snprintf(out, cap, "%s", workspace::MOVE_RANGE_ERROR);
    case Event::HOLD_STARTED:
        return std::snprintf(out, cap, "EVT,HOLD,STARTED");
    case Event::HOLD_DONE:
        return std::snprintf(out, cap, "EVT,HOLD,DONE");
    case Event::HOLD_TIMEOUT:
        return std::snprintf(out, cap, "EVT,HOLD,TIMEOUT");
    case Event::HOLD_LIMIT:
        return std::snprintf(out, cap, "EVT,HOLD,LIMIT,mask=%ld", (long)e.a);
    case Event::HOLD_OVERLOAD:
        return std::snprintf(out, cap, "EVT,HOLD,OVERLOAD,id=%ld,load=%ld", (long)e.a, (long)e.pos);
    default:
        return std::snprintf(out, cap, "EVT,UNKNOWN");
    }
}

size_t feedEventLine(char* out, size_t cap, const char* kind, int32_t pos) {
    return std::snprintf(out, cap, "EVT,FEED,%s,pos=%ld", kind, (long)pos);
}

size_t helpText(char* out, size_t cap) {
    return std::snprintf(out, cap,
        "HELP\r\n"
        "PING <id>           舵机总线探测(1..4)\r\n"
        "INIT|START|DEBUG|STANDBY  模式切换\r\n"
        "ZERO [x y]          记录参考(默认0,0) (STANDBY/INIT)\r\n"
        "JOG <id> <delta>    单路点动 正=收绳 (STANDBY/INIT)\r\n"
        "PAIR <first> <delta> 对边点动 正=收绳 first=1|2 (STANDBY/INIT)\r\n"
        "TORQUE <id|all> <0|1> 转矩开关 (INIT)\r\n"
        "MOVE <x> <y>        平台运动 mm (START, 需已ZERO)\r\n"
        "MOVE范围           |x|+|y|<=%.2f/sqrt(2) mm\r\n"
        "FEED <steps>        进给 500steps/s 0=连续\r\n"
        "STOP                停步进+舵机，关闭自动补紧\r\n"
        "DIAG                完整反馈（多行，以END结束）", (double)MOVE_WORKSPACE_SIDE_MM);
}

} // namespace proto
