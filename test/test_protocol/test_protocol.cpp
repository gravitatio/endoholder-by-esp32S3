// test_protocol.cpp — 行协议解析核心单测（native）
// 覆盖 parseLine 三态输出与全部命令分支、权限表、边界值。
// 断言纪律：本项目 Unity 默认 UNITY_EXCLUDE_DOUBLE → 浮点比较一律显式 TEST_ASSERT_TRUE。

#include <unity.h>
#include <initializer_list>
#include <cstring>
#include <cmath>
#include <cstdio>
#include <limits>
#include "protocol_core.h"
#include "workspace.h"

using pcore::ParseOutcome;
using pcore::ParseResult;
using pcore::parseLine;

void setUp(void) {}
void tearDown(void) {}

// ---- 自服务命令 ----

static void test_help_and_status_removed(void) {
    ParseResult r = parseLine("HELP", Mode::STANDBY);
    TEST_ASSERT_EQUAL_INT((int)ParseOutcome::SELF, (int)r.outcome);
    TEST_ASSERT_EQUAL_INT((int)Cmd::HELP, (int)r.cmd.type);

    r = parseLine("help", Mode::STANDBY); // 大小写不敏感
    TEST_ASSERT_EQUAL_INT((int)ParseOutcome::SELF, (int)r.outcome);
    TEST_ASSERT_EQUAL_INT((int)Cmd::HELP, (int)r.cmd.type);

    r = parseLine("STATUS", Mode::START);
    TEST_ASSERT_EQUAL_STRING("ERR,UNKNOWN", r.text);
}

// ---- FEED ----

static void test_feed_parse(void) {
    ParseResult r = parseLine("FEED 50", Mode::STANDBY);
    TEST_ASSERT_EQUAL_INT((int)ParseOutcome::SELF, (int)r.outcome);
    TEST_ASSERT_EQUAL_INT((int)Cmd::FEED, (int)r.cmd.type);
    TEST_ASSERT_EQUAL_INT(50, (int)r.cmd.a);

    r = parseLine("FEED 0", Mode::STANDBY); // 0=连续
    TEST_ASSERT_EQUAL_INT(0, (int)r.cmd.a);

    r = parseLine("FEED -100", Mode::STANDBY);
    TEST_ASSERT_EQUAL_INT(-100, (int)r.cmd.a);

    r = parseLine("FEED", Mode::STANDBY);
    TEST_ASSERT_EQUAL_INT((int)ParseOutcome::ERROR, (int)r.outcome);
    TEST_ASSERT_EQUAL_STRING("ERR,FEED,PARSE", r.text);

    r = parseLine("FEED abc", Mode::STANDBY);
    TEST_ASSERT_EQUAL_STRING("ERR,FEED,PARSE", r.text);

    r = parseLine("FEED 12x", Mode::STANDBY);
    TEST_ASSERT_EQUAL_STRING("ERR,FEED,PARSE", r.text);
}

// ---- PING ----

static void test_ping_bounds(void) {
    ParseResult r = parseLine("PING 1", Mode::STANDBY);
    TEST_ASSERT_EQUAL_INT((int)ParseOutcome::QUEUE, (int)r.outcome);
    TEST_ASSERT_EQUAL_INT((int)Cmd::PING, (int)r.cmd.type);
    TEST_ASSERT_EQUAL_INT(1, r.cmd.id);

    r = parseLine("PING 4", Mode::STANDBY);
    TEST_ASSERT_EQUAL_INT(4, r.cmd.id);

    r = parseLine("PING 0", Mode::STANDBY);
    TEST_ASSERT_EQUAL_STRING("ERR,PING,PARSE", r.text);

    r = parseLine("PING 5", Mode::STANDBY);
    TEST_ASSERT_EQUAL_STRING("ERR,PING,PARSE", r.text);

    r = parseLine("PING x", Mode::STANDBY);
    TEST_ASSERT_EQUAL_STRING("ERR,PING,PARSE", r.text);

    r = parseLine("PING", Mode::STANDBY);
    TEST_ASSERT_EQUAL_STRING("ERR,PING,PARSE", r.text);
}

// ---- 模式切换 ----

static void test_mode_change(void) {
    ParseResult r = parseLine("INIT", Mode::STANDBY);
    TEST_ASSERT_EQUAL_INT((int)Cmd::MODE_CHANGE, (int)r.cmd.type);
    TEST_ASSERT_EQUAL_INT((int)Mode::INIT, (int)r.cmd.mode);

    r = parseLine("start", Mode::INIT); // 小写
    TEST_ASSERT_EQUAL_INT((int)Mode::START, (int)r.cmd.mode);

    r = parseLine("DEBUG", Mode::START);
    TEST_ASSERT_EQUAL_INT((int)Mode::DEBUG, (int)r.cmd.mode);

    r = parseLine("STANDBY", Mode::START);
    TEST_ASSERT_EQUAL_INT((int)Mode::STANDBY, (int)r.cmd.mode);
}

// ---- ZERO ----

static void test_zero_defaults_and_fail(void) {
    ParseResult r = parseLine("ZERO", Mode::INIT);
    TEST_ASSERT_EQUAL_INT((int)ParseOutcome::QUEUE, (int)r.outcome);
    TEST_ASSERT_EQUAL_INT((int)Cmd::ZERO, (int)r.cmd.type);
    TEST_ASSERT_TRUE(std::fabs(r.cmd.x - 0.0f) < 1e-6f);
    TEST_ASSERT_TRUE(std::fabs(r.cmd.y - 0.0f) < 1e-6f);

    r = parseLine("ZERO 12.5 -3.25", Mode::INIT);
    TEST_ASSERT_TRUE(std::fabs(r.cmd.x - 12.5f) < 1e-6f);
    TEST_ASSERT_TRUE(std::fabs(r.cmd.y + 3.25f) < 1e-6f);

    r = parseLine("ZERO 12.5 -3.25", Mode::STANDBY);
    TEST_ASSERT_EQUAL_INT((int)ParseOutcome::QUEUE, (int)r.outcome);
    TEST_ASSERT_EQUAL_INT((int)Cmd::ZERO, (int)r.cmd.type);
    TEST_ASSERT_TRUE(std::fabs(r.cmd.x - 12.5f) < 1e-6f);
    TEST_ASSERT_TRUE(std::fabs(r.cmd.y + 3.25f) < 1e-6f);

    r = parseLine("ZERO 1 2 3", Mode::INIT); // 参数过多
    TEST_ASSERT_EQUAL_STRING("ERR,ZERO,PARSE", r.text);

    r = parseLine("ZERO abc", Mode::INIT);
    TEST_ASSERT_EQUAL_STRING("ERR,ZERO,PARSE", r.text);
}

// ---- JOG ----

static void test_jog_delta_boundary(void) {
    ParseResult r = parseLine("JOG 2 -300", Mode::STANDBY);
    TEST_ASSERT_EQUAL_INT((int)ParseOutcome::QUEUE, (int)r.outcome);
    TEST_ASSERT_EQUAL_INT((int)Cmd::JOG, (int)r.cmd.type);
    TEST_ASSERT_EQUAL_INT(2, r.cmd.id);
    TEST_ASSERT_EQUAL_INT(-300, (int)r.cmd.a);

    // JOG/PAIR 单次步长上限：±2048 允许、±2049 拒绝（JOG_MAX_DELTA_COUNTS）
    r = parseLine("JOG 1 2048", Mode::STANDBY);
    TEST_ASSERT_EQUAL_INT((int)ParseOutcome::QUEUE, (int)r.outcome);
    r = parseLine("JOG 1 -2048", Mode::STANDBY);
    TEST_ASSERT_EQUAL_INT((int)ParseOutcome::QUEUE, (int)r.outcome);
    r = parseLine("JOG 1 2049", Mode::STANDBY);
    TEST_ASSERT_EQUAL_STRING("ERR,JOG,DELTA_TOO_LARGE", r.text);
    r = parseLine("JOG 1 -2049", Mode::STANDBY);
    TEST_ASSERT_EQUAL_STRING("ERR,JOG,DELTA_TOO_LARGE", r.text);

    r = parseLine("JOG 5 10", Mode::STANDBY); // id 越界
    TEST_ASSERT_EQUAL_STRING("ERR,JOG,PARSE", r.text);
    r = parseLine("JOG 1", Mode::STANDBY);    // 缺 delta
    TEST_ASSERT_EQUAL_STRING("ERR,JOG,PARSE", r.text);
}

// ---- PAIR ----

static void test_pair_bounds(void) {
    ParseResult r = parseLine("PAIR 1 100", Mode::STANDBY);
    TEST_ASSERT_EQUAL_INT((int)ParseOutcome::QUEUE, (int)r.outcome);
    TEST_ASSERT_EQUAL_INT((int)Cmd::PAIR, (int)r.cmd.type);
    TEST_ASSERT_EQUAL_INT(1, r.cmd.id);
    TEST_ASSERT_EQUAL_INT(100, (int)r.cmd.a);

    r = parseLine("PAIR 2 -50", Mode::STANDBY);
    TEST_ASSERT_EQUAL_INT(2, r.cmd.id);

    r = parseLine("PAIR 3 100", Mode::STANDBY); // first 仅 1|2
    TEST_ASSERT_EQUAL_STRING("ERR,PAIR,PARSE", r.text);
    r = parseLine("PAIR 0 100", Mode::STANDBY);
    TEST_ASSERT_EQUAL_STRING("ERR,PAIR,PARSE", r.text);
    r = parseLine("PAIR 1 2049", Mode::STANDBY);
    TEST_ASSERT_EQUAL_STRING("ERR,PAIR,DELTA_TOO_LARGE", r.text);
}

// ---- TORQUE ----

static void test_torque_all_and_bounds(void) {
    ParseResult r = parseLine("TORQUE all 0", Mode::INIT);
    TEST_ASSERT_EQUAL_INT((int)ParseOutcome::QUEUE, (int)r.outcome);
    TEST_ASSERT_EQUAL_INT((int)Cmd::TORQUE, (int)r.cmd.type);
    TEST_ASSERT_EQUAL_INT(0, r.cmd.id);   // 0=all
    TEST_ASSERT_EQUAL_INT(0, (int)r.cmd.a);

    r = parseLine("TORQUE ALL 1", Mode::INIT); // 大小写不敏感
    TEST_ASSERT_EQUAL_INT(0, r.cmd.id);
    TEST_ASSERT_EQUAL_INT(1, (int)r.cmd.a);

    r = parseLine("TORQUE 3 1", Mode::INIT);
    TEST_ASSERT_EQUAL_INT(3, r.cmd.id);

    r = parseLine("TORQUE 5 1", Mode::INIT);
    TEST_ASSERT_EQUAL_STRING("ERR,TORQUE,PARSE", r.text);
    r = parseLine("TORQUE all 2", Mode::INIT);
    TEST_ASSERT_EQUAL_STRING("ERR,TORQUE,PARSE", r.text);
    r = parseLine("TORQUE 1", Mode::INIT);
    TEST_ASSERT_EQUAL_STRING("ERR,TORQUE,PARSE", r.text);
}

// ---- MOVE ----

static void test_move_workspace_is_diamond_with_configured_side_length(void) {
    // 独立从当前配置边长算轴向顶点，避免误写成轴对齐方框。
    const float radius = MOVE_WORKSPACE_SIDE_MM / std::sqrt(2.0f);
    const float signs[2] = {-1.0f, 1.0f};
    TEST_ASSERT_TRUE(workspace::contains(0.0f, 0.0f));
    for (float sx : signs) {
        TEST_ASSERT_TRUE(workspace::contains(sx * radius, 0.0f));
        TEST_ASSERT_TRUE(workspace::contains(0.0f, sx * radius));
        for (float sy : signs) {
            TEST_ASSERT_TRUE(workspace::contains(sx * radius / 2.0f, sy * radius / 2.0f));
            TEST_ASSERT_TRUE(workspace::contains(sx * 25.0f, sy * 25.0f));
            TEST_ASSERT_TRUE(workspace::contains(sx * 40.0f, sy * 10.0f));
            TEST_ASSERT_FALSE(workspace::contains(sx * 35.0f, sy * 35.0f));
            TEST_ASSERT_FALSE(workspace::contains(sx * 36.0f, sy * 36.0f));
        }
    }
}

static void test_move_workspace_boundary_is_inclusive_and_rejects_outside(void) {
    const float radius = MOVE_WORKSPACE_SIDE_MM / std::sqrt(2.0f);
    const float outer = std::nextafter(radius, std::numeric_limits<float>::infinity());
    const float halfOuter = std::nextafter(radius / 2.0f, std::numeric_limits<float>::infinity());
    const float signs[2] = {-1.0f, 1.0f};
    for (float sx : signs) {
        TEST_ASSERT_FALSE(workspace::contains(sx * outer, 0.0f));
        TEST_ASSERT_FALSE(workspace::contains(0.0f, sx * outer));
        for (float sy : signs) {
            TEST_ASSERT_FALSE(workspace::contains(sx * radius / 2.0f, sy * halfOuter));
            char line[64];
            std::snprintf(line, sizeof(line), "MOVE %.9g %.9g 0", sx * radius / 2.0f, sy * radius / 2.0f);
            TEST_ASSERT_EQUAL_INT((int)ParseOutcome::QUEUE, (int)parseLine(line, Mode::START).outcome);
            std::snprintf(line, sizeof(line), "MOVE %.9g %.9g 0", sx * radius / 2.0f, sy * halfOuter);
            const ParseResult rejected = parseLine(line, Mode::START);
            TEST_ASSERT_EQUAL_INT((int)ParseOutcome::ERROR, (int)rejected.outcome);
            TEST_ASSERT_EQUAL_STRING("ERR,MOVE,OUT_OF_RANGE,运动范围超限", rejected.text);
        }
    }
}

static void test_move_workspace_rejection_never_queues_a_move(void) {
    const char* commands[] = {"MOVE 35 35 0", "MOVE -35 35 0", "MOVE 35 -35 0", "MOVE -35 -35 0",
                              "MOVE 80 0 0", "MOVE nan 0 0",
                              "MOVE 0 inf 0", "MOVE -inf 0 0", "MOVE 1e100 0 0"};
    for (const char* command : commands) {
        const ParseResult r = parseLine(command, Mode::START);
        TEST_ASSERT_EQUAL_INT((int)ParseOutcome::ERROR, (int)r.outcome);
        TEST_ASSERT_EQUAL_INT((int)Cmd::NONE, (int)r.cmd.type);
        TEST_ASSERT_EQUAL_STRING("ERR,MOVE,OUT_OF_RANGE,运动范围超限", r.text);
    }
    char outsideAxis[64];
    std::snprintf(outsideAxis, sizeof(outsideAxis), "MOVE %.9g 0 0",
                  (double)(MOVE_WORKSPACE_HALF_DIAGONAL_MM + 1.0f));
    const ParseResult outside = parseLine(outsideAxis, Mode::START);
    TEST_ASSERT_EQUAL_INT((int)ParseOutcome::ERROR, (int)outside.outcome);
    TEST_ASSERT_EQUAL_STRING("ERR,MOVE,OUT_OF_RANGE,运动范围超限", outside.text);
    TEST_ASSERT_FALSE(workspace::contains(std::numeric_limits<float>::quiet_NaN(), 0.0f));
    TEST_ASSERT_FALSE(workspace::contains(0.0f, std::numeric_limits<float>::infinity()));
    TEST_ASSERT_EQUAL_STRING("ERR,MOVE,MODE", parseLine("MOVE 35 35 0", Mode::STANDBY).text);
    TEST_ASSERT_EQUAL_STRING("ERR,MOVE,PARSE", parseLine("MOVE 35 bad 0", Mode::START).text);
}

static void test_move_parse(void) {
    ParseResult r = parseLine("MOVE 20 10 15", Mode::START);
    TEST_ASSERT_EQUAL_INT((int)ParseOutcome::QUEUE, (int)r.outcome);
    TEST_ASSERT_EQUAL_INT((int)Cmd::MOVE, (int)r.cmd.type);
    TEST_ASSERT_TRUE(std::fabs(r.cmd.x - 20.0f) < 1e-6f);
    TEST_ASSERT_TRUE(std::fabs(r.cmd.y - 10.0f) < 1e-6f);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 15.0f, r.cmd.yaw);

    r = parseLine("MOVE -5.5 2.25 0", Mode::START);
    TEST_ASSERT_TRUE(std::fabs(r.cmd.x + 5.5f) < 1e-6f);
    TEST_ASSERT_TRUE(std::fabs(r.cmd.y - 2.25f) < 1e-6f);

    r = parseLine("MOVE 20", Mode::START);
    TEST_ASSERT_EQUAL_STRING("ERR,MOVE,PARSE", r.text);
    r = parseLine("MOVE a b 0", Mode::START);
    TEST_ASSERT_EQUAL_STRING("ERR,MOVE,PARSE", r.text);
}

// ---- STOP / DIAG ----

static void test_stop_diag(void) {
    ParseResult r = parseLine("STOP", Mode::START);
    TEST_ASSERT_EQUAL_INT((int)ParseOutcome::QUEUE, (int)r.outcome);
    TEST_ASSERT_EQUAL_INT((int)Cmd::STOP, (int)r.cmd.type);

    r = parseLine("DIAG", Mode::STANDBY);
    TEST_ASSERT_EQUAL_INT((int)ParseOutcome::QUEUE, (int)r.outcome);
    TEST_ASSERT_EQUAL_INT((int)Cmd::DIAG_COLLECT, (int)r.cmd.type);

    r = parseLine("diag", Mode::STANDBY); // 小写
    TEST_ASSERT_EQUAL_INT((int)Cmd::DIAG_COLLECT, (int)r.cmd.type);
}

// ---- 权限表 ----

static void test_mode_permissions(void) {
    // MOVE 仅 START
    TEST_ASSERT_EQUAL_STRING("ERR,MOVE,MODE", parseLine("MOVE 1 1 0", Mode::STANDBY).text);
    TEST_ASSERT_EQUAL_STRING("ERR,MOVE,MODE", parseLine("MOVE 1 1 0", Mode::INIT).text);
    TEST_ASSERT_EQUAL_STRING("ERR,DEBUG",    parseLine("MOVE 1 1 0", Mode::DEBUG).text);
    // JOG/PAIR 仅 STANDBY/INIT
    TEST_ASSERT_EQUAL_STRING("ERR,JOG,MODE",  parseLine("JOG 1 10", Mode::START).text);
    TEST_ASSERT_EQUAL_STRING("ERR,PAIR,MODE", parseLine("PAIR 1 10", Mode::START).text);
    TEST_ASSERT_EQUAL_INT((int)ParseOutcome::QUEUE, (int)parseLine("JOG 1 10", Mode::INIT).outcome);
    TEST_ASSERT_EQUAL_STRING("ERR,DEBUG", parseLine("JOG 1 10", Mode::DEBUG).text);
    // TORQUE 仅 INIT；ZERO 在 STANDBY/INIT 可用
    TEST_ASSERT_EQUAL_STRING("ERR,TORQUE,MODE", parseLine("TORQUE all 1", Mode::STANDBY).text);
    TEST_ASSERT_EQUAL_STRING("ERR,TORQUE,MODE", parseLine("TORQUE all 1", Mode::START).text);
    TEST_ASSERT_EQUAL_INT((int)ParseOutcome::QUEUE, (int)parseLine("ZERO", Mode::STANDBY).outcome);
    TEST_ASSERT_EQUAL_STRING("ERR,ZERO,MODE", parseLine("ZERO", Mode::START).text);
    // FEED 禁 INIT
    TEST_ASSERT_EQUAL_STRING("ERR,FEED,MODE", parseLine("FEED 10", Mode::INIT).text);
    TEST_ASSERT_EQUAL_INT((int)ParseOutcome::SELF, (int)parseLine("FEED 10", Mode::START).outcome);
    // DEBUG：模式切换回 ERR,MODE，其余回 ERR,DEBUG
    TEST_ASSERT_EQUAL_STRING("ERR,MODE",  parseLine("INIT", Mode::DEBUG).text);
    TEST_ASSERT_EQUAL_STRING("ERR,MODE",  parseLine("STANDBY", Mode::DEBUG).text);
    TEST_ASSERT_EQUAL_STRING("ERR,DEBUG", parseLine("PING 1", Mode::DEBUG).text);
    TEST_ASSERT_EQUAL_STRING("ERR,DEBUG", parseLine("STATUS", Mode::DEBUG).text);
}

// ---- 未知/空行/分词 ----

static void test_unknown_and_empty(void) {
    TEST_ASSERT_EQUAL_STRING("ERR,EMPTY", parseLine("", Mode::STANDBY).text);
    TEST_ASSERT_EQUAL_STRING("ERR,EMPTY", parseLine("   ", Mode::STANDBY).text);
    TEST_ASSERT_EQUAL_STRING("ERR,UNKNOWN", parseLine("FOO", Mode::STANDBY).text);
    TEST_ASSERT_EQUAL_STRING("ERR,UNKNOWN", parseLine("FOO 1 2", Mode::STANDBY).text);
}

static void test_whitespace_tokens(void) {
    // 前导/连续空格分词，与末尾空格
    ParseResult r = parseLine("  JOG   2   -300  ", Mode::STANDBY);
    TEST_ASSERT_EQUAL_INT((int)ParseOutcome::QUEUE, (int)r.outcome);
    TEST_ASSERT_EQUAL_INT((int)Cmd::JOG, (int)r.cmd.type);
    TEST_ASSERT_EQUAL_INT(2, r.cmd.id);
    TEST_ASSERT_EQUAL_INT(-300, (int)r.cmd.a);

    r = parseLine("PING  2", Mode::STANDBY);
    TEST_ASSERT_EQUAL_INT(2, r.cmd.id);
}


static void test_move_requires_explicit_yaw_and_exact_arity() {
    for (const char* cmd : {"MOVE 1 2", "MOVE 1 2 3 4", "MOVE 1 2 3 4 5", "MOVE 1 2 bad"}) {
        TEST_ASSERT_EQUAL_STRING("ERR,MOVE,PARSE", parseLine(cmd, Mode::START).text);
    }
    TEST_ASSERT_EQUAL_STRING("ERR,UNKNOWN", parseLine("MOVE3 1 2 3", Mode::START).text);
    TEST_ASSERT_EQUAL_INT((int)ParseOutcome::QUEUE, (int)parseLine("MOVE 1 2 270", Mode::START).outcome);
    TEST_ASSERT_EQUAL_INT((int)ParseOutcome::QUEUE, (int)parseLine("MOVE 1 2 -270", Mode::START).outcome);
    for (const char* cmd : {"MOVE 1 2 270.01", "MOVE 1 2 -270.01", "MOVE 1 2 nan", "MOVE 1 2 inf", "MOVE 1 2 1e99"})
        TEST_ASSERT_EQUAL_STRING("ERR,MOVE,YAW_RANGE", parseLine(cmd, Mode::START).text);
}
static void test_overlong_line_is_rejected_not_truncated() {
    char line[100];
    std::memset(line, ' ', sizeof(line));
    std::memcpy(line, "MOVE 1 2 3", 10);
    line[sizeof(line)-1] = 0;
    TEST_ASSERT_EQUAL_STRING("ERR,LINE_TOO_LONG", parseLine(line, Mode::START).text);
}

int main(int argc, char** argv) {
    UNITY_BEGIN();
    RUN_TEST(test_move_requires_explicit_yaw_and_exact_arity);
    RUN_TEST(test_overlong_line_is_rejected_not_truncated);
    RUN_TEST(test_help_and_status_removed);
    RUN_TEST(test_feed_parse);
    RUN_TEST(test_ping_bounds);
    RUN_TEST(test_mode_change);
    RUN_TEST(test_zero_defaults_and_fail);
    RUN_TEST(test_jog_delta_boundary);
    RUN_TEST(test_pair_bounds);
    RUN_TEST(test_torque_all_and_bounds);
    RUN_TEST(test_move_parse);
    RUN_TEST(test_move_workspace_is_diamond_with_configured_side_length);
    RUN_TEST(test_move_workspace_boundary_is_inclusive_and_rejects_outside);
    RUN_TEST(test_move_workspace_rejection_never_queues_a_move);
    RUN_TEST(test_stop_diag);
    RUN_TEST(test_mode_permissions);
    RUN_TEST(test_unknown_and_empty);
    RUN_TEST(test_whitespace_tokens);
    return UNITY_END();
}
