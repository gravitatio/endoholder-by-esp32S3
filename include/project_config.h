#pragma once
#include <stdint.h>
// project_config.h — 全部可调参数集中于此，业务代码禁止散落魔法数字（dev_plan P2）。
// 标注 [标定回填] 的值为保守初值，P3.5 标定后更新。

// ===== 主机通信 =====
#define USB_BAUD 115200

// ===== 舵机总线 =====
#define SERVO_UART_RX_PIN 41
#define SERVO_UART_TX_PIN 42
#define SERVO_UART_BAUD 1000000
// 绳序 +x,+y,-x,-y = ID 1,2,3,4；对边 (1,3)/(2,4)
static const uint8_t SERVO_IDS[4]     = {1, 2, 3, 4};
// 绳长增加（放绳）时，设备多圈计数的变化符号；每路只能为 +1 或 -1。
// 按当前起步反向的实机反馈统一修正：四路计数增加=收绳，计数减少=放绳。
// MOVE、JOG/PAIR、起步放绳、终点张紧与位置反馈换算共用这一配置。
static constexpr int8_t SERVO_CABLE_LENGTH_SIGN[4] = {-1, -1, -1, -1};
#define SERVO_COUNTS_PER_REV 4096
#define SERVO_COUNT_MIN 0
#define SERVO_COUNT_MAX 4095
// ===== 多圈绝对位置模式（SMS/STS 地址 9/11 角度限制置 0 启用）=====
// 启用后舵机内部维护圈数：反馈/目标为符号-幅值（bit15 方向，幅值 0..30719）。
// 掉电圈数不保存（上电只反映单圈绝对位置）；仅计数坐标仍匹配时可复用预设 ZERO。
#define SERVO_MULTI_TURN_ENABLE 1      // 1=init 时自动检测并写入 EPROM 启用
#define SERVO_MULTI_MAX_COUNTS 30719   // ±7.5 圈
// 软限位：多圈模式后舵机不再限制行程，JOG/PAIR 必须在软件侧兜底。
// 相对 ZERO 参考（未 ZERO 时相对上电位置）的允许窗口；0 表示禁用。
#define SERVO_TRAVEL_LIMIT_COUNTS 4096
// ST3032-C062 当前相位 0x7D：BIT2=1，速度单位为 0.0146 rpm（四路配置一致）。
// 物理速度统一用 counts/s 预算；下发时换算为寄存器，禁止沿用 0.732 rpm 的 /50 换算。
#define SERVO_SPEED_UNIT_RPM 0.0146f
static constexpr float SERVO_COUNTS_PER_SPEED_UNIT =
    SERVO_SPEED_UNIT_RPM * SERVO_COUNTS_PER_REV / 60.0f; // ≈0.996693 counts/s
#define SERVO_JOG_COUNTS_PER_S 2000  // [标定回填] JOG/PAIR、松弛与张紧的请求速度，约29.3 rpm
#define SERVO_HOLD_COUNTS_PER_S 1500 // 当前位置保持命令的请求速度，约22.0 rpm
static constexpr uint16_t SERVO_JOG_SPEED =
    (uint16_t)(SERVO_JOG_COUNTS_PER_S / SERVO_COUNTS_PER_SPEED_UNIT + 0.5f); // 2007
static constexpr uint16_t SERVO_MOVE_SPEED =
    (uint16_t)(SERVO_HOLD_COUNTS_PER_S / SERVO_COUNTS_PER_SPEED_UNIT + 0.5f); // 1505，仅 holdServos 使用
#define SERVO_MOVE_ACC 0             // [标定回填] acc=0 语义 P3.5 第 5 步验证后回填
#define CALIB_MAX_COUNTS_PER_S 2000  // [标定回填] MOVE 物理速度预算及上限
#define MOVE_MIN_TIME_FACTOR 1.25f   // 正式全行程时长 = max(下限, max|Δ|/标定速率 × 因子)
#define MOVE_MIN_TIME_MS 50          // 正式全行程时长下限
#define MOVE_TIMEOUT_FACTOR 1.5f     // 正式全行程超时安全网 = 预算 T × 因子
#define MOVE_TIMEOUT_MARGIN_MS 500   // 仅TIMEOUT_2：缩放前余量，最终预算还要乘MOVE_TIMEOUT_SCALE
#define MOVE_TIMEOUT_SCALE 2         // MOVE 各阶段最终超时预算整体放大2倍
#define JOG_TIMEOUT_FACTOR 2         // JOG/PAIR 超时 = 预算时长 × 因子
#define JOG_TIMEOUT_MARGIN_MS 1000   // JOG/PAIR 超时额外余量（堵转保护兜底）

// ===== 绳轮与模型 =====
#define WINCH_RADIUS_MM 9.0f
#define MODEL_R 68.90f
#define MODEL_r 8.77f
#define MODEL_h 95.75f
#define MODEL_L 144.00f
// k = 4096/(2π·9) ≈ 72.433183 counts/mm
static constexpr float K_COUNTS_PER_MM =
    SERVO_COUNTS_PER_REV / (2.0f * 3.14159265358979323846f * WINCH_RADIUS_MM);

// ===== MOVE 目标活动空间 =====
// 原点为中心，正方形对角线与X/Y轴重合：|x|+|y| <= 边长/√2，边界允许。
#define MOVE_WORKSPACE_SIDE_MM 85.0f
static constexpr float MOVE_WORKSPACE_HALF_DIAGONAL_MM =
    (float)(MOVE_WORKSPACE_SIDE_MM / 1.4142135623730950488); // 约60.104 mm，最后才舍入为float

// ===== 上电 ZERO 预设 =====
// 上电仅加载参考，不移动、不改舵机计数。手动 ZERO 可覆盖本次运行，重启后重读此处。
#define ZERO_PRESET_ENABLE 1         // 1=上电加载；0=禁用，需手动 ZERO
// 实测 ZERO 回执 REF 中的四路计数，顺序与 SERVO_IDS 一致；更换标定后在此回填。
// 2026-11-25 用户提供的零点参考；各值须在 ±SERVO_MULTI_MAX_COUNTS 内。
static constexpr int32_t ZERO_PRESET_COUNTS[4] = {290, 816, 853, 3634};
// 当时 ZERO 命令的 x/y（mm）；ZERO 不带参数即 0,0。参考绳长由模型重新计算。
#define ZERO_PRESET_X_MM 0.0f
#define ZERO_PRESET_Y_MM 0.0f

// ===== 步进（TB6612 两相四线，2000us/全步 = 500 steps/s）=====
#define STEP_AIN1 12
#define STEP_AIN2 11
#define STEP_BIN1 13
#define STEP_BIN2 14
#define STEP_PWMA 10  // 上电拉高（防 TB6612 漂移）
#define STEP_PWMB 21  // 上电拉高
#define STEP_PERIOD_US 2000
#define STEP_RATE_HZ 500
// 全步相序（位序 AIN1,AIN2,BIN1,BIN2）；反向逆序；停止 0b0000 释放绕组
static const uint8_t STEP_SEQ[4] = {0b1010, 0b0110, 0b0101, 0b1001};

// ===== 双核任务 =====
#define USB_TASK_PERIOD_MS 1
#define USB_TASK_PRIO 2
#define MOTION_TASK_PERIOD_MS 20
#define MOTION_TASK_PRIO 4

// ===== 判定阈值 =====
#define FEEDBACK_STALE_TICKS 3        // 连续 3 拍 syncRead 失败 → 反馈过期
#define MOVE_DONE_TOL_COUNTS 2        // 到位窗口 2 counts ≈ 0.028 mm
#define MOVE_APPROACH_TOL_COUNTS 5   // 正式移动终点窗口，约0.069 mm绳长
#define MOVE_RELAX_TOL_COUNTS 5      // 起步放绳到位窗口
#define MOVE_TENSION_TOL_COUNTS 10   // Load不足时，允许继续下一张紧小步的位置窗口
#define FWD_KIN_TOL_MM 2.0f           // MOVE 最终段正解校验容差（张紧后落点允许偏差 ≤2mm）
#define JOG_MAX_DELTA_COUNTS 2048     // JOG/PAIR 单次 |delta| 上限（半圈，强制小步）
// ===== 舵机本体保护/速度 =====
// 按物理速度上限和当前相位单位推导，避免速度寄存器与段时长预算不匹配。
static constexpr uint16_t MOVE_SPEED_REG_MAX =
    (uint16_t)(CALIB_MAX_COUNTS_PER_S / SERVO_COUNTS_PER_SPEED_UNIT + 0.5f); // 2007
#define MOVE_SPEED_REG_MIN 1
#define SERVO_STALL_LOAD_PCT 80       // [标定回填] PAIR/JOG 堵转阈值（P3.5 空载基线后回填）
#define SERVO_STALL_TICKS 3           // 连续超载拍数 → EVT,STALL,<id>

// ===== MOVE 张力辅助（起步放绳 → 移动 → 到位张紧）=====
// load 为驱动输出 PWM 占空比的幅值，单位0.1%；不等于实际绳张力或扭矩。
#define MOVE_PRE_RELAX_COUNTS 30     // 每次 MOVE 起步四路各放绳30 counts，约0.41 mm
#define MOVE_AUX_TIMEOUT_MS 500      // 起步放绳/张紧每个固定小步的到位及停稳超时
#define MOVE_LOAD_SETTLE_MS 100      // 四路低速且位置稳定后等待此时长；张紧允许未到目标的moving标志
#define MOVE_STILL_SPEED_REG 50     // 停稳允许的速度反馈幅值；仍需连续位置稳定，不能单凭低速判断
#define MOVE_STILL_TOL_COUNTS 2     // 停稳等待期间相对首次静止位置允许的漂移
#define MOVE_LOAD_OVERLOAD  120       // 正式移动终点停稳后，检查静态Load是否持续超限
#define MOVE_OVERLOAD_TICKS 3         // 停稳后同一路连续3次有效反馈超限才中止
#define MOVE_LOAD_TENSION    50       // 张紧停稳后达到此值即不再追加目标，不要求位置误差归零
#define MOVE_TENSION_COUNTS  20       // 张紧单步步长；Load不足且误差在张紧窗口内才追加
#define MOVE_TENSION_MAX_COUNTS 350   // 单路张紧目标最大累计行程（约4.83 mm）；到上限仍未达Load则CHECK_FAIL

// ===== START 停稳后自动补紧 =====
#define LOAD_HOLD_ENABLE 1           // START/成功MOVE后启用；STOP、离开START或补紧失败时关闭
#define LOAD_HOLD_MIN 30             // 同一路停稳后的Load低于此值才触发，恢复目标沿用MOVE_LOAD_TENSION=50
#define LOAD_HOLD_LOW_TICKS 3        // 连续3次有效静态低载样本，避免单帧波动
// 补紧沿用20 counts小步、1000 ms步骤超时及120静态过载保护。
// 每次START/成功MOVE后累计最多MOVE_TENSION_MAX_COUNTS，完成一轮补紧不会重置预算。

// ===== 跨核队列 =====
#define EVENT_QUEUE_LEN 8  // 满时丢最旧事件并计数（进 DIAG）
#define CMD_QUEUE_LEN 8
