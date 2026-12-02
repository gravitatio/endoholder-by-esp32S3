#pragma once
#include <stdint.h>
// project_config.h — 全部可调参数集中于此。
// 标注 [标定回填] 的值需根据实机速度、启动特性和负载基线更新。

// ===== 主机通信 =====
#define USB_BAUD 115200

// ===== 舵机总线 =====
#define SERVO_UART_RX_PIN 41
#define SERVO_UART_TX_PIN 42
#define SERVO_UART_BAUD 1000000
// 1 Mbps 下 11 字节包约 110 µs；超时只需覆盖最坏周转，过大只会在丢包时白等。
#define SERVO_SYNC_TIMEOUT_MS 3   // syncRead 总超时
#define SERVO_IO_TIMEOUT_MS 3     // 单字节超时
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
static constexpr uint16_t SERVO_HOLD_SPEED =
    (uint16_t)(SERVO_HOLD_COUNTS_PER_S / SERVO_COUNTS_PER_SPEED_UNIT + 0.5f); // 1505，仅 holdServos 使用
#define SERVO_MOVE_ACC 0             // [标定回填] acc=0 的启动特性需实机验证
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
#define MODEL_r 16.00f
#define MODEL_h 95.75f
#define MODEL_L 89.00f
// h为支点至固定出绳平面的高度，L为支点至运动圆圆心距离。
// 当前h>L：运动圆在出绳平面下方；几何圆形边界约51.983mm，与菱形范围取交集。
// k = 4096/(2π·9) ≈ 72.433183 counts/mm
static constexpr float K_COUNTS_PER_MM =
    SERVO_COUNTS_PER_REV / (2.0f * 3.14159265358979323846f * WINCH_RADIUS_MM);

// ===== 原杆轴向 Yaw：绳中心线直径14mm，正角度13收、24放 =====
#define YAW_RADIUS_MM 7.0f
static constexpr int8_t YAW_CABLE_SIGN[4] = {-1, 1, -1, 1};
#define YAW_MIN_DEG -270.0f
#define YAW_MAX_DEG 270.0f
#define YAW_DONE_TOL_DEG 4.0f          // 相对目标的角度验收容差（原2°）
#define YAW_MAX_DEG_PER_S 30.0f
#define YAW_FK_RESIDUAL_MM 4.0f       // 联合正解每路绳长残差上限（原2 mm）
#define YAW_CORRECTION_MAX_DEG 30.0f
#define POSE_CORRECTION_MAX_PASSES 2
#define START_TENSION_TIMEOUT_MS 30000u
#define MOVE_OPERATION_TIMEOUT_MS 240000u
#define PROTOCOL_LINE_CAPACITY 64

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
static constexpr int32_t ZERO_PRESET_COUNTS[4] = {2190, 2105, 2820, 2072};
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
// 全步相序由 stepper.cpp 的 GPIO 掩码表实现；停止时释放绕组。

// ===== 双核任务 =====
#define USB_TASK_PERIOD_MS 1
#define USB_TASK_PRIO 2
#define MOTION_TASK_PERIOD_MS 20
#define MOTION_TASK_PRIO 4

// ===== 判定阈值 =====
#define FEEDBACK_STALE_TICKS 3        // 连续 3 拍 syncRead 失败 → 反馈过期
// 到位/位姿验收容差在原值上放宽2倍；保护限值和自动纠正范围独立配置。
#define JOG_DONE_TOL_COUNTS 4         // JOG/PAIR 到位窗口，约0.055 mm绳长
#define MOVE_APPROACH_TOL_COUNTS 20   // 正式移动终点窗口，约0.276 mm绳长
#define MOVE_RELAX_TOL_COUNTS 10      // 起步放绳到位窗口，约0.138 mm绳长
#define MOVE_TENSION_TOL_COUNTS 20    // Load不足时，允许继续下一张紧小步的位置窗口
#define FWD_KIN_TOL_MM 4.0f           // MOVE/HOLD验收：x/y各自目标误差≤4 mm
// ===== 弹性柔度补偿 =====
// 实测编码器换算绳长比几何跨距短，差值随 Load 单调增长（绳伸长 + 结构形变）。
// 一阶近似：len += c · (Load − Load_ZERO)，每路一个系数。0 = 关闭（默认）。
// c 的标定方法见 docs/motion_error_hardening.md 第 3.14 节。
#define SERVO_COMPLIANCE_ENABLE 0
static constexpr float SERVO_COMPLIANCE_MM_PER_LOAD[4] = {0.0f, 0.0f, 0.0f, 0.0f};
#define SERVO_COMPLIANCE_MAX_MM 8.0f  // 单路补偿限幅，防止标定错误把坐标带偏
#define JOG_MAX_DELTA_COUNTS 2048     // JOG/PAIR 单次 |delta| 上限（半圈，强制小步）

// ===== 反馈丢包与运动超时解耦 =====
// 丢包的拍不推进运动预算（等价于把截止时间整体后移），避免总线抖动被记成 TIMEOUT。
// 只有连续丢失超过 MOVE_FEEDBACK_LOST_MS 才按通信故障中止，报 EVT,MOVE,NO_FEEDBACK。
#define MOVE_FEEDBACK_LOST_MS 1000    // 连续无完整四路反馈的看门狗时长
// 停稳/过载累计允许的连续丢包拍数：短时丢包只暂停计时，超过则清零重来（数据未知太久）。
#define MOVE_SETTLE_GAP_TICKS 2

// ===== 多圈模式检测重试 =====
// 上电瞬间读回失败不应让 MOVE/ZERO 永久不可用；仅在掩码不全时按间隔重试。
#define SERVO_MULTITURN_RETRY_MS 2000
#define SERVO_MULTITURN_RETRY_MAX 5

// ===== 舵机本体保护/速度 =====
// 按物理速度上限和当前相位单位推导，避免速度寄存器与段时长预算不匹配。
static constexpr uint16_t MOVE_SPEED_REG_MAX =
    (uint16_t)(CALIB_MAX_COUNTS_PER_S / SERVO_COUNTS_PER_SPEED_UNIT + 0.5f); // 2007
#define MOVE_SPEED_REG_MIN 1
#define SERVO_STALL_LOAD_PCT 80       // [标定回填] PAIR/JOG 堵转阈值（按空载/带载基线回填）
#define SERVO_STALL_TICKS 3           // 连续超载拍数 → EVT,STALL,<id>
// acc=0 是瞬时启动，起步电流尖峰不应算堵转；堵转必须是"有输出且几乎没有位移"。
#define SERVO_STALL_ARM_MS 150        // 点动开始后忽略堵转判定的时间
#define SERVO_STALL_MOVE_TOL_COUNTS 3 // 判定"没有位移"的单拍位移上限

// ===== MOVE 张力辅助（起步放绳 → 移动 → 到位张紧）=====
// load 为驱动输出 PWM 占空比的幅值，单位0.1%；不等于实际绳张力或扭矩。
#define MOVE_PRE_RELAX_COUNTS 30     // 每次 MOVE 起步四路各放绳30 counts，约0.41 mm
#define MOVE_AUX_TIMEOUT_MS 500      // 起步放绳/张紧每个固定小步的到位及停稳超时
#define MOVE_LOAD_SETTLE_MS 100      // 四路低速且位置稳定后等待此时长；张紧允许未到目标的moving标志
#define MOVE_STILL_SPEED_REG 100    // 停稳允许的速度反馈幅值（原50）；仍需连续位置稳定
#define MOVE_STILL_TOL_COUNTS 4     // 停稳等待期间相对首次静止位置允许的漂移（原2）
#define MOVE_LOAD_OVERLOAD  120       // 未到位时的高负载阈值（位置仍在收敛才算受阻）
#define MOVE_LOAD_HARD_ABORT 200      // 已到位后的静态高负载上限；只有达到此值才判过载
#define MOVE_OVERLOAD_TICKS 3         // 同一路连续3次有效反馈超限才中止
#define MOVE_LOAD_TENSION    50       // 张紧停稳后达到此值即不再追加目标，不要求位置误差归零
#define MOVE_TENSION_COUNTS  20       // 张紧单步步长；Load不足且误差在张紧窗口内才追加
#define MOVE_TENSION_MAX_COUNTS 350   // 单路张紧目标最大累计行程（约4.83 mm）；到上限仍未达Load则CHECK_FAIL

// ===== 落点纠正 =====
// 张紧可能带走位姿；在已带载的目标上叠加几何差量，最多纠正两轮，每轮再复核Load。
// 纠正不要求消除用于产生预紧力的位置误差；最终验收XY/Yaw和静态Load。
#define MOVE_LANDING_RETRY_ENABLE 1
#define MOVE_LANDING_RETRY_MM 12.0f   // 残差超过此值不做纠正，直接判失败（更可能是模型/参考问题）

// ===== 上电预设 ZERO 一致性检查 =====
// 多圈圈数掉电不保存；上电首帧反馈若与预设计数相差超过窗口，说明平台不在参考姿态。
// 0=关闭，1=只告警（EVT,ZERO,PRESET_MISMATCH），2=作废预设并要求手动 ZERO。
#define ZERO_PRESET_VERIFY_MODE 1
#define ZERO_PRESET_VERIFY_COUNTS 2048 // 半圈；正常上电应远小于此值

// ===== START 停稳后自动补紧 =====
#define LOAD_HOLD_ENABLE 1           // START/成功MOVE后启用；STOP、离开START或补紧失败时关闭
#define LOAD_HOLD_MIN 30             // 同一路停稳后的Load低于此值才触发，恢复目标沿用MOVE_LOAD_TENSION=50
#define LOAD_HOLD_LOW_TICKS 3        // 连续3次有效静态低载样本，避免单帧波动
// 补紧沿用20 counts小步、1000 ms步骤超时及120静态过载保护。
// 每次START/成功MOVE后累计最多MOVE_TENSION_MAX_COUNTS，完成一轮补紧不会重置预算。

// ===== 跨核队列 =====
#define EVENT_QUEUE_LEN 8  // 满时丢最旧事件并计数（进 DIAG）
#define CMD_QUEUE_LEN 8
