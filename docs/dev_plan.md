# RCM-endoholder 固件开发完成计划

更新日期：2026-11-19
依据：[docs/proj_guide.md](proj_guide.md)（2026-11-19 版）、`D:/lab project/lab-ren/endo-holder/kinematics/ideal_cable_model/` 下的 model.py / test_model.py / 验证结果.json / 完整推导.md、FTServo_Arduino 2.0.0。

> 本文是执行计划，标注 **[假设]** 的条目需要在联调时与实物确认，不影响编码先行。

---

## 1. 目标与范围

ESP32-S3 固件：USB CDC 串口接收命令 → 四路总线舵机（FTServo 位置模式）驱动四绳平台 x/y 运动 + TB6612 驱动两相四线步进电机独立进给；按请求由 DIAG 返回完整反馈，动作事件即时回复。

**范围外（本期不做）：** 实测绳张力闭环、进给毫米换算与软限位、自动原点归位、连续自动轨迹。当前用舵机Load实现终点张紧及START停稳后补紧，Load不等于实测绳张力。

## 2. 交付物与文件结构

```
src/main.cpp              入口：引脚初始化、任务创建、定时器配置
include/project_config.h  全部可调参数（引脚、ID、模型尺寸、k、速度、阈值）
include/kinematics.h      运动学 C++ 移植（纯计算，无硬件依赖）
include/zero_reference.h  上电 ZERO 预设校验与参考加载（纯计算，无舵机操作）
include/workspace.h       MOVE正方形目标活动范围校验（解析端与执行端共用）
include/load_hold.h       START停稳后低载触发、补紧与累计行程/超时/过载保护（纯计算）
include/device_math.h     多圈符号-幅值解码 + 多圈范围钳制（decodeSignMag/clampMultiTurn），native 单测覆盖
include/servo_bus.h/.cpp  FTServo 封装（同步读/写、转矩、PING、反馈采集）
include/stepper.h/.cpp    步进相序表、硬件定时器 ISR、计步与事件
include/protocol_core.h/.cpp  行协议解析核心（纯 C++，native 单测）；protocol.h/.cpp 只做格式化
include/app_state.h       模式状态机、ZERO 参考、共享数据与队列句柄
test/test_kinematics/     native 单测（Unity），对齐 Python 金样
scripts/host_check.py     主机侧串口联调脚本（可选，pyserial）
docs/dev_plan.md          本计划
docs/flow_manual.md       通信流程手册：每个流程的实例通信（命令/回复/事件实录）
docs/checkpoint_*.md      检查点烧录验证清单（A/B/C，按阶段更新）
```

## 3. 阶段总览

| 阶段 | 内容 | 主要产出 | 验证方式 | 预估 |
|---|---|---|---|---|
| P0 | 环境与骨架 | platformio.ini 补依赖、空工程可编译 | `pio run` 通过、FTServo 就位 | 0.5 d |
| P1 | 运动学 C++ 移植 | kinematics.h + native 单测 | 金样数值全对（容差 1e-4 mm） | 1 d |
| P2 | 配置头 | project_config.h | 编译期参数集中 | 0.5 d |
| P3 | 舵机总线层 | servo_bus + P3.5 速度/定时标定 | PING/点动实测 + 标定回填 | 1 d |
| P4 | 步进层 | stepper + ISR | 空载相序示波器/手转验证 | 0.5 d |
| P5 | 协议与状态机 | protocol + app_state | 无硬件回环测试（模拟回复） | 1 d |
| P6 | 双核集成 | main.cpp 任务/队列/互斥 | 整机联调 | 1 d |
| P7 | 联调与验收 | 联调清单执行记录 | 验收清单全过 | 1–2 d |

依赖顺序：P0 → P1/P2 并行 → P3/P4 并行 → P3.5 标定 → P5 → P6 → P7。

## 4. 各阶段详情

### P0 环境与骨架

- platformio.ini 增加：

```ini
lib_deps =
    https://github.com/ftservo/FTServo_Arduino.git#2.0.0  ; 锁 tag 2.0.0

[env:native]
platform = native
test_framework = unity
```

- 确认 `.pio/libdeps/esp32s3_n8r8/FTServo/examples/SMS_STS/` 四个示例（Ping / FeedBack / SyncWritePos / SyncRead）落盘，作为 P3 的 API 依据。
- 空 main.cpp 放 setup/loop 占位，首次 `pio run` 通过（当前 main.cpp 为空文件，注意先写入内容）。
- 约定 `SMS_STS` 为舵机应用层类（FTServo 库与 SCServo 同源），头文件 `SCServo.h` 下的 `SMS_STS`。

### P1 运动学 C++ 移植（先测后码）

把 model.py 的 `CableSphereModel` 移植为纯函数 C++（namespace `kin`，全部 `float` 即可，ESP32-S3 单精度 FPU 足够）：

- 参数：`R=68.90f, r=8.77f, h=95.75f, L=144.00f`（放 project_config.h，类默认值同 Python）。
- 函数：`center(x,y)→(x,y,z)`、`inverse(x,y)→4 绳长`、`forward(len4)→(x,y,z)`、`theta_max()`、`rho_max()`、`k()`；jacobian/attachments 本期固件用不到，可先不移植。
- 错误语义：Python 抛 ValueError → C++ 用返回 `bool` + 输出参数，或 `std::optional`（Arduino 环境 C++17 可用）。
- **native 单测直接抄 test_model.py 的断言，金样值取自验证结果.json：**

| 用例 | 期望值 |
|---|---|
| 零姿态四绳长 | 77.09526185181552 mm ×4 |
| (20,10) 逆解 | 61.37718016460017 / 70.85008112534508 / 93.87567825150458 / 86.84743149097208 |
| rho_max / theta_max | 60.954450088545634 mm / 25.0427769654953° |
| 边界 (rho_max,0) 逆解 | 31.000553844943816 / 92.39071264646692 / 127.82124890781641 / 92.39071264646692 |
| 越界 / 不相容 / 非正长度 | 全部拒绝 |
| 正逆解回代 | 误差 < 1e-4 mm（float 精度下） |
| 随机 1000 组几何一致性 | 误差 < 1e-4 mm |

- 与 Python double 金样的容差取 **1e-4 mm**（float32 相对精度约 1e-7，1e-4 足够富余）。

### P2 配置头 project_config.h

集中全部参数（编译期常量），禁止散落魔法数字：

```cpp
// 舵机总线
SERVO_UART_RX_PIN 41, SERVO_UART_TX_PIN 42, SERVO_UART_BAUD 1000000
SERVO_IDS {1,2,3,4}, SERVO_CABLE_LENGTH_SIGN {-1,-1,-1,-1}  // 放绳时的计数符号；当前计数增加收绳
SERVO_COUNTS_PER_REV 4096, SERVO_COUNT_MIN 0, SERVO_COUNT_MAX 4095
SERVO_SPEED_UNIT_RPM 0.0146f, SERVO_JOG_SPEED≈2007, SERVO_MOVE_SPEED≈1505, SERVO_MOVE_ACC 0   // ST3032-C062 当前相位速度单位；JOG≈2000 counts/s，保持≈1500 counts/s
SERVO_MULTI_TURN_ENABLE 1, SERVO_MULTI_MAX_COUNTS 30719, SERVO_TRAVEL_LIMIT_COUNTS 4096
// ↑ 多圈绝对位置模式（地址 9/11=0，init 自动检测/写入 EPROM）；±7.5 圈；JOG/PAIR 软限位（相对 ZERO/上电参考）
CALIB_MAX_COUNTS_PER_S 2000, MOVE_MIN_TIME_FACTOR 1.25f, MOVE_MIN_TIME_MS 50
// ↑ 当前配置；MOVE 走速度寄存器同步（GOAL_TIME 内存表标"预留"不支持），速度按全行程 T 折算
// 绳轮与模型
WINCH_RADIUS_MM 9.0f, MODEL_R 68.90f, MODEL_r 8.77f, MODEL_h 95.75f, MODEL_L 144.00f
// 步进
STEP_AIN1 12, STEP_AIN2 11, STEP_BIN1 13, STEP_BIN2 14
STEP_PWMA 10, STEP_PWMB 21   // 上电拉高
STEP_PERIOD_US 2000, STEP_RATE_HZ 500
// 任务
USB_TASK_PERIOD_MS 1, USB_TASK_PRIO 2, MOTION_TASK_PERIOD_MS 20, MOTION_TASK_PRIO 4
// 判定阈值
FEEDBACK_STALE_TICKS 3, MOVE_DONE_TOL_COUNTS 2, FWD_KIN_TOL_MM 2.0f  // 过期=连续 3 拍 syncRead 失败
MOVE_APPROACH_TOL_COUNTS 5, MOVE_STILL_SPEED_REG 50       // 正式移动终点计数容差 / MOVE停稳速度幅值上限
MOVE_RELAX_TOL_COUNTS 5, MOVE_TENSION_TOL_COUNTS 10      // 放绳窗口 / 张紧Load不足时允许追加目标的窗口
JOG_MAX_DELTA_COUNTS 2048               // JOG·PAIR |delta| 上限
SERVO_STALL_LOAD_PCT 80, SERVO_STALL_TICKS 3                // PAIR/JOG 堵转保护（P3.5 空载基线后回填）
```

### P3 舵机总线层 servo_bus

- 类 `ServoBus`：持有 `SMS_STS`，独占 Serial1（只有 ServoMotion 任务调用；DEBUG 透传时本层完全停用）。
- 接口（对齐 FTServo 示例）：

```cpp
bool init();                              // Serial1 + syncRead 链 + Ping + 多圈模式检测/启用（读回校验）
void shutdown();                          // 释放 syncRead 缓冲并结束 Serial1（DEBUG 透传前调用）
bool ping(uint8_t id);
bool setTorque(uint8_t id, bool on);      // TorqueEnable / setTorqueAll(bool)
int  readPos(uint8_t id);                 // 单路多圈位置（符号-幅值）；失败 -1
bool syncFeedback();                      // 每拍：syncReadBlock 位置+速度+负载，逐路解码；丢包路冻结
int16_t pos[4]; int16_t load[4];          // 多圈绝对位置（-30719..30719，已解码）/负载
bool haveRaw(); bool feedbackStale();     // 四路有样本 / 连续失败判过期
bool axisFresh(int i);                    // 该路本拍已解码（JOG/PAIR 前置）
bool multiTurnOk(); uint8_t multiTurnMask();  // 四路多圈模式全部启用 / 逐路掩码（DIAG BUS multi）
int32_t posAtInit(int i);                 // init 时位置快照（未 ZERO 时 JOG 软限位参考）
bool writePos(uint8_t id, int16_t pos, uint16_t speed);   // 单路（JOG/PAIR），|pos|≤30719
bool syncWritePos(const int16_t pos[4], uint16_t speed);  // 四路同包广播（同启）
int  readLoad(uint8_t id); int readVoltage(uint8_t id); int readTemp(uint8_t id);
```

- **多圈绝对位置模式（核心设计，替代软件解卷）：** 舵机内存表地址 9/11（最小/最大角度限制）同为 0 时进入多圈模式，反馈/目标均为**符号-幅值**（bit15=方向、bits0..14=幅值 0..30719，即 ±7.5 圈），圈数由舵机固件维护——固件不再做软件解卷、解卷帧、跨圈方向位分段。`init()` 自动检测并按需写 EPROM 启用（unLockEprom→写 0→LockEprom→读回校验），`multiTurnMask` 记录逐路结果；四路未全部启用时 ZERO/MOVE 回 `NO_MULTITURN`，JOG/PAIR 降级为单圈 0..4095。
  - **掉电圈数不保存：** 舵机上电后只反映当前单圈绝对位置；固定 ZERO 预设不能恢复多圈圈数，计数坐标不匹配时必须重新 ZERO。仅 ESP32 重启会加载配置预设；运行期间断线/短时丢包**不丢圈数**，恢复后直接可用（无需重 ZERO，进 DEBUG 也不作废参考）。
  - **软限位：** 多圈模式下舵机不再限制行程，JOG/PAIR 在软件侧兜底——目标相对参考（已 ZERO 用 zeroRef，否则用上电快照 posAtInit）超出 `SERVO_TRAVEL_LIMIT_COUNTS(4096)` 回 `ERR,*,OUT_OF_RANGE`。
  - 本项目全工作空间绳长跨度 ≈ 7013 counts ≈ 1.71 圈，远在 ±7.5 圈内；MOVE 目标经 `clampMultiTurn` 钳制为双保险。
  - 20 ms 周期反馈采样不再需要软件解卷的采样上限检查（圈数由舵机固件维护）。
- **[假设]** 半双工接口板：若板载方向自动控制则无需方向引脚；否则在 FTServo 的 SCSerial 方向引脚配置处接实际 GPIO（联调确认）。
- 总线超时/校验错误计数进 DIAG；单次失败不崩溃，回 `ERR,BUS`。

### P3.5 舵机速度与定时标定（P3 完成后立即做，先于 P5）

P3 一结束就做，只需秒表，不需要完整机构（单路空载即可）：

1. **速度寄存器→计数率曲线：** 当前 ST3032-C062 相位使用 `0.0146 rpm/单位`，先测 speed 寄存器 1/1000/1505/2007 的实际耗时，换算 `counts/s = reg×0.0146×4096/60 ≈ reg×0.9967`，确认带载速度。
2. **回填配置：** 以带载实测速率校正 `CALIB_MAX_COUNTS_PER_S`（MOVE 全行程速度预算）和 `SERVO_JOG_COUNTS_PER_S`；寄存器上限由当前速度单位自动计算，避免沿用旧的 0.732 rpm 或 `/50` 换算。
3. **多圈模式启用验证：** `DIAG` 看 `BUS multi=15`（四路全部启用）；若某路失败：断电重启再试，仍不行说明该路型号不支持（SCS 系列无此功能）——此时 ZERO/MOVE 回 `NO_MULTITURN`，JOG/PAIR 降级单圈。
4. **速度寄存器同步验证：** 用不同速度寄存器走同一段，秒表核对四路同启同止与耗时线性度；按当前 `0.0146 rpm/单位` 换算 counts/s。GOAL_TIME 定时运行已弃用（内存表标"预留"无功能）。
5. **acc 启动特性验证：** 对比 acc=0 与显式 acc（如 10）在速度同步下的启动段（是否猛拉/冲绳），确认 acc=0 语义；必要时回填非零 `SERVO_MOVE_ACC`。
6. **记录空载负载基线：** 四路 load 寄存器空载值，作为 PAIR/JOG 堵转阈值 `SERVO_STALL_LOAD_PCT/SERVO_STALL_TICKS` 的参照。

标定值为**空载上限**，MOVE 带载实际更慢（速度寄存器上限兜底，到位安全网兜底，但 T 偏紧、MOVE 比预算慢）。P7 第 6 步复验带载长行程耗时 vs 预算，偏差大则提高 `MOVE_MIN_TIME_FACTOR` 或带载复标 `CALIB_MAX_COUNTS_PER_S`。

### P4 步进层 stepper

- 相序表（IRAM 常量）：`{0b1010, 0b0110, 0b0101, 0b1001}`（位序 AIN1,AIN2,BIN1,BIN2），反向逆序，停止 `0b0000` 释放绕组。
- 硬件定时器（timer 0，80 MHz 分频到 1 MHz，alarm 2000 → 500 Hz），**常开**；`IRAM_ATTR` ISR：
  - 空闲直接返回；有行程则推进相序、更新 `position`（int32 开环累计）、行程耗尽时输出 `0000` 并 `xQueueSendFromISR` 完成事件。
  - **只写 GPIO 寄存器（`GPIO.out_w1ts/out_w1tc` 宏），不调用 USB、舵机总线、非 IRAM 函数。**
- API（任务侧）：`feed(int32 steps)`（带符号；0=连续直到 STOP）、`stop()`、`isRunning()`、`getPosition()`。
- 事件：`EVT,FEED,DONE,pos=<n>` / `EVT,FEED,ABORTED,pos=<n>`。

### P5 协议与状态机 protocol + app_state

**状态机：** 上电 STANDBY；INIT / START / DEBUG / STANDBY 四个模式均可由命令切换，STANDBY 是上电默认态、也是任意模式的返回目标（guide §7 已对齐为四状态）。

**上电 ZERO 预设：** `project_config.h` 集中定义 `ZERO_PRESET_ENABLE=1`、`ZERO_PRESET_COUNTS={290,816,853,3634}`、`ZERO_PRESET_X_MM=0`、`ZERO_PRESET_Y_MM=0`。`setup()` 在创建两核任务前仅加载一次，校验四路计数在±30719内、模型及参考姿态有效，再由模型生成参考绳长并置 `zeroed=true`；成功输出 `OK,ZERO,PRESET`，配置无效输出 `ERR,ZERO_PRESET,INVALID_CONFIG` 且保持未ZERO。禁用时无加载消息。加载不读写舵机、不移动、不改变模式或转矩，当前位姿等待实时反馈计算，MOVE仍受多圈及反馈检查约束。手动ZERO可覆盖本次运行的参考；总线重试、进出模式不会重载，ESP32重启后重新使用配置。手动值不写Flash，需回填配置并重新烧录才能持久使用。

| 模式 | 舵机 | 步进 | 说明 |
|---|---|---|---|
| STANDBY | JOG/PAIR/ZERO/PING/DIAG 可用 | FEED/STOP 可用 | 上电默认；任意模式可命令返回 |
| INIT | 进入即四路转矩关；JOG/PAIR/TORQUE/ZERO 可用 | 禁用（FEED 回 ERR,MODE） | 按五步流程调零 |
| START | MOVE 可用（需已 ZERO）；空闲停稳后后台Load保持；JOG/PAIR 不可用 | FEED/STOP 可用 | STOP可关闭后台补紧 |
| DEBUG | ServoMotion 停用总线；握手后 USB↔Serial1 透传（见 P6） | 禁用 | 直调舵机 |

**在途互斥：** MOVE 执行中，新 MOVE 回 `ERR,MOVE,BUSY`（JOG/PAIR 在 START 本就被 `ERR,MODE` 拒绝），STOP 打断当前 MOVE；**FEED 不受影响**——进给轴与四绳平台是独立执行器（FEED 由 Core0/ISR 服务、不占舵机总线），可与 MOVE 并行执行，两者无联动、无补偿。

**命令集与回复格式**（统一 `OK,<CMD>,...` / `ERR,<CMD>,<CODE>[,详情]`，CRLF 行协议，仿 reference/IDchanger.cpp 风格；事件前缀 `EVT,`）：

| 命令 | 参数 | 说明 / 约束 |
|---|---|---|
| `HELP` | — | 命令列表 |
| `PING <id>` | 1..4 | 舵机总线探测 |
| `INIT / START / DEBUG / STANDBY` | — | 模式切换；回执 `OK,<MODE>` 由 Core1 落定模式后经 `MODE_READY` 事件发出（DEBUG 走 `OK,DEBUG`+`EVT,MODE,DEBUG_READY` 握手）；Core0 用 parseMode（含在途模式切换）解析，`INIT`+`ZERO` 连发不再被旧模式拒绝 |
| `ZERO [x y]` | 夹具姿态，默认 0,0 | STANDBY/INIT 可用；读四路当前计数→参考计数；参考绳长=inverse(夹具姿态)；置 zeroed，覆盖本次运行的预设参考但不写Flash；回显参考计数与绳长，并提示确认夹具仍处于参考姿态（理绳可能碰动）；不改变模式和转矩 |
| `JOG <id> <delta>` | delta 计数，正=收绳 | 目标 = 当前多圈绝对位置 − SERVO_CABLE_LENGTH_SIGN[i]·delta，当前为位置+delta；目标、反馈、起步放绳及张紧统一经device_math换算（符号-幅值由库置 bit15）；INIT 中自动恢复该路转矩；\|delta\|>2048 回 `ERR,JOG,DELTA_TOO_LARGE`；无新鲜反馈 `ERR,JOG,NO_FEEDBACK`；软限位越界 `ERR,JOG,OUT_OF_RANGE`；仅 STANDBY/INIT（START 回 `ERR,JOG,MODE`） |
| `PAIR <first_id> <delta>` | first_id∈{1,2}→对边(1,3)/(2,4) | 两路同步同 delta（各自以当前多圈绝对位置为基准）；错误码同 JOG（DELTA_TOO_LARGE/NO_FEEDBACK/OUT_OF_RANGE/MODE）；仅 STANDBY/INIT |
| `TORQUE <id\|all> <0\|1>` | — | INIT 手动调绳用；**[假设]** 转矩关时位置写入被舵机忽略，需实机确认 |
| `MOVE <x> <y>` | mm | 仅 START+已 ZERO+四路多圈模式；活动范围越界 `ERR,MOVE,OUT_OF_RANGE,运动范围超限`、未 ZERO `ERR,MOVE,NOT_ZEROED`、多圈未启用 `ERR,MOVE,NO_MULTITURN`、无新鲜反馈 `ERR,MOVE,NO_FEEDBACK`、模型几何不可达 `ERR,MOVE,OUT_OF_GEOM`、在途 `ERR,MOVE,BUSY`；逆解→多圈绝对最终目标（clampMultiTurn）→起步放绳后一次广播、四路按全行程比例配速→立即回 `OK,MOVE,QUEUED`；终点张紧后发 `EVT,MOVE,DONE`，正式移动超时发 `EVT,MOVE,TIMEOUT_2` 并停止 |
| `FEED <steps>` | 带符号；0=连续 | 500 steps/s；完成/中止事件 |
| `STOP` | — | 停步进；关闭后台Load保持，同时以当前计数作目标刹停舵机在途运动 |
| `DIAG` | — | 唯一完整反馈命令；以 `END` 结束 |

**DIAG（分行输出）：**
每个 USB 任务周期只发送一行，顺序为 `DIAG`、`STAT`、`S1..S4`、`BUS`、`STEP`、`REF`、`HOLD`、`DROPPED`、`END`。`STAT` 行包含模式、ZERO 标志、平台坐标、独立进给位置和状态；未 ZERO、反馈过期或四绳不相容时坐标为 `?`。`HOLD`显示OFF/WAITING/MONITORING/ADJUSTING及min=30、target=50。主机必须读到 `END` 才视为完整结果。

**堵转保护（PAIR/JOG）：** 每拍读运动路 load，≥ `SERVO_STALL_LOAD_PCT` 连续 `SERVO_STALL_TICKS` 拍 → 中止该命令并回 `EVT,STALL,<id>`（保持转矩，由用户 STOP/调整）；阈值以 P3.5 空载基线为参照，联调微调。

**事件一览（EVT,）：**
`EVT,MOVE,DONE` / `EVT,MOVE,TIMEOUT_<n>` / `EVT,MOVE,CHECK_FAIL` / `EVT,FEED,DONE,pos=<n>` / `EVT,FEED,ABORTED,pos=<n>` / `EVT,STALL,<id>` / `EVT,MODE,DEBUG_READY` / `EVT,MODE,STANDBY_READY`（多圈模式下无 FRAME_LOST；进出 DEBUG/断线恢复不丢参考）。

**MOVE 到位判定与同步（关键设计）：**
- MOVE目标先检查正方形活动范围：`MOVE_WORKSPACE_SIDE_MM=72`，原点为中心，对角线与X/Y轴重合，`abs(x)+abs(y) ≤ 72/√2 mm`（约50.911688 mm），包含边界。解析端越界或非有限坐标立即返回 `ERR,MOVE,OUT_OF_RANGE,运动范围超限` 且不入队；Core1在停止后台补紧和起步放绳前重复检查，失败回同一错误。ZERO/JOG/PAIR/DEBUG不使用该目标边界；实际插补和张紧偏移仍非严格笛卡尔路径限位。
- 目标计数按**多圈绝对**计算：`lround(ref[i] + dir[i]*k*(Lt[i]−Lref[i]))` 再 `clampMultiTurn`（±30719 双保险）；活动范围之后仍检查模型几何 `hypot(x,y) ≤ rho_max`，几何不可达回 `ERR,MOVE,OUT_OF_GEOM`。
- **连续正式移动（速度寄存器；GOAL_TIME 已弃用）：** 多圈模式直接接受 ±30719 最终目标，无需跨圈拆段。起步放绳完成后用一次 `syncWritePos` 四路同包广播，按全行程最大位移计算 `T = max(MOVE_MIN_TIME_MS, max|Δcount| / CALIB_MAX_COUNTS_PER_S × MOVE_MIN_TIME_FACTOR)`，各路按自身位移/T 换算速度寄存器并夹在 `[MOVE_SPEED_REG_MIN, MOVE_SPEED_REG_MAX]`。
- 中间不再下发 waypoint，也不要求中间停稳或检查 Load；只有最终目标位置误差 ≤ `MOVE_APPROACH_TOL_COUNTS`（5）、速度幅值≤50、移动标志为零并连续100 ms位置漂移≤2 counts后，才进行静态 Load 和张紧。放绳使用±5 counts窗口及相同停稳条件。
- **张紧以Load为准：** 四路低速并连续100 ms位置稳定后检查Load，不因未到位置目标或moving=1阻挡采样。Load≥50的路保留产生拉力的原目标；Load不足且误差≤10 counts时追加20 counts目标。结束前必须四路当前Load全部达标，已达标的路会随其他路收紧重新评估。累计目标350 counts或多圈边界、已进入位置窗口仍Load不足时CHECK_FAIL，并输出TENSION_LIMIT故障快照；保持原有1000 ms步骤预算。
- **超时步骤诊断：** TIMEOUT_1=起步放绳，TIMEOUT_2=整段正式移动，TIMEOUT_3=张紧初始停稳等待，TIMEOUT_4=当前张紧小步；MOVE_FAULT附step_no/wait_ms/limit_ms/seg，其中正式移动固定为`seg=1/1`。
- **TIMEOUT_2等待余量：** 当前 `MOVE_TIMEOUT_MARGIN_MS=500`，正式移动超时为 `2×[floor(T_ms×1.5)+640] ms`；起步放绳、张紧和后台补紧各使用1000 ms步骤预算。
- **到位判定分工：** 正式移动只查最终**舵机多圈计数差** ≤ MOVE_APPROACH_TOL_COUNTS（5 counts ≈ 0.069 mm绳长）；张紧结束后追加**正解校验**，x、y各自与请求相差 ≤ FWD_KIN_TOL_MM（2 mm），超差回 `EVT,MOVE,CHECK_FAIL`（绳伸长/打滑残余，供上位机重发）。

**ZERO 与 INIT 五步流程对照（proj_guide §5）：**
装夹具 → `INIT`（自动关四路转矩）→ 手动理绳 → `PAIR` 对边收紧（重复小步）→ `JOG` 单路微调（如 `JOG 1 -1` 放松 1 号一计数）→ **确认夹具仍处于参考姿态（理绳可能碰动，重新装夹/目视核对）** → `ZERO [x y]` 记录参考。

**START后台最低Load保持：** `LOAD_HOLD_ENABLE=1`；进入START或MOVE成功后启用，要求ZERO、多圈可用与四路有效反馈。MOVE/JOG活动期间不推进后台控制，新MOVE可抢占后台补紧。复用张紧停稳门槛，某一路静态Load连续 `LOAD_HOLD_LOW_TICKS=3` 次低于 `LOAD_HOLD_MIN=30` 后，按20 counts小步恢复至四路 `MOVE_LOAD_TENSION=50`。保留已加载目标，每步1000 ms超时，静态Load≥120连续3次过载；每次启用后的单路累计目标上限350 counts，多轮恢复不重置预算。STOP、退出START、MOVE失败及后台故障均保持关闭；下一次START/成功MOVE可重新启用。输出EVT,HOLD,STARTED/DONE/TIMEOUT/LIMIT/OVERLOAD，故障另附HOLD_FAULT/HOLD_WAIT和四路快照。30是低载补紧触发值，动作期间不保证瞬时Load下限；补紧后的实际位置继续由反馈更新，不重新验收MOVE落点。

### P6 双核集成 main.cpp

| 执行单元 | 核心 | 周期 | 优先级 | 职责 | 禁止 |
|---|---|---|---|---|---|
| usbProtocolTask | 0 | 1 ms | 2 | USB 唯一写者；收命令→路由（自服务 FEED/STOP/模式切换，其余入队 Core1）；消费事件队列回显 | 不碰 Serial1/步进 GPIO |
| servoMotionTask | 1 | 20 ms | 4 | Serial1/FTServo 唯一拥有者；模式落定回执、ZERO/JOG/PAIR/MOVE/STOP/DIAG；每拍同步读反馈（多圈符号-幅值解码）→正运动学→有效性判定 | 不写 USB |
| stepperISR | 任意 | 2000 µs | — | 相序推进、计步、完成事件（FromISR 队列） | 不碰 USB/Serial1 |

- 同步原语：`cmdQueue`（Core0→Core1，含命令字+参数）、`eventQueue`（Core1→Core0 与 ISR→Core0）、共享状态结构体（模式、zeroed、参考计数、反馈缓存、目标集合）用 `portMUX`/临界区保护。`eventQueue` 深度 ≥ 8；满时丢最旧事件并计数（进 DIAG）。
- 模式切换：切 DEBUG 时 Core1 收到模式变更后完成在途操作（含一次 syncRead，最长约 2 ms）→ 停用总线 → 回 `EVT,MODE,DEBUG_READY`，Core0 收到后才开始透传（此前到达的字节不转发），避免两方在 Serial1 上撞车；退出 DEBUG 用转义行 `+++`（Core0 拦截、不转发）→ Core0 停透传并通知 Core1 → Core1 重新接管总线、Ping 四路 → 回 `EVT,MODE,STANDBY_READY`，恢复正常模式。
- 初始化顺序：引脚（步进四脚 OUTPUT LOW；PWMA/PWMB 拉高）→ Serial(USB CDC) → Serial1 → 定时器 → 建任务。

### P7 联调与验收

联调顺序（每步独立验证再进下一步）：

1. USB CDC 收发（无硬件）。
2. 步进空载点动：示波器/手转验证相序与 500 Hz、STOP 释放绕组。
3. 每路舵机 PING → 逐个 `TORQUE`+`JOG` 验证编号与方向（当前四路 `SERVO_CABLE_LENGTH_SIGN=-1`，正JOG计数增加且收绳；安装反向只修改对应配置，重烧并重新ZERO）。
4. `PAIR` 对边同步。
5. 装夹具走 INIT 五步 → `ZERO` → `MOVE` 小步（先 1 mm 级）验证平台运动、几何方向与四路定时同步到位。
6. 复验 P3.5 标定值（计数率曲线、速度寄存器同步精度、JOG 手感）；带载长行程 MOVE 实测耗时 vs 预算，偏紧则提高 `MOVE_MIN_TIME_FACTOR` 或带载复标 `CALIB_MAX_COUNTS_PER_S`。
7. `FEED` 摩擦轮方向/步数；`STOP`。
8. `DEBUG` 透传：主机直发舵机协议帧可读可写；验证 `EVT,MODE,DEBUG_READY` 握手、`+++` 转义退出、退出后 Ping 恢复。
9. 长时发送 DIAG，观察坐标、总线错误计数与反馈新鲜度。

## 5. 验收清单（需求追溯）— 状态：代码✓=已实现+native 验证；实机✓=检查点 B 实机通过；待=等待用户复测/P7

- [ ] 上电 STANDBY，无需预先建立参考即可 PING/JOG/PAIR/ZERO/FEED/DIAG（guide §1）— 代码✓；PING/DIAG/FEED 实机✓；JOG/PAIR/ZERO 修复版待复测
- [ ] MOVE 必须已 ZERO，未 ZERO 回 `ERR,MOVE,NOT_ZEROED`（guide §1）— 代码✓ 待实机
- [ ] 目标计数公式、边长72mm正方形活动范围及模型几何范围60.95445mm检查；多圈绝对最终目标（clampMultiTurn ±30719）+ 全行程速度寄存器同步（guide §4）— 代码✓ 待实机（MOVE 20 10可提交，MOVE 35 35应拒绝）
- [ ] 未 ZERO/反馈过期/绳长不相容 → DIAG 的 STAT 不输出有效坐标，JOG/PAIR/FEED 仍可用（guide §4）— 代码✓（JOG/PAIR 无新鲜反馈时回 ERR,*,NO_FEEDBACK）；STAT ? 实机✓
- [ ] INIT/START/DEBUG/STANDBY 四态命令切换；DEBUG 进出握手（DEBUG_READY / +++ 退出）且步进不动（guide §7）— 代码✓ 待实机（P7 第 8 步）
- [ ] INIT 五步流程可完整执行，ZERO 后参考计数正确（guide §5）— 代码✓ 待实机（检查点 C）
- [ ] 步进 500 steps/s 固定速度、开环计数、STOP 有效（guide §1）— 实机✓（FEED 50→EVT,FEED,DONE,pos=50）；500 Hz 示波器复核留 P7 第 2 步
- [ ] DIAG 集中输出 STAT、舵机、总线、步进和参考信息，并以 END 结束；动作事件即时（guide §1）— 代码✓，待实机验证分行接收
- [ ] Core0/Core1/ISR 职责隔离无越权调用（guide §3）— 代码✓（USB 仅 Core0、Serial1 仅 Core1、ISR 仅 GPIO+队列）
- [ ] 全部参数集中在 project_config.h，无魔法数字（guide §1）— 代码✓（含新增 JOG_TIMEOUT_FACTOR/MARGIN）
- [ ] native 单测全过（Python 金样容差 1e-4 mm）— 实机无关✓ 99/99（运动学 10 + 协议解析/活动范围 16 + device_math/整段配速 17 + MOVE辅助 39 + ZERO预设 6 + 后台Load保持 11）
- [ ] JOG/PAIR \|delta\|>2048 回 DELTA_TOO_LARGE；START 下 JOG/PAIR 回 ERR,MODE；MOVE 在途新 MOVE 回 ERR,BUSY、FEED 不受限，STOP 可打断 — 代码✓（native 覆盖 DELTA/权限）待实机
- [ ] MOVE 连续正式移动：仅终点 DONE、整段超时 TIMEOUT_2 停止、终点正解校验 ≤2 mm — 代码✓ 待实机（MOVE 20 10 复测）
- [ ] PAIR/JOG 堵转（load 连续超阈值）回 EVT,STALL 并中止 — 代码✓ 待实机（需安全触发）
- [ ] 丢包路冻结不写垃圾；反馈过期时 DIAG 的 STAT 输出 ? — 代码✓；总线错误计数可在 DIAG 观察，待实机
- [ ] 多圈模式语义：DIAG `BUS multi=15`；未全启用手动ZERO/MOVE 回 `NO_MULTITURN`、JOG 降级单圈；进出 DEBUG/断线恢复不丢参考无需重 ZERO；舵机掉电后核对预设计数坐标，不匹配时重 ZERO（圈数不保存）— 代码✓ 待实机（checkpoint_d 第 0/2/4/5 节）
- [ ] 上电预设：DIAG 的ZERO标志为1、REF与配置一致；手动ZERO覆盖后模式切换/总线重试不重载，ESP32重启后恢复配置预设；禁用/无效配置保持未ZERO — 代码及纯计算native测试覆盖，待实机

## 6. 风险与未决项

| # | 事项 | 影响 | 处置 |
|---|---|---|---|
| 1 | 舵机具体型号/接口板型号未记录 | API 选择 | 按 SMS_STS 类 + PING 实机确认；失败则查 IDchanger 旧工程线索 |
| 2 | 半双工接口板方向控制引脚 | 总线收发 | 联调第 3 步确认，SCSerial 方向引脚可配 |
| 3 | 四路绕线/安装方向改变 | 运动方向 | 当前SERVO_CABLE_LENGTH_SIGN四路均为-1；安装改变只改对应符号，重新烧录并ZERO；业务计算统一调用device_math |
| 4 | 带载速度受型号、供电和负载影响 | MOVE 速度与同步 | 当前按 0.0146 rpm/单位换算，MOVE 以全行程配速和超时安全网兜底；必要时实测回填 `CALIB_MAX_COUNTS_PER_S`；GOAL_TIME 已确认不支持（内存表"预留"） |
| 5 | SyncWritePos 同时间参数是否满足四路同步 | 平台绳张力 | 备选 RegWrite+Action |
| 6 | 转矩关时位置写入行为（假设被忽略） | INIT 流程 | 已按"JOG/PAIR 写前显式 setTorque(id,true)"处理；P7 第 3 步实机确认 |
| 7 | PWMA/PWMB 上电拉高（GPIO10/21） | 防止 TB6612 漂移 | P6 初始化即拉高 |
| 8 | P3.5 标定值为空载上限，带载实际更慢 | MOVE 时长预算偏紧 | 到位安全网兜底；P7 第 6 步带载复验，必要时提因子/带载复标 |
| 9 | 几何范围 60.95 mm ≠ 实测机械行程 | MOVE 越界 | 只按几何检查；联调实测行程后如需再收紧 |
| 10 | float 与 Python double 精度差 | 数值 | 单测容差 1e-4 mm 覆盖 |
| 11 | 反馈新鲜度/到位窗口阈值 | DIAG 的 STAT 有效性 | 配置头参数，联调第 9 步标定 |
| 12 | FTServo 未安装（.pio/libdeps 无 esp32s3 目录） | 编译 | P0 lib_deps 声明后首次 build 拉取 |
| 13 | 工作空间绳长跨度 ≈1.71 圈，超出单圈 | 多圈绝对位置 | 舵机多圈绝对位置模式（地址 9/11=0，init 自动启用+读回校验）+ JOG/PAIR 软限位 ±4096；掉电圈数不保存，预设不匹配时重 ZERO |
| 14 | GOAL_TIME 定时运行不支持（内存表标注"预留"） | MOVE 同步 | 已弃用；改用速度寄存器同步（syncWritePos 四路同包广播 + 全行程比例配速） |
| 15 | SERVO_MOVE_ACC=0 语义未确认（可能=EEPROM 默认加速度），定时模式启动猛拉 | 启动冲击拉绳 | P3.5 第 5 步验证 acc 对启动特性影响，必要时回填非零 |
| 16 | 堵转负载阈值依赖舵机负载基线 | EVT,STALL 误报/漏报 | P3.5 第 6 步记录空载基线；联调按实际收紧过程微调 SERVO_STALL_LOAD_PCT/TICKS |
