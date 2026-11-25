# RCM-endoholder 固件通信流程手册

> 更新日期：2026-11-25；四路计数增加=收绳、减少=放绳；MOVE连续到终点，张紧以停稳后的Load达标为准；按等待步骤报告TIMEOUT_1..4，超时预算整体放宽2倍。
> USB CDC：115200 8N1；舵机总线：1 Mbps 8N1。普通模式为文本行，DEBUG 为二进制透传。
> 本文是源码行为说明，示例数值用于解释格式，不代表实机验证记录。MOVE 的当前实现问题见第 15 节。
>
> 核对依据：[main.cpp](../src/main.cpp)、[protocol_core.cpp](../src/protocol_core.cpp)、[protocol.cpp](../src/protocol.cpp)、[servo_bus.cpp](../src/servo_bus.cpp)、[stepper.cpp](../src/stepper.cpp)、[project_config.h](../include/project_config.h)；改 ID 依据 FTServo 2.0.0 的 `examples/SMS_STS/ProgramEprom/ProgramEprom.ino`。

---

## 1. 通信基础

| 项 | 值 |
|---|---|
| 端口 | USB CDC（ARDUINO_USB_CDC_ON_BOOT=1），历史端口 COM16 |
| 波特率 | 115200 |
| 帧 | 行协议：CR（`\r`）或 LF（`\n`）结尾；行内空格分隔命令与参数 |
| 行长度 | 最多保留 63 字节；超出部分忽略，换行时仍解析已保留的前缀；不要发送超长行 |
| 回复 | 有单行、排队确认和后续多行结果，详见第 2 节；`OK` 不统一表示动作完成 |
| 事件 | 异步 `EVT,...` 行，可在任意时刻插入 |
| 编码 | 命令大小写不敏感；数字为十进制；中文 `NOTE`/帮助文本按 UTF-8 接收 |

回复示例：

```
> PING 1
OK,PING
OK,PING,1111
```

`OK,PING` 是入队确认；`OK,PING,1111` 是探测结果，左起对应配置数组的四个舵机（默认 ID1..ID4，1=有应答）。当前代码要求参数为 1..4，但执行时始终探测全部四路，忽略所填 id。

上位机应按命令和行前缀读取结果，不能只读第一行就发下一条。`EVT` 可穿插在回复之间；固件没有请求序号，建议一次只等待一条舵机命令的结果。`HELP` 不返回 `OK` 前缀。

无穿插事件且执行成功时，PING 共 2 行，ZERO 共 4 行（两个 `OK,ZERO`、`REF`、`NOTE`），DIAG 共 13 行（入队确认加 `DIAG` 至 `END` 的 12 行，新增 `HOLD`）。DIAG 逐个 USB 任务周期发送一行，主机仍应读取到 `END`，不能用固定总行数跳过异步事件。本文 `>` 表示主机输入，`←` 后文字和 `#` 行为说明，不属于要发送或实际接收的数据。

---

## 2. 命令总表

下表的“普通模式”指 STANDBY、INIT、START。DEBUG 期间不解析这些文本命令，须用 `+++` 加换行退出。

| 命令 | 参数 | 允许模式 | 回复和后续结果 |
|---|---|---|---|
| `HELP` | 无 | 普通模式 | 帮助文本，以 `HELP` 开头 |
| `PING <id>` | id 1..4 | 普通模式 | `OK,PING` → `OK,PING,<4bit>`；实际探测四路 |
| `DIAG` | 无 | 普通模式 | `OK,DIAG` → `DIAG`、`STAT`、舵机/总线/步进/参考信息 … `END` 多行 |
| `INIT` | 无 | 普通模式 | Core1 处理后 `OK,INIT`；取消舵机在途动作、尝试保持当前位置、关四路转矩、停止步进 |
| `START` | 无 | 普通模式 | Core1 处理后 `OK,START`；取消舵机在途动作、尝试保持当前位置、开四路转矩 |
| `DEBUG` | 无 | 普通模式 | `OK,DEBUG` + `EVT,MODE,DEBUG_READY`；停止步进、取消舵机在途动作并交出总线 |
| `STANDBY` | 无 | 普通模式 | `OK,STANDBY`；取消舵机在途动作并尝试保持当前位置，运行中的步进继续 |
| `JOG <id> <delta>` | id 1..4，\|delta\|≤2048 | STANDBY/INIT | `OK,JOG`；Core1 拒绝时可能再返回 `ERR,JOG,...`；无正常完成事件 |
| `PAIR <first> <delta>` | first=1 或 2，\|delta\|≤2048 | STANDBY/INIT | `OK,PAIR`；Core1 拒绝时可能再返回 `ERR,PAIR,...`；无正常完成事件 |
| `TORQUE <id\|all> <0\|1>` | 0=关，1=开 | INIT | `OK,TORQUE` 只确认入队，没有逐路执行结果 |
| `ZERO [x y]` | 默认 0 0；仅给 x 时 y=0 | STANDBY/INIT | 入队 `OK,ZERO` → 成功时再次 `OK,ZERO` + `REF` + `NOTE`，或 `ERR,ZERO,...` |
| `MOVE <x> <y>` | 平台坐标 mm | START（需已 ZERO） | `OK,MOVE,QUEUED` → `EVT,MOVE,DONE/TIMEOUT_1..4/OVERLOAD/CHECK_FAIL`；当前限制见第 15 节 |
| `FEED <steps>` | 带符号；0=按当前方向连续 | STANDBY/START | `OK,FEED`；有限步数完成发 `EVT,FEED,DONE,pos=n`，连续运行等待停止 |
| `STOP` | 无 | 普通模式 | Core0 停步进，命令入队后 `OK,STOP`，Core1 随后处理舵机保持 |

入队失败返回 `ERR,<CMD>,BUSY`，模式命令使用 `ERR,MODE,BUSY`。模式回执表示 Core1 已完成模式处理，不是每路舵机转矩写入成功的证明。模式命令和依赖该模式的动作建议等待回执后再发送。

---

## 3. 上电流程（POWER-ON）

```
[RST 后]
OK,ZERO,PRESET
RCM-ENDOHOLDER READY (STANDBY)
```

| 步骤 | 实例通信 |
|---|---|
| 1. 等横幅 | `RCM-ENDOHOLDER READY (STANDBY)` |
| 2. 探测舵机 | `PING 1` → `OK,PING` → `OK,PING,1111`（四路全通；某路断则对应位 0） |
| 3. 查完整反馈 | `DIAG` → 多行（包含 `STAT`，见下） |

横幅不表示四路舵机已初始化成功；用 PING 和 DIAG 核对总线。初始化未通过四路 PING 时，非 DEBUG 模式每约 2 s 会重试初始化。

当前上电自动从 [project_config.h](../include/project_config.h) 加载 ZERO 预设：

| 配置 | 当前值 | 含义 |
|---|---|---|
| `ZERO_PRESET_ENABLE` | `1` | 上电自动加载；改为 `0` 后需手动 ZERO |
| `ZERO_PRESET_COUNTS` | `{290, 816, 853, 3634}` | 按 `SERVO_IDS` 顺序的四路参考计数 |
| `ZERO_PRESET_X_MM` / `ZERO_PRESET_Y_MM` | `0.0f` / `0.0f` | 采集这组计数时的参考姿态；绳长由模型计算，当前四路约77.10 mm |

加载成功输出 `OK,ZERO,PRESET`，`DIAG` 中 `STAT` 的 ZERO 标志为 `1`，`REF` 为 `290,816,853,3634 len=77.10,77.10,77.10,77.10 mm`。自动加载只建立软件参考，不发送归位动作、不重置舵机计数、不切换模式或转矩；当前坐标仍由实时反馈计算，上电时平台不必处于参考姿态，但舵机计数必须仍与该参考使用同一坐标。配置计数超出±30719、参考姿态越界或模型无效时输出 `ERR,ZERO_PRESET,INVALID_CONFIG`，保留未 ZERO 状态；禁用时不输出预设加载消息。`OK,ZERO,PRESET` 仅表示配置加载成功，MOVE 仍要求 `START`、四路多圈模式可用及新鲜有效反馈。

手动 `ZERO [x y]` 会覆盖本次运行的参考，总线重试和模式切换不会重新加载预设。手动参考不写入 Flash；下次 ESP32 重启仍使用配置中的值。更新固定参考时，在正确姿态执行 ZERO，把实测 `REF` 的四个计数及该次 ZERO 的 x/y 回填以上配置，然后重新编译烧录；无需抄回经过两位小数舍入的 `len`。

**舵机掉电会丢失多圈圈数，固定预设不会恢复丢失的圈数。** 仅重启 ESP32、舵机持续有电且计数未重置时可以复用匹配的预设；舵机也掉电、修改位置偏置或改变绕绳安装后，应核对计数坐标，无法确认匹配时重新装夹并执行 ZERO、更新配置。

DIAG 输出实例（禁用/无效预设且未手动 ZERO，数值为示意；从 `DIAG` 读到 `END`，不要将入队确认当作整个回复）：

```text
> DIAG
OK,DIAG
DIAG
STAT,STANDBY,0,?,?,?,0,IDLE
S1,pos=0,load=0,volt=80,temp=31
S2,pos=0,load=0,volt=80,temp=31
S3,pos=0,load=0,volt=80,temp=31
S4,pos=0,load=0,volt=80,temp=31
BUS,errors=0,bad=0,stale=0,multi=15
STEP,pos=0,state=IDLE,drop=0
REF,0,0,0,0 len=0.00,0.00,0.00,0.00 mm
HOLD,state=OFF,min=30,target=50
DROPPED,evt=0
END
```

字段含义：`STAT` 行包含模式、ZERO 标志、平台坐标和进给位置/状态；坐标无效时为 `?`。`pos`=多圈绝对计数（有符号，±30719）；`load`=负载原始幅值（同步反馈将方向位去除并取绝对值，不是实测绳张力）；`volt`=电压(0.1V)；`temp`=温度(℃)；`BUS multi`=多圈模式掩码（15=四路全部启用，非 15 时 MOVE/ZERO 被拒）；`STEP drop`=步进事件丢弃数；`DROPPED evt`=舵机事件队列溢出丢最旧事件的累计数。

`errors`/`bad` 当前均在一次四路同步读取不完整时递增，重新初始化总线会清零。`stale=1` 表示连续 3 次同步读取不完整；正常运动周期为 20 ms，实际延迟还受总线超时和命令执行影响。电压/温度读取失败也会显示 0，需要结合错误计数判断。

`multi` 的 bit0..3 对应配置数组中的四路，例如 `multi=5` 为第 1、3 路；它在总线初始化时检测，不是每拍重新检测。修改舵机参数或重新接线后应重新初始化并核对。

---

## 4. INIT 五步装夹流程

```
> INIT
OK,INIT                   ← 模式处理完成，已尝试保持当前位置和关闭四路转矩
```

| 步骤 | 命令 | 实例通信 | 说明 |
|---|---|---|---|
| 1 装夹具 | — | — | 进入 INIT 后实际确认四路转矩已关，再手工装夹 |
| 2 松转矩 | `TORQUE all 0` | `OK,TORQUE` | 发送关闭转矩指令，实际检查四路是否松开 |
| 3 PAIR 收紧 | `PAIR 1 200` | `OK,PAIR` | 1/3 对边分别以当前计数收绳 200 counts；当前是两次单路写入，并非同包广播 |
| 4 JOG 微调 | `JOG 1 50` / `JOG 1 -30` | `OK,JOG` | 单路 ±delta，正=收绳、负=放绳 |
| 5 ZERO | `ZERO` | 两个 `OK,ZERO` + `REF` + `NOTE` | 记录参考姿态（多圈绝对计数快照） |

四路方向统一配置为 `SERVO_CABLE_LENGTH_SIGN={-1,-1,-1,-1}`，含义是“绳长增加时设备计数减少”。以下增量均相对当前位置，与当前位置为正数还是负数无关：

| 动作 | 当前四路设备计数变化 | 绳长变化 |
|---|---|---|
| MOVE 起步放绳 | 各 −30 counts | 各增加约0.41 mm |
| MOVE 张紧小步 | 未结束的路各 +20 counts | 各减少约0.28 mm |
| `JOG 1 50` | ID1 +50 counts | 收绳 |
| `JOG 1 -30` | ID1 −30 counts | 放绳 |
| `PAIR 1 50` / `PAIR 2 50` | 对应两路各 +50 counts | 两路均收绳 |
| MOVE 几何目标/DIAG 的 STAT 反馈 | 绳长增加对应计数减少；计数增加对应绳长减少 | 使用同一方向换算 |

方向配置仅在绳长与设备计数之间应用一次。DIAG的pos/speed保留设备坐标；DEBUG是协议字节透传，不转换方向，原始帧的位置bit15表示目标坐标为负，不能直接解释为收绳/放绳。独立FEED轴使用自己的步数与相序方向，不套用绳轮方向配置。更换绕线或单路安装方向后，只修改该路的 `SERVO_CABLE_LENGTH_SIGN`，然后重新建立ZERO参考。

JOG/PAIR 写入前会自动给涉及的舵机打开转矩。命令没有正常完成事件；等待运动结束，使用 DIAG 核对位置后再点动或 ZERO。参考姿态必须由夹具保证，ZERO 不会自动归位、拉紧绳索或测量实际姿态。

`ZERO` 和 `ZERO <x> <y>` 也可直接在 STANDBY 中执行，仍要求四路多圈模式可用且本次四路反馈完整。ZERO 只记录参考，不切换模式或改变转矩；执行前应等舵机停止，并确认平台处于所填写的参考姿态。成功后可发送 `START` 再提交 MOVE。

ZERO 实例：

```
> ZERO
OK,ZERO                 ← 命令入队
OK,ZERO                 ← 参考已建立
REF,1234,567,3890,2345 len=77.10,77.10,77.10,77.10 mm
NOTE: 确认夹具仍处于参考姿态（理绳可能碰动）
```

带坐标 ZERO（夹具已偏置时把当前姿态记成 (x,y)）：

```
> ZERO 20 10
OK,ZERO                 ← 命令入队
OK,ZERO                 ← 参考已建立
REF,1234,567,3890,2345 len=61.38,70.85,93.88,86.85 mm
NOTE: 确认夹具仍处于参考姿态（理绳可能碰动）
```

错误：`ERR,ZERO,NO_MULTITURN`（四路多圈未全启用）/ `ERR,ZERO,NO_FEEDBACK`（本次四路读取不完整）/ `ERR,ZERO,OUT_OF_GEOM`（几何外）/ `ERR,ZERO,PARSE`（格式错误）。执行阶段错误前已发送入队 `OK,ZERO`；格式/模式错误则直接回复 ERR。

JOG 细节：

```
> JOG 1 200
OK,JOG
> JOG 1 200          ← 上一 JOG 在途
ERR,JOG,BUSY
> JOG 1 3000
ERR,JOG,DELTA_TOO_LARGE   ← |delta| > 2048
> JOG 1 2048        ← 目标超出软限位时
OK,JOG              ← 入队
ERR,JOG,OUT_OF_RANGE
> JOG 1 200         ← 所需通道本次无新鲜反馈时
OK,JOG              ← 入队
ERR,JOG,NO_FEEDBACK
> JOG 5 100
ERR,JOG,PARSE        ← id 越界
```

PAIR 细节：`PAIR 2 100` → `OK,PAIR`（2/4 路）；`PAIR 3 100` → `ERR,PAIR,PARSE`（first 只允许 1 或 2）。软限位参考为最近一次 ZERO 的计数；未 ZERO 时为最近一次总线初始化成功采集的计数。超出窗口会拒绝目标，不会钳制后继续执行。

---

## 5. START 与 MOVE 流程

MOVE目标活动空间为以 `(0,0)` 为中心、边长 **72 mm**、两条对角线分别与X/Y轴重合的正方形。判定公式为 `|x|+|y| ≤ 72/√2 mm`（约50.911688 mm），边界允许；四个顶点约为 `(±50.911688,0)`、`(0,±50.911688)`。沿 `x=y` 方向，边界坐标约为 `(±25.455844,±25.455844)`。这些小数为近似值，发送靠近边界的坐标时避免向外舍入。

例如 `MOVE 25 25`、`MOVE -40 10` 在范围内；`MOVE 35 35`、`MOVE 51 0` 越界，立即返回 `ERR,MOVE,OUT_OF_RANGE,运动范围超限`，不会入队、起步放绳或打断现有后台补紧。参数在 [project_config.h](../include/project_config.h) 的 `MOVE_WORKSPACE_SIDE_MM`；解析端和Core1执行前使用同一判定，模型自身的几何可行性检查仍保留。

此范围限制MOVE请求的目标坐标；实际绳长插补路径、起步放绳和张紧偏移不构成严格的笛卡尔轨迹边界保证。ZERO标定、JOG/PAIR调试及DEBUG原始透传仍按各自规则运行。

先确认上电预设已加载且计数坐标匹配，或手动完成 INIT/ZERO，再进入 START。每条 MOVE 都执行“起步四路放绳→连续移动到终点→终点逐路张紧”，以下示例只演示提交和状态格式，实际效果需真机验证。

```text
> START
OK,START
> MOVE 20 10
OK,MOVE,QUEUED
```

MOVE 按以下顺序执行：

1. 重新读取四路位置，四路同包放绳30 counts（约0.41 mm）。放绳目标为 `当前位置 + SERVO_CABLE_LENGTH_SIGN[i]×30`，当前四路均为 `当前位置−30`；固定目标只下发一次，不受起始 Load 高低影响。四路进入目标±5 counts并停稳才继续，1000 ms内未完成则中止；不会因为Load低而省略起步放绳。
2. 以放绳后的实际位置为起点，向原请求坐标对应的几何目标连续移动；四路按全行程比例配速，并通过同一广播帧同时启动。动作过程中不作Load判断，也不在中间目标处人为停稳。只有最终目标四路到位停稳后，才检查静态Load：同一路连续3次有效反馈 Load≥120，发 `EVT,MOVE,OVERLOAD,id=<id>,load=<当拍值>` 并中止；仍有超限样本但尚未满3次时保持终点目标等待。正式移动基础超时为 `floor(T_ms×1.5)+500+100+40 ms`，再整体乘2（当前MOVE_TIMEOUT_MARGIN_MS=500）；即 `2×[floor(T_ms×1.5)+640] ms`，其中 `T_ms=max(50, floor(max|Δcount|×1000/2000×1.25))`。
3. 最终目标四路到位停稳后，以实际位置为累计收绳基准，每步20 counts（约0.28 mm）。张紧先检查四路实际停稳，再逐路判断Load，位置误差不会阻挡Load采样。某路静态 Load≥50时不再追加该路目标，允许仍未到目标，且保留已下发目标维持拉力，不改写为反馈位置。Load<50的路只有在当前目标误差≤10 counts时才追加下一小步；误差更大则保持原目标等待。其他路继续收紧后会重新检查所有路Load，不永久锁定曾经达标的路。每次追加目标重新计算1000 ms等待预算，并重新确认停稳。单路累计目标收绳上限350 counts；已进入最后目标窗口或多圈边界、仍Load不足时中止并报 `EVT,MOVE,CHECK_FAIL`，故障快照中 `last=TENSION_LIMIT`。
4. 四路停稳后的当前Load均≥50才结束张紧，再用实际计数反算平台坐标。正解成功且x、y各自与请求相差≤2 mm时发 `EVT,MOVE,DONE` 并启用START后台最低Load保持；否则发 `EVT,MOVE,CHECK_FAIL` 且不启用后台补紧。达到收绳上限不作为张紧成功。

**START 停稳后最低 Load 保持：** `LOAD_HOLD_ENABLE=1` 时，进入 START 或一次 MOVE 成功后开始监测；要求已建立ZERO、四路多圈模式及有效反馈。MOVE运行时暂停后台补紧，保留现有起步放绳/正式移动/终点张紧流程。四路低速并连续100 ms位置稳定后，同一路连续3次有效样本 `Load<LOAD_HOLD_MIN(30)` 才触发 `EVT,HOLD,STARTED`。30是补紧触发下限，并非硬件能始终保证的瞬时Load下限；运动过程不检查Load。

触发后各路按现有张紧规则恢复至 `MOVE_LOAD_TENSION(50)`：Load不足且目标误差≤10 counts时收绳20 counts；已达到50的路保留产生拉力的原目标。每次下发新目标重新确认停稳，四路当前Load都达到50后发 `EVT,HOLD,DONE`，继续监测。30～49之间不主动触发新一轮，避免阈值附近反复补紧。补紧可能微调平台实际位置，DIAG坐标仍由实际反馈计算；HOLD完成事件只表示Load恢复，不是一次新的MOVE位置验收。

补紧每小步超时1000 ms；同一路静态Load≥120连续3次触发过载。单路累计追加目标最多350 counts（约4.83 mm绳长），以进入START或成功MOVE后的实际位置为基准；每轮 `HOLD,DONE` 不重置累计预算。达到行程/多圈边界仍不足、超时或过载时，输出对应 `EVT,HOLD,...` 和 `HOLD_FAULT`、`HOLD_WAIT`、四路M1..M4快照，并尝试保持当前位置、关闭自动补紧。HOLD快照复用MOVE字段，`step_no`为本次启用以来累计下发的小步数，`seg=0/0`。失败后不会自动重试；检查后可重新发送START，或让一次新的MOVE成功完成以恢复监测。

`STOP` 或退出START会关闭后台补紧；再次START才重新启用。有效新MOVE可直接中断后台补紧，不因HOLD正在调整而返回MOVE BUSY；该MOVE成功后重新监测，失败则保持关闭。STANDBY、INIT和DEBUG不自动补紧，便于装夹和调零。

DIAG新增 `HOLD,state=MONITORING,min=30,target=50`：`OFF`=关闭/正在MOVE，`WAITING`=START后等待参考、模式及四路有效反馈，`MONITORING`=已启用并等待静态低载，`ADJUSTING`=正在补紧或等待小步停稳。可在 [project_config.h](../include/project_config.h) 修改 `LOAD_HOLD_ENABLE`、`LOAD_HOLD_MIN`、`LOAD_HOLD_LOW_TICKS`，恢复目标沿用 `MOVE_LOAD_TENSION`，必须大于最低触发值。

Load是舵机驱动输出PWM占空比的幅值，阈值120/50对应名义12%/5%输出指标，不是实际绳张力或扭矩读数。起步读取失败、完整30 counts放绳会超多圈边界时，发 `EVT,MOVE,CHECK_FAIL` 并拒绝执行。运动中缺少任一路本拍反馈时不推进阶段或累加张紧目标，但超时计时继续；舵机仍可能执行已下发目标。

放绳与正式移动：到位窗口均为±5 counts（约0.069 mm绳长），四路本拍反馈均有效、速度幅值≤50、移动标志（地址66）为0，并连续100 ms相对稳定窗口起始位置漂移≤2 counts，才判定停稳。张紧：同样要求四路有效反馈、速度幅值≤50、连续100 ms漂移≤2 counts，但不把位置到位和moving=0作为Load采样前提；低弹性绳受力后，目标未到可能使moving持续为1。Load达标时允许有位置残差，Load不足时只有误差≤10 counts才追加目标。

单帧低速或 `moving=0` 均不等于已经停稳。速度超限、位置漂移、反馈缺失、采样间隔超过40 ms或下发新目标都会重新确认稳定窗口；放绳和正式移动还会因超出到位窗口或moving非0而重新等待。张紧时仍不使用实际运动过程的Load作为完成依据。上述计数窗口是绳长容差，张紧后平台x/y仍各自检查≤2 mm。

过载只累计上述停稳条件成立后的样本；重新运动、反馈缺失、新目标或Load回落会清除相应连续计数。120/50阈值仍需按静态负载实机标定。MOVE动作中不由Load触发停止，未到位、未停稳或反馈异常由放宽后的超时退出；不能据此判断舵机已经没有机械负载。

超时会停止当前MOVE，按等待步骤发以下编号；这些编号区分流程步骤，不代表舵机ID。接近目标阶段静态过载仍发 `EVT,MOVE,OVERLOAD,id=<id>,load=<当拍值>`。两类中止都会在有可用反馈时尝试以当前位置覆盖旧目标，并输出故障快照。反馈不可用时无法保证保持成功，处理见第10节。

| 超时事件 | 对应等待步骤 | `step_no` | 当前预算 |
|---|---|---|---|
| `EVT,MOVE,TIMEOUT_1` | 起步放绳到位并停稳 | 1 | 1000 ms |
| `EVT,MOVE,TIMEOUT_2` | 正式移动到最终目标、停稳及静态Load确认 | 1，与`seg=1/1`一致 | `2×[floor(T_ms×1.5)+640] ms` |
| `EVT,MOVE,TIMEOUT_3` | 进入终点张紧后、首个收绳小步前的停稳等待 | 0 | 1000 ms |
| `EVT,MOVE,TIMEOUT_4` | 张紧小步等待实际停稳；或Load不足且位置误差>10 counts，无法继续追加 | 从1起计，每次下发新的小步加1 | 每小步1000 ms |

`MOVE_FAULT`附带 `step`（对应TIMEOUT后缀）、`step_no`、`wait_ms`（本步骤已等待时间）、`limit_ms`（本步骤超时预算）及`seg`（兼容字段：起步为0/0，正式移动和张紧为1/1）。真正触发超时的条件仍是本步骤时间超过预算；编号和诊断字段不改变动作目标、速度或等待阈值。

`MOVE_WAIT`解释最近一次推进检查卡在哪里：

| `last` | 最近阻止推进的条件 |
|---|---|
| `FEEDBACK` | 至少一路当拍反馈缺失，查看四路`fresh` |
| `POSITION` | 放绳/正式移动至少一路误差>5 counts；张紧则为停稳后仍Load<50且误差>10 counts，无法追加 |
| `MOVING` | 至少一路速度幅值>50；放绳/正式移动还会检查移动标志非0，张紧不依赖该标志 |
| `SETTLING` | 当前速度条件满足，但连续稳定100 ms尚未确认；位置漂移或采样间隔可能使其重新计时 |
| `LOAD_CONFIRM` | 最终移动目标已到位停稳，静态Load超限；正在等回落或连续3次有效超限确认 |
| `TENSION_LIMIT` | 张紧Load不足，当前小步已进入位置窗口但累计目标行程达350 counts或多圈边界；触发CHECK_FAIL |

`last`是超时前最近一次检查的结果；超时当拍四路数据另见M1..M4。`settled_ms`只统计最近有效样本已确认的连续静止时长，`need_ms`为要求的100 ms，不将无反馈的等待时间计为停稳。不能把这些字段直接解释为卡滞或张力测量。

TIMEOUT_1..4/OVERLOAD，以及张紧行程不足导致的CHECK_FAIL，都会输出停止前的故障快照。例如以下是起步放绳超过1秒、最近检查仍有第1路差6 counts的格式示例，不是实机日志：

```text
EVT,MOVE,TIMEOUT_1
MOVE_FAULT,phase=PRE_RELAXING,step=1,step_no=1,wait_ms=1020,limit_ms=1000,seg=0/0
MOVE_WAIT,last=POSITION,settled_ms=0,need_ms=100
M1,pos=976,goal=970,err=-6,load=0,fresh=1,speed=0,moving=0
M2,pos=970,goal=970,err=0,load=0,fresh=1,speed=0,moving=0
M3,pos=970,goal=970,err=0,load=0,fresh=1,speed=0,moving=0
M4,pos=970,goal=970,err=0,load=0,fresh=1,speed=0,moving=0
```

`phase`分别为起步放绳`PRE_RELAXING`、连续移动`APPROACHING`、终点张紧`TENSIONING`；`wait_ms`为当前放绳目标/最终移动目标/张紧小步已用时间；`seg`为兼容诊断字段，起步为0/0，正式移动和张紧为1/1。`err=goal-pos`，`fresh=1`表示故障当拍该路反馈有效；`speed`为带方向的当前速度寄存器值，`moving`为地址66的移动标志。这些数据通过事件队列保存，不受停止后位置/Load变化影响；后续DIAG不能替代故障快照。放绳/正式移动容差为±5 counts；张紧Load不足时追加目标的窗口为±10 counts，Load达标则不要求进入该窗口。

DIAG 中的 STAT 行格式：

```text
STAT,START,1,20.00,10.00,142.25,0,IDLE
```

该数值仅为格式示意：`mode` / `zeroed`（1=已 ZERO）/ `x,y` 平台坐标 / `z` 球面高度 / `feedPos` 独立进给轴累计步数 / `feedState`（RUN 或 IDLE）。坐标由舵机计数反算，不是独立位置传感器测量，也不能直接证明无绳伸长或打滑。正解使用2.0 mm绳长相容容差；未ZERO、反馈过期或绳长不相容时输出 `?,?,?`。

以下错误示例各自独立，默认已处于 START 且满足先于该项检查的条件：

```text
> MOVE 20 10         ← 未 ZERO
ERR,MOVE,NOT_ZEROED
> MOVE 35 35         ← 超出72mm正方形活动范围
ERR,MOVE,OUT_OF_RANGE,运动范围超限
> MOVE 80 0          ← 同样优先由活动范围检查拒绝
ERR,MOVE,OUT_OF_RANGE,运动范围超限
> MOVE 20 10         ← 上一 MOVE 在途
ERR,MOVE,BUSY
> MOVE 20 10         ← 四路多圈未全启用
ERR,MOVE,NO_MULTITURN
> MOVE 20 10         ← 无可用反馈
ERR,MOVE,NO_FEEDBACK
```

当前前置检查顺序为：模式 → 参数解析 → 正方形活动范围 → ZERO → 多圈模式 → 反馈 → 模型几何 → 在途忙 → 命令入队。NaN/Inf等非有限坐标也按运动范围超限拒绝。`OK,MOVE,QUEUED` 只表示通过提交检查并排队，后续仍需等待事件。Core1执行前再次检查活动范围，失败经事件队列回同一ERR错误；其他某些拒绝路径仍可能静默结束，见第15节。若后续修改模型使其几何空间小于活动范围，几何检查仍可能返回 `ERR,MOVE,OUT_OF_GEOM`。

---

## 6. FEED 进给轴流程

```
> FEED 50
OK,FEED
EVT,FEED,DONE,pos=50        ← 0.1s 后（500 steps/s）
> FEED -30
OK,FEED
EVT,FEED,DONE,pos=20
> FEED 0                    ← 沿上次方向连续运行，此例沿负向
OK,FEED
> STOP
OK,STOP
EVT,FEED,ABORTED,pos=7       ← 仅示意停止时累计计数
> INIT
OK,INIT
> FEED 100                  ← INIT 下禁用
ERR,FEED,MODE
> FEED abc
ERR,FEED,PARSE
```

FEED 与 MOVE 可并行（FEED 由 Core0/ISR 服务，不占舵机总线）。`FEED 0` 沿上次方向持续运行，上电默认正向；`FEED <非零步数>` 是相对新增步数，事件的 `pos` 是从本次上电开始的累计位置。

新的 FEED 会直接覆盖未完成进给的剩余步数/方向，不返回 BUSY，也不为被覆盖的进给发送 ABORTED。有限进给完成或 STOP 会释放绕组。无毫米换算、原点检测或软件行程限制；步数不是实测位移。

---

## 7. STOP 流程

```
> STOP
OK,STOP
```

Core0 先停止步进；若正在进给，会排入 `EVT,FEED,ABORTED,pos=<n>`。STOP 成功入队后立即回复 `OK,STOP`；Core1 随后取消舵机 MOVE/JOG/PAIR 监视、关闭后台Load补紧，并把当前反馈计数写为目标，保持转矩，不发舵机完成/中止事件。低载不会使后台补紧自行重启；需再次START或成功完成新MOVE。

`OK,STOP` 不代表舵机已完成保持写入。无可用反馈时跳过舵机位置写入；命令队列满时回 `ERR,STOP,BUSY`，此时步进已停，舵机 STOP 未入队。INIT 和 DEBUG 会停止进给；普通 STANDBY/START 切换不会停止运行中的进给。DEBUG 下文本 STOP 会被透传，须先退出透传。

---

## 8. DEBUG 透传流程

### 8.1 进入与原始帧收发

在普通模式以文本发送 `DEBUG` 加回车，等待两行：

```text
> DEBUG
OK,DEBUG
EVT,MODE,DEBUG_READY
```

Core1 先取消在途舵机动作、尝试写当前位置保持、停止步进并释放总线，Core0 收到就绪事件后接管透传。收到 `DEBUG_READY` 后再发送二进制帧，不能把 DEBUG 和数据帧一次连发。

USB 串口工具保持 **115200、8N1**；ESP32 的舵机侧仍为 **1 Mbps、8N1**。切换为 **HEX 发送、HEX 接收，关闭自动追加 CR/LF**。下表中的字节按 HEX 模式发送，不能作为字符串 `"FF FF ..."` 发送。DEBUG 期间没有应用层 `OK/ERR` 命令解析，舵机响应也以原始二进制返回。

指令帧：

```text
FF FF <ID> <LEN> <INST> <PARAM...> <SUM>
LEN = 参数字节数 + 2
SUM = ~(ID + LEN + INST + 所有参数字节) & 0xFF
```

`01`=PING，`02`=READ，`03`=WRITE。应答同样以 `FF FF` 开头，但 INST 位置是状态/错误字节，无错误为 `00`。

例如读取 ID1 当前位置（十进制地址 56、57，即 `38`、`39`）：

```text
发送：FF FF 01 04 02 38 02 BE
接收：FF FF 01 04 00 64 00 96
```

上面的接收帧仅假设位置为 100、错误字节为 0；`64 00` 是小端数据，多圈符号-幅值 bit15 为负号。

### 8.2 修改舵机 ID：以 ID1 → ID2 为例

FTServo 2.0.0 示例 `examples/SMS_STS/ProgramEprom/ProgramEprom.ino` 使用：

```cpp
sms_sts.unLockEprom(1);                // 旧 ID，向锁寄存器写 0
sms_sts.writeByte(1, SMS_STS_ID, 2);   // 旧 ID，向 ID 寄存器写新 ID
sms_sts.LockEprom(2);                  // 新 ID，向锁寄存器写 1
```

**只连接要修改的一个舵机，确认新 ID 不与其他舵机冲突。** 默认项目中 ID2 已有用途，下面操作适合单独配置舵机，不能把整机中的 ID1 直接改成已占用的 ID2。

进入 DEBUG 并按 8.1 切换 HEX 后，依次发送，每次检查应答；人工调试建议相隔约 100 ms：

| 步骤 | 发送 HEX | 说明 |
|---|---|---|
| 1. PING 旧 ID1 | `FF FF 01 02 01 FB` | 确认旧地址有应答 |
| 2. 解锁 ID1 | `FF FF 01 04 03 37 00 C0` | 锁寄存器十进制 55=`37`，写 `00` |
| 3. ID1 改为 ID2 | `FF FF 01 04 03 05 02 F0` | ID 寄存器十进制 5=`05`，写 `02` |
| 4. 锁定新 ID2 | `FF FF 02 04 03 37 01 BE` | ID 已改变，向新 ID 写锁值 `01` |
| 5. PING 新 ID2 | `FF FF 02 02 01 FA` | 正常无错误应答为 `FF FF 02 02 00 FB` |
| 6. 读回 ID 寄存器 | `FF FF 02 04 02 05 01 F1` | 期望 `FF FF 02 03 00 02 F8` |

写入应答是否返回受舵机响应配置影响；ID 写入后以新 ID 的 PING 和寄存器读回为准，不要只看改 ID 帧的应答判定。若写入后无响应，分别探测新旧地址，找到实际地址后重新锁定。需要确认持久保存时，给舵机重新上电后在 DEBUG 下再次 PING 新 ID。

修改成其他 ID 必须重新计算每帧校验字节。模板如下（字节均为十六进制；本项目实例为 SMS/STS，其他型号先核对寄存器表）：

```text
解锁：FF FF <旧ID> 04 03 37 00 <校验>
改ID：FF FF <旧ID> 04 03 05 <新ID> <校验>
加锁：FF FF <新ID> 04 03 37 01 <校验>
PING：FF FF <新ID> 02 01 <校验>
```

当前主固件没有 `SETID` 文本命令；`reference/IDchanger.cpp` 中的 `SETID <old_id> <new_id>` 属于独立参考程序，不会由 DEBUG 执行。正常模式的 `PING <id>` 也只能用 1..4 的参数格式，且实际探测四路；单独配置或任意 ID 验证应在 DEBUG 下发二进制 PING。

整机运行仍要求配置顺序与绳索对应：`SERVO_IDS[0..3]` 对应 `+x,+y,-x,-y`，默认 `{1,2,3,4}`。建议把各舵机配置成默认 ID 后再接回四路；若确需改变整机 ID 映射，更新 [project_config.h](../include/project_config.h) 的 `SERVO_IDS`，保持四个 ID 唯一并重新编译烧录。改 ID 后必须检查映射并重新建立 ZERO 参考。

JOG/TORQUE 的数字参数实际是 1..4 通道号，访问 `SERVO_IDS[参数-1]`；例如数组改成 `{5,2,3,4}` 后，仍发送 `JOG 1 100` 控制总线 ID5，`TORQUE 1 0` 关闭 ID5 转矩。PAIR 的 1/2 也表示数组中的对边通道组合。PING 的参数仍限 1..4 且忽略其值，始终探测整个数组；不能因修改数组就直接发送 `PING 5`。

### 8.3 退出 DEBUG

以 HEX 发送以下 **4 字节**（只带 CR）：

```text
2B 2B 2B 0D
```

也可以切回文本发送 `+++` 加回车。等待：

```text
OK,STANDBY
EVT,MODE,STANDBY_READY
```

再恢复文本模式发送 DIAG。退出会重新初始化总线、PING 配置的四路并检查多圈模式；该事件只表示恢复流程已处理，不保证四路在线。只接一个舵机或改错 ID 时须看 PING 掩码和 DIAG，不能把 READY 当作整机通过。

如果四路多圈模式仍可用，ZERO 参考保留；如果恢复时 `multi!=15`，参考会作废。如果 DEBUG 中改过机械映射、位置偏置或发生舵机掉电，即使参考标志仍为 1，也须重新 INIT/ZERO。

当前转义实现存在限制：`+++` 后遇 CR/LF 可退出，但后面若是其他字节，三个加号不会被完整补发。因此不要把“任意二进制透明传输”当作保证；含三个连续 `2B` 的数据需特别检查。`STOP`、`STANDBY` 等文本也不能用来退出透传。

---

## 9. 多圈模式与恢复流程

当前实现按 SMS/STS 多圈绝对位置语义工作：将最小角度限制字寄存器 9 和最大角度限制字寄存器 11 都设为 0，反馈/目标以 bit15 表示负号、其余位表示幅值；固件不再做软件解卷。是否支持及掉电行为必须按实际舵机型号/固件确认。

ESP32 重启会丢失本次手动 ZERO，并重新加载配置预设；预设禁用或无效时需手动 INIT/ZERO。舵机掉电可能丢多圈计数，固件不能可靠自动识别仅舵机掉电这一情况；即使预设加载成功，也必须确认计数坐标仍匹配，否则重新 INIT/ZERO。舵机一直有电、计数未重置的临时通信断线和丢包可保留当前参考恢复。

```
> DIAG
...
BUS,errors=0,bad=0,stale=0,multi=15    ← multi=15 四路均启用多圈模式
```

`multi≠15` 时，分别在 INIT 中 ZERO、在 START 且已 ZERO 时 MOVE，会得到如下执行错误（模式和 ZERO 的检查优先于多圈检查）：

```
> ZERO                  ← INIT 中
OK,ZERO                 ← 入队
ERR,ZERO,NO_MULTITURN
> MOVE 5 5              ← START 且已 ZERO
ERR,MOVE,NO_MULTITURN
```

可能原因：寄存器语义或舵机型号不匹配、EPROM 写入失败，或某路无应答。核对具体型号、接线、波特率和寄存器读回，不能仅凭该掩码判断型号。四路未全部启用时，JOG/PAIR 对目标统一使用单圈 `0..4095` 检查，越界返回 OUT_OF_RANGE，不会钳制目标后执行。若总线初始化本身未通过四路 PING，自动重试初始化也会影响单路调试，建议用 DEBUG。

运行中反馈过期（总线断线）：

```
> DIAG
...
STAT,START,1,?,?,?,0,IDLE     ← fbValid 失效，坐标输出 ?
> MOVE 5 5
ERR,MOVE,NO_FEEDBACK
```

恢复：检查接线和舵机供电是否保持 → 确认反馈恢复。运行中的 MOVE 不会因反馈过期自动暂停或刹停；先发送 STOP，再检查坐标和负载，确认圈数/参考未重置后才重新提交动作。若舵机掉电、重置、多圈配置改变或参考不再可靠，则重新 INIT/ZERO。

---

## 10. 堵转、超时与 STOP 的实际行为

```text
> JOG 1 200
OK,JOG
EVT,STALL,1
```

JOG/PAIR 监视尚未到位的通道，负载幅值达到 `floor(80×1023/100)=818` 且连续 3 个监视周期超阈值时发 STALL。PAIR 任一路超载即可触发，事件中的 ID 是该对首路 ID，不一定是实际堵转通道。堵转阈值来自当前配置，仍需实测标定。

**当前 STALL 和 JOG/PAIR 超时只清除软件监视标志，不会自动发送保持位置或关闭转矩。** 舵机仍可能追踪原目标；STALL 后应发送 STOP 并确认反馈。JOG/PAIR 超时不发送事件，预算为 `floor(|delta|×1000/2000)×2+1000 ms`。

MOVE超过当前阶段/正式移动的超时预算（见第5节），或最终目标到位停稳后同一路连续3次有效反馈Load≥120时，中止流程，分别发 `EVT,MOVE,TIMEOUT_<n>`（n=1..4）或 `EVT,MOVE,OVERLOAD,id=<id>,load=<当拍值>`，并输出故障快照、尝试把四路当前位置写为保持目标；反馈不可用时跳过保持写入。MOVE动作中不作Load判断，也不运行反复松绳的恢复循环。JOG/PAIR的STALL和超时行为未改变；不能把TIMEOUT、OVERLOAD、STALL或BUSY消失当作机械已停止的确认。

---

## 11. 完整会话示例（初始化、独立进给和 DEBUG）

以下假设四路在线、计数和绳长相容。每次 JOG/PAIR 后实际等待运动完成并用 DIAG 检查，再发下一条；`#` 注释不发送。MOVE 提交及其限制见第 5、15 节。

```text
RCM-ENDOHOLDER READY (STANDBY)
> PING 1
OK,PING
OK,PING,1111
> DIAG
...
STAT,STANDBY,0,?,?,?,0,IDLE
> INIT
OK,INIT
> TORQUE all 0
OK,TORQUE
> PAIR 1 200
OK,PAIR
# 等待并检查位置后，继续单路调整
> JOG 1 50
OK,JOG
# 等待完成，确认夹具姿态后记录参考
> ZERO
OK,ZERO
OK,ZERO
REF,1234,567,3890,2345 len=77.10,77.10,77.10,77.10 mm
NOTE: 确认夹具仍处于参考姿态（理绳可能碰动）
> START
OK,START
> FEED 50
OK,FEED
EVT,FEED,DONE,pos=50
> STOP
OK,STOP
> STANDBY
OK,STANDBY
> DEBUG
OK,DEBUG
EVT,MODE,DEBUG_READY
# HEX 发送 FF FF 01 02 01 FB，正常收到 FF FF 01 02 00 FC
# HEX 发送 2B 2B 2B 0D 退出
OK,STANDBY
EVT,MODE,STANDBY_READY
# 切回文本，待反馈刷新后查询
> DIAG
...
STAT,STANDBY,1,0.00,0.00,144.00,50,IDLE
```

---

## 12. 模式权限矩阵

| 命令 | STANDBY | INIT | START | DEBUG |
|---|---|---|---|---|
| HELP/PING/DIAG/STOP | ✓ | ✓ | ✓ | —（透传） |
| JOG/PAIR | ✓ | ✓ | `ERR,*,MODE` | — |
| TORQUE | `ERR,TORQUE,MODE` | ✓ | `ERR,TORQUE,MODE` | — |
| ZERO | ✓ | ✓ | `ERR,ZERO,MODE` | — |
| MOVE | `ERR,MOVE,MODE` | `ERR,MOVE,MODE` | ✓（需 ZERO） | — |
| FEED | ✓ | `ERR,FEED,MODE` | ✓ | —（步进禁用） |
| 模式切换 | ✓ | ✓ | ✓ | `+++` 退出 |

在途互斥：MOVE 在途 → 新 MOVE `ERR,MOVE,BUSY`；JOG/PAIR 在途 → 新 JOG/PAIR `ERR,*,BUSY`；FEED 与 MOVE 独立。FEED 不检查在途忙，会覆盖原进给。STOP 的舵机处理依赖成功入队和可用反馈；DEBUG 下先用 `+++` 退出。

模式切换会取消舵机 MOVE/JOG/PAIR 监视；INIT/DEBUG 同时停进给，STANDBY/START 不会停止运行中的进给。

---

## 13. 事件总表

| 事件 | 触发 |
|---|---|
| `EVT,MOVE,DONE` | 终点张紧结束，正解成功且x、y各自与请求相差≤2 mm |
| `EVT,MOVE,TIMEOUT_1` | 起步放绳到位/停稳等待超过1000 ms |
| `EVT,MOVE,TIMEOUT_2` | 正式移动到最终目标、停稳/静态Load确认超过动态预算 |
| `EVT,MOVE,TIMEOUT_3` | 进入张紧后的初始停稳等待超过1000 ms |
| `EVT,MOVE,TIMEOUT_4` | 当前张紧小步无法停稳，或Load不足且位置误差>10 counts，等待超过1000 ms；`step_no`标明小步序号 |
| `EVT,MOVE,CHECK_FAIL` | 起步读取失败/无法完整放绳；张紧行程到上限仍Load不足（附last=TENSION_LIMIT快照）；或张紧后正解失败、x/y任一请求误差>2 mm |
| `EVT,MOVE,OVERLOAD,id=<id>,load=<n>` | 最终目标到位停稳后，同一路连续3次有效反馈Load≥120；随后输出故障快照，中止并尝试保持当前位置 |
| `EVT,HOLD,STARTED` | START后台确认同一路静态Load连续3次低于30，开始补紧 |
| `EVT,HOLD,DONE` | 后台补紧后四路静态Load均≥50，继续监测 |
| `EVT,HOLD,TIMEOUT` | 后台当前小步等待超过1000 ms；关闭自动补紧并输出故障快照 |
| `EVT,HOLD,LIMIT,mask=<n>` | 累计行程/多圈边界不足；mask的bit0..3对应配置中的四路；关闭并输出快照 |
| `EVT,HOLD,OVERLOAD,id=<id>,load=<n>` | 后台静态Load≥120连续3次；关闭并输出快照 |
| `EVT,FEED,DONE,pos=<n>` | 进给完成 |
| `EVT,FEED,ABORTED,pos=<n>` | 运行中的进给被 STOP 或进入 INIT/DEBUG 打断 |
| `EVT,STALL,<id>` | JOG/PAIR 连续超负载，清除监视；PAIR 报首路 |
| `EVT,MODE,DEBUG_READY` | 透传就绪 |
| `EVT,MODE,STANDBY_READY` | 总线重新初始化流程已执行；还需 PING/DIAG 确认四路在线 |

TIMEOUT_1..4都会中止MOVE并尝试保持当前位置，随后输出MOVE_FAULT、MOVE_WAIT及四路M1..M4；字段解释见第5节。上位机如原先按完整字符串匹配 `EVT,MOVE,TIMEOUT`，需改为识别 `EVT,MOVE,TIMEOUT_` 前缀。

---

JOG/PAIR 正常完成、其监视超时、舵机 STOP 和普通模式切换中断动作都没有独立动作完成/中止事件。PING/ZERO/DIAG 的内部结果事件被 Core0 格式化为第 2 节列出的回复，不会以内部枚举名输出。

## 14. 边界与限制

| 项 | 值 |
|---|---|
| JOG/PAIR \|delta\| | ≤ 2048 counts（≈28.3mm 绳长） |
| 四路方向 | `SERVO_CABLE_LENGTH_SIGN={-1,-1,-1,-1}`；计数增加收绳、减少放绳；JOG/PAIR正值收绳 |
| MOVE 目标活动范围 | 原点为中心的正方形，边长72 mm、对角线沿X/Y轴；`abs(x)+abs(y) ≤ 72/√2 mm`，边界允许，越界ERR,MOVE,OUT_OF_RANGE,运动范围超限 |
| 模型几何范围 | rho ≤ 60.95mm，theta ≤ 25.04°；MOVE同时受较小的正方形活动范围约束 |
| MOVE 正式移动 | 起步放绳实际到位后一次性下发最终目标；四路按全行程比例配速，只有终点检查到位窗口±5 counts（约0.069 mm绳长） |
| MOVE 起步放绳 | 四路各30 counts，约0.41 mm；固定目标只下发一次；1000 ms内进入±5 counts并停稳 |
| MOVE 终点张紧 | 每步20 counts，停稳后Load≥50则保留原目标；Load不足且误差≤10 counts才追加；累计目标350 counts或多圈边界仍未达标时CHECK_FAIL，每个新小步超时1000 ms |
| MOVE Load判定 | 动作中不判断；四路有效反馈、速度幅值≤50且连续100 ms漂移≤2 counts。正式移动另要求位置到位及moving=0，张紧无需位置到位或moving=0即可检查Load |
| START后台Load保持 | 停稳后同一路连续3次低于30则补到四路50；每小步20 counts/1000 ms，单路累计350 counts；STOP/退出START/失败关闭 |
| JOG 速度 | 请求 2000 counts/s ≈ 29.3rpm；当前相位 0x7D（0.0146rpm/单位）对应速度寄存器 2007，实际速度受负载及出厂限制影响 |
| MOVE 时长预算 | `T_ms=max(50, floor(max计数位移×1000/2000×1.25))`；四路按全行程比例配速，再按 0.0146rpm/单位换算，寄存器上限2007 |
| MOVE 超时 | 起步放绳、张紧初始停稳等待及每个新张紧小步各计1000 ms；正式移动为 `2×[floor(T_ms×1.5)+640] ms`；正式移动中不因中间停稳重新计时，反馈丢失也不会延长截止时间 |
| 多圈范围 | ±30719 counts（±7.5 圈）；本项目工作空间 ≈1.71 圈 |
| 软限位 | JOG/PAIR 相对 ZERO（未 ZERO 时相对最近初始化快照）±4096 counts；MOVE 未复用此软限位 |
| 断电/重启 | ESP32 重启加载配置预设，手动 ZERO 不持久保存；舵机掉电可能重置多圈计数，预设不匹配时重新 INIT→ZERO |
| z 语义 | 球面高度派生量，≠ 进给轴位置（看 feedPos） |
| acc 寄存器 | 0（当前配置显式写入，启动特性待实测） |

---

## 15. 当前实现问题与联调注意事项

以下按当前源码记录；第5节为本次MOVE流程变更后的行为：

1. **MOVE 连续移动：** 起步放绳后一次性广播最终四路目标，四路按全行程比例配速；中间没有人为停稳点，不保证严格的笛卡尔直线或完全同时到达。
2. **终点安全检查：** 只有最终目标停稳后才执行静态Load确认和逐路张紧；运动期间不以Load触发停止，终点仍受位置、反馈、停稳和超时保护。
3. **排队确认和执行成功分离。** PING、ZERO、DIAG 都先回入队 OK，再回结果；JOG/PAIR 可能先 OK 后 ERR。MOVE 在 Core1 的重复校验、超出多圈目标范围等路径可能静默拒绝；BUSY 检查在 Core0，不能据此保证不等待回执而密集连发动作。
4. **反馈不可用时无法确认保持成功。** MOVE任一路本拍反馈缺失时不推进，TIMEOUT/静态过载时尝试写当前位置保持；连续读取失败时可能跳过保持。JOG/PAIR的超时/STALL仍主要取消监视。出现异常时发送STOP，并核对反馈和实际机械状态。
5. **DEBUG 不是对所有字节序列完全透明。** 三个连续 `2B` 会进入退出候选状态，后续非换行时也未完整补发。调试修改 ID 的本手册示例不含该字节序列。
6. **改 ID 会影响总线映射。** 原始改 ID 只修改舵机，不更新固件数组或 ZERO 参考。重新接回整机后确认四个 ID 唯一、绳序一致并重做 INIT/ZERO。只接单舵机退出 DEBUG 时四路初始化可能失败，此时 READY 不表示整机可运动。

主机脚本 [host_check.py](../scripts/host_check.py) 目前也有不匹配之处：`ping` 分支发的是不带参数的 `PING`，且没有处理入队确认；`zero` 分支没有处理两个 `OK,ZERO`；`check` 会实际点动、进给并提交 MOVE。脚本 `raw` 始终将文本编码并追加 CRLF，不能直接发送 HEX 二进制帧。联调优先按本文手工操作，不要把该脚本的结果当成协议正确性的证明。
