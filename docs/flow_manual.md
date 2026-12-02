# RCM-endoholder 固件通信流程手册

> 更新日期：2026-11-30；MOVE三参数联合控制XY/yaw，START完整张紧至50后建立yaw=0；四路计数增加=收绳、减少=放绳。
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
| 行长度 | 最多63字节；超长行整行丢弃，换行时报 `ERR,LINE_TOO_LONG`，不执行截断前缀 |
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

无穿插事件且执行成功时，PING共2行，ZERO共4行（两个 `OK,ZERO`、`REF`、`NOTE`），DIAG共14行（入队确认加 `DIAG` 至 `END` 的13行，含 `HOLD` 和 `YAW`）。DIAG逐个USB任务周期发送一行，主机仍应读取到 `END`，不能用固定总行数跳过异步事件。本文 `>` 表示主机输入，`←` 后文字和 `#` 行为说明，不属于要发送或实际接收的数据。

---

## 2. 命令总表

下表的“普通模式”指 STANDBY、INIT、START。DEBUG 期间不解析这些文本命令，须用 `+++` 加换行退出。

| 命令 | 参数 | 允许模式 | 回复和后续结果 |
|---|---|---|---|
| `HELP` | 无 | 普通模式 | 帮助文本，以 `HELP` 开头 |
| `PING <id>` | id 1..4 | 普通模式 | `OK,PING` → `OK,PING,<4bit>`；实际探测四路 |
| `DIAG` | 无 | 普通模式 | `OK,DIAG` → `DIAG`、`STAT`、舵机/总线/步进/参考信息 … `END` 多行 |
| `INIT` | 无 | 普通模式 | Core1 处理后 `OK,INIT`；取消舵机在途动作、尝试保持当前位置、关四路转矩、停止步进 |
| `START` | 无 | 普通模式 | 完整张紧至静态Load≥50、联合估计有效并建立yaw=0后才 `OK,START`；失败 `ERR,START,...`；在途动作返回BUSY |
| `DEBUG` | 无 | 普通模式 | `OK,DEBUG` + `EVT,MODE,DEBUG_READY`；停止步进、取消舵机在途动作并交出总线 |
| `STANDBY` | 无 | 普通模式 | `OK,STANDBY`；取消舵机在途动作并尝试保持当前位置，运行中的步进继续 |
| `JOG <id> <delta>` | id 1..4，\|delta\|≤2048 | STANDBY/INIT | `OK,JOG`；Core1 拒绝时可能再返回 `ERR,JOG,...`；无正常完成事件 |
| `PAIR <first> <delta>` | first=1 或 2，\|delta\|≤2048 | STANDBY/INIT | `OK,PAIR`；Core1 拒绝时可能再返回 `ERR,PAIR,...`；无正常完成事件 |
| `TORQUE <id\|all> <0\|1>` | 0=关，1=开 | INIT | `OK,TORQUE` 只确认入队，没有逐路执行结果 |
| `ZERO [x y]` | 默认 0 0；仅给 x 时 y=0 | STANDBY/INIT | 入队 `OK,ZERO` → 成功时再次 `OK,ZERO` + `REF` + `NOTE`，或 `ERR,ZERO,...` |
| `MOVE <x> <y> <yaw>` | x/y为mm，yaw为deg；三参数必填 | START（初始张紧完成且yaw就绪） | `OK,MOVE,QUEUED` → 完成/拒绝/故障事件，见第5、13节 |
| `FEED <steps>` | 带符号；0=按当前方向连续 | STANDBY/START | `OK,FEED`；有限步数完成发 `EVT,FEED,DONE,pos=n`，连续运行等待停止 |
| `STOP` | 无 | 普通模式 | Core0 停步进，命令入队后 `OK,STOP`，Core1 随后处理舵机保持 |

入队失败返回 `ERR,<CMD>,BUSY`，模式命令使用 `ERR,MODE,BUSY`。INIT/STANDBY/DEBUG回执表示Core1已完成模式处理，不是每路转矩写入成功的证明；START成功回执另要求张紧和建零完成。模式命令和依赖该模式的动作必须等待回执后再发送。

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
| `ZERO_PRESET_COUNTS` | `{2190, 2105, 2820, 2072}` | 按 `SERVO_IDS` 顺序的四路参考计数 |
| `ZERO_PRESET_X_MM` / `ZERO_PRESET_Y_MM` | `0.0f` / `0.0f` | 采集这组计数时的参考姿态；绳长由模型计算，当前四路约53.33 mm |

加载成功输出 `OK,ZERO,PRESET`，`DIAG` 中 `STAT` 的 ZERO 标志为 `1`，`REF` 为 `2190,2105,2820,2072 len=53.33,53.33,53.33,53.33 mm`。自动加载只建立软件参考，不发送归位动作、不重置舵机计数、不切换模式或转矩；当前坐标仍由实时反馈计算，上电时平台不必处于参考姿态，但舵机计数必须仍与该参考使用同一坐标。配置计数超出±30719、参考姿态越界或模型无效时输出 `ERR,ZERO_PRESET,INVALID_CONFIG`，保留未 ZERO 状态；禁用时不输出预设加载消息。`OK,ZERO,PRESET` 仅表示配置加载成功，yaw尚未就绪；MOVE仍要求START完整张紧成功、四路多圈模式可用及新鲜有效反馈。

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
BUS,errors=0,stale=0,multi=15
STEP,pos=0,state=IDLE,drop=0
REF,0,0,0,0 len=0.00,0.00,0.00,0.00 mm
HOLD,state=OFF,min=30,target=50
YAW,ready=0,valid=0,deg=?,target=?
DROPPED,evt=0
END
```

字段含义：`STAT` 行包含模式、ZERO 标志、平台坐标和进给位置/状态；坐标无效时为 `?`。`pos`=多圈绝对计数（有符号，±30719）；`load`=负载原始幅值（同步反馈将方向位去除并取绝对值，不是实测绳张力）；`volt`=电压(0.1V)；`temp`=温度(℃)；`BUS multi`=多圈模式掩码（15=四路全部启用，非15时START/MOVE/ZERO被拒）；`STEP drop`=步进事件丢弃数；`DROPPED evt`=舵机事件队列溢出丢最旧事件的累计数。

`errors` 在一次四路同步读取不完整时递增，重新初始化总线会清零。原先同值重复的 `bad` 字段已删除。`stale=1` 表示连续 3 次同步读取不完整；正常运动周期为 20 ms，实际延迟还受总线超时和命令执行影响。电压/温度读取失败也会显示 0，需要结合错误计数判断。

`multi` 的 bit0..3 对应配置数组中的四路，例如 `multi=5` 为第 1、3 路；它在总线初始化时检测；掩码未满时每约2 s补检，最多5次，不是每拍检测。修改舵机参数或重新接线后应重新初始化并核对。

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

`ZERO` 和 `ZERO <x> <y>` 也可直接在 STANDBY 中执行，仍要求四路多圈模式可用且本次四路反馈完整。ZERO 只记录参考，不切换模式或改变转矩；执行前应等舵机停止，并确认平台处于所填写的参考姿态。成功ZERO作废旧yaw就绪状态；再发送START并等完整张紧成功的OK,START，才能提交三参数MOVE。

ZERO 实例：

```
> ZERO
OK,ZERO                 ← 命令入队
OK,ZERO                 ← 参考已建立
REF,1234,567,3890,2345 len=53.33,53.33,53.33,53.33 mm
NOTE: 确认夹具仍处于参考姿态（理绳可能碰动）
```

带坐标 ZERO（夹具已偏置时把当前姿态记成 (x,y)）：

```
> ZERO 20 10
OK,ZERO                 ← 命令入队
OK,ZERO                 ← 参考已建立
REF,1234,567,3890,2345 len=37.15,48.69,74.26,66.62 mm
NOTE: 确认夹具仍处于参考姿态（理绳可能碰动）
```

错误：`ERR,ZERO,INVALID_GEOMETRY`（模型参数无效，保留原参考）/ `ERR,ZERO,NO_MULTITURN`（四路多圈未全启用）/ `ERR,ZERO,NO_FEEDBACK`（本次四路读取不完整）/ `ERR,ZERO,OUT_OF_GEOM`（几何外）/ `ERR,ZERO,PARSE`（格式错误）。执行阶段错误前已发送入队 `OK,ZERO`；格式/模式错误则直接回复 ERR。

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

### 5.1 三参数目标与 START 建零

`MOVE <x_mm> <y_mm> <yaw_deg>` 三参数必填；旧 `MOVE x y`、缺参或多参返回 `ERR,MOVE,PARSE`。yaw绕倾斜后原杆自身轴线，正方向为1/3收绳、2/4放绳。它是相对最近一次成功START的连续绝对角度，范围含−270°及+270°，不取模、不走最短角；从−270°到+270°为完整+540°。重复同一绝对目标不会累计旋转。模型细节见 [XY + yaw 控制约定](xy_yaw_control.md)。

XY仍使用边长 **85 mm**、对角线沿X/Y轴的正方形：`abs(x)+abs(y) <= 85/sqrt(2)`，半对角线约60.104076 mm，边界允许。例如 `MOVE 25 25 0`、`MOVE -40 10 30`、`MOVE 51 0 0` 在XY范围内；`MOVE 35 35 0`、`MOVE 61 0 0` 返回 `ERR,MOVE,OUT_OF_RANGE,运动范围超限`。yaw越界或非有限值报 `ERR,MOVE,YAW_RANGE`。组合目标还须通过机构模型和四路±30719多圈范围检查。

START要求已有ZERO、四路多圈模式可用、一次完整新鲜反馈且无MOVE/JOG/START在途。开转矩后直接完整张紧至四路静态Load≥50；初始Load为40也补至50，不等待跌到30。四路已经达标也须确认停稳和联合模型估计有效。然后保存本轮yaw原点、公共yaw及目标yaw置0，保留带张力目标并启用后台保持，最后才回复：

```text
> START
# 完整张紧、停稳且模型估计有效后才收到成功回执
OK,START
> MOVE 20 10 30
OK,MOVE,QUEUED
EVT,MOVE,DONE
```

准备中MOVE报 `ERR,MOVE,NOT_READY`；若模式处理尚未到START，可能先报MODE。START在途再START报 `ERR,START,BUSY`。其他失败原因为 `INVALID_GEOMETRY`（模型参数无效，张紧前拒绝）、`NOT_ZEROED`、`NO_MULTITURN`、`NO_FEEDBACK`、`WRITE_FAIL`、`TIMEOUT`、`OVERLOAD`、`CHECK_FAIL`、`FK_FAIL`；STOP/模式退出取消准备报 `ERR,START,ABORTED`，不会再输出成功OK,START。START总预算30 s，各张紧步骤仍有1000 ms预算。

MOVE终点张紧、后台HOLD和已就绪后的STOP保留yaw原点及目标，不把停止位置改为0。空闲再次START重新张紧并建立新0°；成功ZERO、INIT、STANDBY、DEBUG作废yaw就绪状态。START建零不覆盖XY ZERO、不清零舵机计数。INIT/ZERO参数形式不变。

### 5.2 MOVE 阶段与验收

当前到位、停稳与运动学验收容差统一放宽为此前的2倍，配置均在 `include/project_config.h`：

| 判定 | 原值 | 当前值 | 参数 |
|---|---|---|---|
| 联合正解每路绳长残差 | 2 mm | 4 mm | `YAW_FK_RESIDUAL_MM` |
| MOVE/HOLD 的 x/y 各轴目标误差 | 2 mm | 4 mm | `FWD_KIN_TOL_MM` |
| MOVE/HOLD 的 yaw 目标误差 | 2° | 4° | `YAW_DONE_TOL_DEG` |
| JOG/PAIR 到位计数误差 | 2 counts | 4 counts | `JOG_DONE_TOL_COUNTS` |
| 正式移动到位计数误差 | 10 counts | 20 counts | `MOVE_APPROACH_TOL_COUNTS` |
| 起步放绳到位计数误差 | 5 counts | 10 counts | `MOVE_RELAX_TOL_COUNTS` |
| 低载时追加张紧小步的计数误差 | 10 counts | 20 counts | `MOVE_TENSION_TOL_COUNTS` |
| 停稳窗口内相对锚点的位置漂移 | 2 counts | 4 counts | `MOVE_STILL_TOL_COUNTS` |
| 停稳允许的速度反馈幅值 | 50 | 100 | `MOVE_STILL_SPEED_REG` |

这些值为允许的绝对误差，包含边界；增大后降低了验收精度要求。START 使用相同的 FK 和张紧停稳容限。仍需100 ms静稳、新鲜反馈和Load达标；张紧目标沿用当前配置50。活动空间、多圈/软限位、自动纠正范围（XY 12 mm、yaw 30°）、过载、通信看门狗和各阶段超时均保持原值。数值求解的收敛与雅可比退化检查仍启用，放宽残差阈值不能保证所有FK_FAIL消失。

1. 读取四路位置，各放绳30 counts（约0.41 mm），当前计数各减30。固定目标仅下发一次，不因Load低跳过。四路到目标±10 counts且停稳后继续，本步预算1000 ms。
2. 一次广播完整XY+yaw终点，四路共享时长按距离配速，中间不人为停稳。`T_ms=max(50, floor(max|Δcount|×1000/2000×1.25), ceil(|Δyaw_deg|×1000/30))`。相位0x7D使用0.0146 rpm/速度单位，yaw规划上限默认30°/s。动作中不判断瞬时Load；四路到终点±20 counts并停稳后检查静态Load，同一路≥200连续3次才报OVERLOAD，未满3次时保持等待。
3. 在当前带张力目标上逐路张紧，每步20 counts。Load≥50的路保留原目标，不写回反馈位置卸载；Load<50且当前目标误差≤20 counts才追加。每步重新确认100 ms静稳和1000 ms等待预算。每轮单路累计最多350 counts，达到上限/多圈边界仍不足报CHECK_FAIL，快照 `last=TENSION_LIMIT`。张紧也使用200的静态硬过载检查。
4. 四路停稳且Load≥50后联合验收：模型每路残差≤4 mm，x/y各目标误差≤4 mm且yaw误差≤4°才发DONE。正解失败报FK_FAIL；位姿超差时将目标与实际位姿的模型绳长差叠加到带张力目标，最多2次纠正，每次再张紧并验收。纠正须XY欧氏偏差≤12 mm、yaw偏差≤30°且计数合法；不可纠正或次数用尽报LANDING_FAIL。纠正保留预紧误差，不要求加载目标误差回到20 counts以内；停稳100 ms后复核Load，最终按XY/yaw验收。MOVE还有240 s总预算。

yaw/XY是简化模型结合编码器的估计，没有真实角度传感器；需用杆上角度标记核对。流程控制终点，不保证中途任务空间直线或严格机械边界。起步松绳阶段不报告有效位姿。

停稳要求四路新鲜反馈、速度幅值≤100、100 ms内相对锚点漂移≤4 counts。原始放绳/正式移动还要求moving=0；张紧及带预紧纠正允许受力时moving=1。短时丢包暂停累计，超过2拍清零停稳/过载证据；MOVE缺任一路当拍反馈时不推进阶段、按拍延长截止时间，连续1000 ms无完整反馈报 `EVT,MOVE,NO_FEEDBACK`。舵机仍可能执行已下发目标。

| 事件 | 等待步骤 | step_no | 阶段预算 |
|---|---|---|---|
| `EVT,MOVE,TIMEOUT_1` | 起步放绳到位及停稳 | 1 | 1000 ms |
| `EVT,MOVE,TIMEOUT_2` | 正式/纠正移动、停稳及静态负载确认 | 1 | `2×[floor(T_ms×1.5)+640] ms` |
| `EVT,MOVE,TIMEOUT_3` | 初次张紧静稳等待 | 0 | 1000 ms |
| `EVT,MOVE,TIMEOUT_4` | 当前张紧小步静稳或低载且误差>20 counts等待 | 从1累计 | 每小步1000 ms |

总时限到达仍使用当前步骤的TIMEOUT编号；阶段丢包延时不会无限延长总时限。START使用 `ERR,START,TIMEOUT`。

### 5.3 后台最低 Load 与位姿保持

成功START/成功MOVE后，同一路静态Load<30连续3个有效样本触发 `EVT,HOLD,STARTED`，按20 counts小步恢复四路至50；30..49不会主动触发新一轮。恢复后检查原XY/yaw目标，最多2次带张力目标纠正，纠正后复核Load；全部合格才发 `EVT,HOLD,DONE`。不改变yaw原点和目标。

普通补紧每步1000 ms；位姿纠正沿用MOVE按行程配速/超时并受yaw30°/s预算限制。后台静态Load≥120连续3次报OVERLOAD。自本轮成功START/成功MOVE启用后，每路累计补紧最多350 counts，HOLD,DONE不重置预算。超时/行程不足/过载发 `EVT,HOLD,TIMEOUT/LIMIT/OVERLOAD`及快照；位姿无效、超出纠正范围或次数用尽发 `EVT,HOLD,POSE_FAIL`。失败关闭保持器，不自行重试。

STOP/离开START关闭保持；有效MOVE可中断HOLD，成功后重启保持，执行前被拒绝的MOVE不打断HOLD。再次START也可恢复保持，但会重新定零。

```text
HOLD,state=MONITORING,min=30,target=50
YAW,ready=1,valid=1,deg=30.00,target=30.00
```

HOLD状态：OFF=关闭/正在MOVE，WAITING=START张紧尚未完成，MONITORING=空闲监测，ADJUSTING=补紧/纠正。YAW的ready表示原点可用，valid表示当前联合估计有效；未就绪为 `ready=0,valid=0,deg=?,target=?`。已有原点但松绳/估计失败时可为 `ready=1,valid=0,deg=?,target=30.00`，保留真实目标。反馈角度不钳制到±270°。Load是PWM幅值代理，50名义对应5%，不是实测牛顿张力。

### 5.4 故障快照与拒绝

故障保存当拍快照后尝试用可用反馈保持当前位置。快照含 `MOVE_FAULT` 的phase/step/step_no/wait_ms/limit_ms、`MOVE_WAIT` 的last/settled_ms/need_ms、四路M1..M4的pos/goal/err/load/fresh/speed/moving，以及 `MOVE_YAW,actual=...,target=...,err=... deg`。START/HOLD使用相应前缀，无有效yaw时actual/err为`?`。LANDING_FAIL的dx/dy单位0.01 mm，方向为实际减目标；yaw误差行方向为目标减实际。仅yaw超差也可能LANDING_FAIL。

| last | 含义 |
|---|---|
| `FEEDBACK` | 四路当拍反馈不全 |
| `POSITION` | 放绳误差>10、原始正式移动误差>20，或张紧低载且误差>20 counts |
| `MOVING` | 速度过高或当前阶段要求的moving标志未清零 |
| `SETTLING` | 静稳窗口不足100 ms |
| `LOAD_CONFIRM` | 静态过载样本确认中 |
| `TENSION_LIMIT` | 累计张紧行程/多圈边界耗尽 |

正解失败事件为 `EVT,MOVE,FK_FAIL`，不输出伪造零坐标；残差为 `FK,reference=LAST_VALID,len_err=a,b,c,d mm`（相对最后有效位姿模型），无基准时为 `FK,reference=UNAVAILABLE,len_err=?`。它不是当前失败拟合的结果，START的FK_FAIL也附此行。

```text
> MOVE 20 10            ← 故意演示已停用的二维格式
ERR,MOVE,PARSE
> MOVE 20 10 271
ERR,MOVE,YAW_RANGE
> MOVE 35 35 0
ERR,MOVE,OUT_OF_RANGE,运动范围超限
> MOVE 20 10 0          ← START尚未完成
ERR,MOVE,NOT_READY
> MOVE 20 10 0          ← 已就绪但上一MOVE在途
ERR,MOVE,BUSY
```

Core0顺序为模式→三参数解析/XY范围/yaw范围→yaw就绪→ZERO→多圈→反馈→XY几何→在途忙→入队。NaN/Inf的XY报OUT_OF_RANGE，yaw报YAW_RANGE。QUEUED仅表示入队；Core1复查失败发 `EVT,MOVE,REJECTED,reason=MODE|BUSY|NOT_READY|NOT_ZEROED|NO_MULTITURN|NO_FEEDBACK|OUT_OF_GEOM|OUT_OF_RANGE|YAW_RANGE|RELAX_LIMIT`，活动空间复查仍返回运动范围超限ERR。全部通过才放绳或停止HOLD。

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

Core0 先停止步进；若正在进给，会排入 `EVT,FEED,ABORTED,pos=<n>`。STOP 成功入队后立即回复 `OK,STOP`；Core1 随后取消舵机 MOVE/JOG/PAIR 监视、关闭后台Load补紧，并把当前反馈计数写为目标，保持转矩，通常不发舵机完成/中止事件；取消准备中的START会发 `ERR,START,ABORTED`，不会再发OK,START。已就绪后的STOP保留yaw原点及目标。低载不会使后台补紧自行重启；需再次START或成功完成新MOVE。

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

当前主固件没有 `SETID` 文本命令；改 ID 使用本节的 DEBUG 原始协议帧。正常模式的 `PING <id>` 也只能用 1..4 的参数格式，且实际探测四路；单独配置或任意 ID 验证应在 DEBUG 下发二进制 PING。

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

退出DEBUG后yaw尚未就绪，须重新START；如果四路多圈模式仍可用，ZERO参考保留；如果恢复时 `multi!=15`，参考会作废。如果 DEBUG 中改过机械映射、位置偏置或发生舵机掉电，即使参考标志仍为 1，也须重新 INIT/ZERO。

当前转义实现存在限制：`+++` 后遇 CR/LF 可退出，但后面若是其他字节，三个加号不会被完整补发。因此不要把“任意二进制透明传输”当作保证；含三个连续 `2B` 的数据需特别检查。`STOP`、`STANDBY` 等文本也不能用来退出透传。

---

## 9. 多圈模式与恢复流程

当前实现按 SMS/STS 多圈绝对位置语义工作：将最小角度限制字寄存器 9 和最大角度限制字寄存器 11 都设为 0，反馈/目标以 bit15 表示负号、其余位表示幅值；固件不再做软件解卷。是否支持及掉电行为必须按实际舵机型号/固件确认。

ESP32 重启会丢失本次手动 ZERO，并重新加载配置预设；预设禁用或无效时需手动 INIT/ZERO。舵机掉电可能丢多圈计数，固件不能可靠自动识别仅舵机掉电这一情况；即使预设加载成功，也必须确认计数坐标仍匹配，否则重新 INIT/ZERO。舵机一直有电、计数未重置的临时通信断线和丢包可保留当前参考恢复。

```
> DIAG
...
BUS,errors=0,stale=0,multi=15    ← multi=15 四路均启用多圈模式
```

`multi≠15` 时，INIT中的ZERO及START会被拒绝；若此前已成功START而多圈状态随后失效，MOVE也被拒绝。MOVE的模式、yaw就绪和ZERO检查优先于多圈检查：

```
> ZERO                  ← INIT 中
OK,ZERO                 ← 入队
ERR,ZERO,NO_MULTITURN
> START
ERR,START,NO_MULTITURN
> MOVE 5 5 0            ← 仅适用于此前已成功START，随后多圈状态失效
ERR,MOVE,NO_MULTITURN
```

可能原因：寄存器语义或舵机型号不匹配、EPROM 写入失败，或某路无应答。核对具体型号、接线、波特率和寄存器读回，不能仅凭该掩码判断型号。四路未全部启用时，JOG/PAIR 对目标统一使用单圈 `0..4095` 检查，越界返回 OUT_OF_RANGE，不会钳制目标后执行。若总线初始化本身未通过四路 PING，自动重试初始化也会影响单路调试，建议用 DEBUG。

运行中反馈过期（总线断线）：

```
> DIAG
...
STAT,START,1,?,?,?,0,IDLE     ← fbValid 失效，坐标输出 ?
> MOVE 5 5 0
ERR,MOVE,NO_FEEDBACK
```

恢复：检查接线和舵机供电是否保持 → 确认反馈恢复。运行中的MOVE缺少当拍反馈时暂停软件推进，连续1000 ms无完整反馈会中止并尝试保持；先发送 STOP，再检查坐标和负载，确认圈数/参考未重置后才重新提交动作。若舵机掉电、重置、多圈配置改变或参考不再可靠，则重新 INIT/ZERO。

---

## 10. 堵转、超时与 STOP 的实际行为

```text
> JOG 1 200
OK,JOG
EVT,STALL,1
```

JOG/PAIR 监视尚未到位的通道，负载幅值达到 `floor(80×1023/100)=818` 且连续 3 个监视周期超阈值时发 STALL。还要求起步150 ms后相对位移锚点几乎不动（≤3 counts）；PAIR任一路满足即可触发，事件ID为实际堵转通道。堵转阈值来自当前配置，仍需实测标定。

**当前 STALL 和 JOG/PAIR 超时只清除软件监视标志，不会自动发送保持位置或关闭转矩。** 舵机仍可能追踪原目标；STALL 后应发送 STOP 并确认反馈。JOG/PAIR超时发 `EVT,JOG,TIMEOUT,id=<id>`，预算为 `floor(|delta|×1000/2000)×2+1000 ms`。

MOVE超过当前阶段/正式移动的超时预算（见第5节），或最终目标/张紧停稳后同一路连续3次有效反馈Load≥200时，中止流程，分别发 `EVT,MOVE,TIMEOUT_<n>`（n=1..4）或 `EVT,MOVE,OVERLOAD,id=<id>,load=<当拍值>`，并输出故障快照、尝试把四路当前位置写为保持目标；反馈不可用时跳过保持写入。MOVE动作中不作Load判断，也不运行反复松绳的恢复循环。JOG/PAIR的STALL和超时行为未改变；不能把TIMEOUT、OVERLOAD、STALL或BUSY消失当作机械已停止的确认。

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
REF,1234,567,3890,2345 len=53.33,53.33,53.33,53.33 mm
NOTE: 确认夹具仍处于参考姿态（理绳可能碰动）
> START
# 完整张紧到50且yaw=0建立后
OK,START
> MOVE 10 5 30
OK,MOVE,QUEUED
EVT,MOVE,DONE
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
STAT,STANDBY,1,0.00,0.00,89.00,50,IDLE
```

---

## 12. 模式权限矩阵

| 命令 | STANDBY | INIT | START | DEBUG |
|---|---|---|---|---|
| HELP/PING/DIAG/STOP | ✓ | ✓ | ✓ | —（透传） |
| JOG/PAIR | ✓ | ✓ | `ERR,*,MODE` | — |
| TORQUE | `ERR,TORQUE,MODE` | ✓ | `ERR,TORQUE,MODE` | — |
| ZERO | ✓ | ✓ | `ERR,ZERO,MODE` | — |
| MOVE | `ERR,MOVE,MODE` | `ERR,MOVE,MODE` | ✓（需ZERO且START张紧完成、yaw就绪） | — |
| FEED | ✓ | `ERR,FEED,MODE` | ✓ | —（步进禁用） |
| 模式切换 | ✓ | ✓ | ✓ | `+++` 退出 |

在途互斥：MOVE 在途 → 新 MOVE `ERR,MOVE,BUSY`；JOG/PAIR 在途 → 新 JOG/PAIR `ERR,*,BUSY`；FEED 与 MOVE 独立。FEED 不检查在途忙，会覆盖原进给。STOP 的舵机处理依赖成功入队和可用反馈；DEBUG 下先用 `+++` 退出。

INIT/STANDBY/DEBUG取消舵机动作并作废yaw就绪；INIT/DEBUG同时停进给。START在MOVE/JOG/START在途时返回BUSY，不打断动作；空闲START重新张紧建零。STANDBY/START不停止运行中的进给。

---

## 13. 事件总表

| 事件 | 触发 |
|---|---|
| `EVT,MOVE,DONE` | 四路静态Load≥50、模型残差≤4 mm，x/y各误差≤4 mm且yaw误差≤4° |
| `EVT,MOVE,TIMEOUT_1` | 起步放绳到位/停稳等待超过1000 ms |
| `EVT,MOVE,TIMEOUT_2` | 正式移动到最终目标、停稳/静态Load确认超过动态预算 |
| `EVT,MOVE,TIMEOUT_3` | 进入张紧后的初始停稳等待超过1000 ms |
| `EVT,MOVE,TIMEOUT_4` | 当前张紧小步无法停稳，或Load不足且位置误差>20 counts，等待超过1000 ms；`step_no`标明小步序号 |
| `EVT,MOVE,CHECK_FAIL` | 张紧行程/多圈边界耗尽仍Load不足，附last=TENSION_LIMIT快照 |
| `EVT,MOVE,OVERLOAD,id=<id>,load=<n>` | 最终目标/张紧停稳后，同一路连续3次有效反馈Load≥200；随后输出故障快照，中止并尝试保持当前位置 |
| `EVT,MOVE,REJECTED,reason=...` | 执行前拒绝，未动作且不影响HOLD |
| `EVT,MOVE,NO_FEEDBACK` | 连续1000 ms无完整四路反馈 |
| `EVT,MOVE,FK_FAIL` | 联合模型估计失败，位姿无效 |
| `EVT,MOVE,LANDING_FAIL,dx=<n>,dy=<n>` | XY或yaw超差且不可纠正/纠正次数用尽 |
| `ERR,START,<reason>` | START未成功完成，原因见第5节 |
| `EVT,HOLD,POSE_FAIL` | HOLD位姿估计/有界纠正失败，关闭保持器 |
| `EVT,JOG,TIMEOUT,id=<id>` | JOG/PAIR超过等待预算 |
| `EVT,HOLD,STARTED` | START后台确认同一路静态Load连续3次低于30，开始补紧 |
| `EVT,HOLD,DONE` | 后台四路静态Load≥50且原XY/yaw位姿合格，继续监测 |
| `EVT,HOLD,TIMEOUT` | 普通补紧小步超过1000 ms，或位姿纠正超过按行程计算的预算；关闭并输出快照 |
| `EVT,HOLD,LIMIT,mask=<n>` | 累计行程/多圈边界不足；mask的bit0..3对应配置中的四路；关闭并输出快照 |
| `EVT,HOLD,OVERLOAD,id=<id>,load=<n>` | 后台静态Load≥120连续3次；关闭并输出快照 |
| `EVT,FEED,DONE,pos=<n>` | 进给完成 |
| `EVT,FEED,ABORTED,pos=<n>` | 运行中的进给被 STOP 或进入 INIT/DEBUG 打断 |
| `EVT,STALL,<id>` | JOG/PAIR启动保护期后高负载且几乎无位移，清除监视；报实际堵转通道 |
| `EVT,MODE,DEBUG_READY` | 透传就绪 |
| `EVT,MODE,STANDBY_READY` | 总线重新初始化流程已执行；还需 PING/DIAG 确认四路在线 |

故障快照已移除旧分段字段 `seg`，使用 `phase`、`step`、`step_no` 定位当前步骤；TIMEOUT 编号和判断条件不变。

TIMEOUT_1..4都会中止MOVE并尝试保持当前位置，随后输出MOVE_FAULT、MOVE_WAIT、四路M1..M4和MOVE_YAW；字段解释见第5节。上位机如原先按完整字符串匹配 `EVT,MOVE,TIMEOUT`，需改为识别 `EVT,MOVE,TIMEOUT_` 前缀。

---

JOG/PAIR正常完成、舵机STOP和普通模式切换中断动作通常没有独立动作事件；JOG超时有TIMEOUT，取消START准备有ABORTED错误。PING/ZERO/DIAG 的内部结果事件被 Core0 格式化为第 2 节列出的回复，不会以内部枚举名输出。

## 14. 边界与限制

| 项 | 值 |
|---|---|
| JOG/PAIR \|delta\| | ≤ 2048 counts（≈28.3mm 绳长） |
| 四路方向 | `SERVO_CABLE_LENGTH_SIGN={-1,-1,-1,-1}`；计数增加收绳、减少放绳；JOG/PAIR正值收绳 |
| MOVE 目标活动范围 | 原点为中心的正方形，边长85 mm、对角线沿X/Y轴；`abs(x)+abs(y) ≤ 85/√2 mm`，边界允许，越界ERR,MOVE,OUT_OF_RANGE,运动范围超限 |
| 模型几何范围 | rho ≤ 51.983mm，杆倾角 ≤ 35.738°（不是yaw范围）；MOVE须同时满足菱形范围 |
| yaw请求 | 相对最近成功START的连续绝对−270°..+270°；正角度13收/24放；不回绕 |
| 位姿验收 | x/y各≤4 mm、yaw≤4°、每路模型残差≤4 mm；最多2次纠正后再张紧 |
| MOVE 正式移动 | 起步放绳实际到位后一次性下发最终目标；四路按全行程比例配速，只有终点检查到位窗口±20 counts（约0.276 mm绳长） |
| MOVE 起步放绳 | 四路各30 counts，约0.41 mm；固定目标只下发一次；1000 ms内进入±10 counts并停稳 |
| MOVE 终点张紧 | 每步20 counts，停稳后Load≥50则保留原目标；Load不足且误差≤20 counts才追加；累计目标350 counts或多圈边界仍未达标时CHECK_FAIL，每个新小步超时1000 ms |
| MOVE Load判定 | 动作中不判断；四路有效反馈、速度幅值≤100且连续100 ms漂移≤4 counts。原始正式移动另要求位置到位及moving=0；张紧/带预紧纠正按静稳和Load检查，不强求加载目标误差归零 |
| START后台Load保持 | 停稳后同一路连续3次低于30则补到四路50并复核XY/yaw；普通补紧20 counts/1000 ms，位姿纠正按行程配速/超时；累计补紧350 counts；STOP/退出START/失败关闭 |
| JOG 速度 | 请求 2000 counts/s ≈ 29.3rpm；当前相位 0x7D（0.0146rpm/单位）对应速度寄存器 2007，实际速度受负载及出厂限制影响 |
| MOVE 时长预算 | `T_ms=max(50, floor(max计数位移×1000/2000×1.25), ceil(abs(Δyaw)×1000/30))`；四路按全行程比例配速，再按 0.0146rpm/单位换算，寄存器上限2007 |
| MOVE 超时 | 起步放绳、张紧初始停稳等待及每个新张紧小步各计1000 ms；正式移动为 `2×[floor(T_ms×1.5)+640] ms`；正式移动中不因中间停稳重新计时，短时丢包按拍延长阶段截止时间；总操作预算240 s |
| 多圈范围 | ±30719 counts（±7.5圈）；XY、yaw和张紧共同消耗设备行程 |
| 软限位 | JOG/PAIR 相对 ZERO（未 ZERO 时相对最近初始化快照）±4096 counts；MOVE 未复用此软限位 |
| 断电/重启 | ESP32 重启加载配置预设，手动 ZERO 不持久保存；舵机掉电可能重置多圈计数，预设不匹配时重新 INIT→ZERO |
| z 语义 | 球面高度派生量，≠ 进给轴位置（看 feedPos） |
| acc 寄存器 | 0（当前配置显式写入，启动特性待实测） |

---

## 15. 当前实现问题与联调注意事项

以下按当前源码记录；第5节为当前XY+yaw流程：

1. **MOVE 连续移动：** 起步放绳后一次性广播最终四路目标，四路按全行程比例配速；中间没有人为停稳点，不保证严格的笛卡尔直线或完全同时到达。
2. **终点安全检查：** 只有最终目标停稳后才执行静态Load确认和逐路张紧；运动期间不以Load触发停止，终点仍受位置、反馈、停稳和超时保护。
3. **排队确认和执行成功分离。** PING、ZERO、DIAG 都先回入队 OK，再回结果；JOG/PAIR 可能先 OK 后 ERR。MOVE在Core1复查失败会发REJECTED原因事件；START须等完整张紧成功。没有请求序号，不应密集连发依赖动作。
4. **反馈不可用时无法确认保持成功。** MOVE任一路本拍反馈缺失时不推进，TIMEOUT/静态过载时尝试写当前位置保持；连续读取失败时可能跳过保持。JOG/PAIR的超时/STALL仍主要取消监视。出现异常时发送STOP，并核对反馈和实际机械状态。
5. **DEBUG 不是对所有字节序列完全透明。** 三个连续 `2B` 会进入退出候选状态，后续非换行时也未完整补发。调试修改 ID 的本手册示例不含该字节序列。
6. **改 ID 会影响总线映射。** 原始改 ID 只修改舵机，不更新固件数组或 ZERO 参考。重新接回整机后确认四个 ID 唯一、绳序一致并重做 INIT/ZERO。只接单舵机退出 DEBUG 时四路初始化可能失败，此时 READY 不表示整机可运动。

旧版主机联调脚本及独立 ID 修改示例已移除。使用串口终端按本文操作；自编上位机须区分排队确认、执行结果和异步事件，DIAG 读取至 END。
