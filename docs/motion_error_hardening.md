# 运动报错加固：减少误报、提升系统稳定性

> 原加固记录：2026-11-29；XY+yaw适用性更新：2026-11-30
> 当前操作以 [flow_manual.md](flow_manual.md) 和 [xy_yaw_control.md](xy_yaw_control.md) 为准。第3.14节保留旧二维共模正解的历史分析；当前控制器已改为XY+yaw联合估计，不调用forwardTolerant，不使用4 mm共模扣除。
> 适用固件：`src/main.cpp`、`include/move_aux.h`、`include/load_hold.h`、`src/servo_bus.cpp`、`include/project_config.h`

## 1. 问题背景

现场 MOVE/JOG 偶发 `TIMEOUT_1..4`、`OVERLOAD`、`STALL`、`CHECK_FAIL`，但机械实际正常。逐条追踪后，误报集中在四类：

1. **通信丢包被记成运动超时**：反馈不完整的拍不计入推进，但超时预算照走；
2. **单拍丢包清零全部累计量**：停稳 100 ms 的确认、连续 3 次超限的过载计数，一次掉包就从头再来；
3. **只用 Load 判断堵转/过载**：`acc=0` 的瞬时启动电流尖峰、到位后的正常保持张力都会被当成故障；
4. **失败路径不给原因**：MOVE 被拒绝时上位机只收到 `OK,MOVE,QUEUED`，之后永远等不到结果。

2026-11-29的加固主要针对以上四类。2026-11-30已在此基础上加入三参数MOVE、START完整张紧后yaw建零及有界位姿纠正；下文明确标记被替代的历史实现。

## 2. 变更总览

| # | 问题 | 改动 | 主要参数 |
|---|---|---|---|
| 1 | 丢包算进超时 | 丢包拍把截止时间整体后移；新增连续丢包看门狗 | `MOVE_FEEDBACK_LOST_MS` |
| 2 | 单拍丢包清零 | 停稳门/过载门/低载计数改为"短时暂停、超时重来" | `MOVE_SETTLE_GAP_TICKS` |
| 3 | 总线等待过长 | syncRead 与单字节超时从 10 ms 收紧到 3 ms | `SERVO_SYNC_TIMEOUT_MS`、`SERVO_IO_TIMEOUT_MS` |
| 4 | 多圈检测一次失败即永久失效 | 掩码不全时后台按间隔补检 | `SERVO_MULTITURN_RETRY_MS`、`SERVO_MULTITURN_RETRY_MAX` |
| 5 | STALL 只看负载 | 改为"负载高 **且** 几乎无位移"，并跳过启动加速段；事件报实际堵转通道 | `SERVO_STALL_ARM_MS`、`SERVO_STALL_MOVE_TOL_COUNTS` |
| 6 | 终点过载阈值过低 | 到位后的通道改用硬上限，未到位仍用原阈值 | `MOVE_LOAD_HARD_ABORT` |
| 7 | 拒绝静默、补紧被提前关闭 | 增加 `EVT,MOVE,REJECTED`；`loadHold.stop()` 移到检查通过之后 | `MoveRejectReason` |
| 8 | 张紧位移导致落点误判 | 在当前带张力目标上叠加位姿修正，最多2轮，每轮重新张紧验收 | `MOVE_LANDING_RETRY_ENABLE`、`MOVE_LANDING_RETRY_MM` |
| 9 | JOG 写失败/超时无事件 | 新增 `EVT,JOG,TIMEOUT`、`ERR,JOG,WRITE_FAIL` | — |
| 10 | DIAG 阻塞控制拍 | 电压/温度改为每拍轮询一路并缓存 | — |
| 11 | 跨核读非 volatile 字段 | Core0 前置检查改读 `gState` 快照 | — |
| 12 | 预设 ZERO 与实际上电姿态不符 | 首帧反馈与预设计数比对一次，超差告警 | `ZERO_PRESET_VERIFY_MODE`、`ZERO_PRESET_VERIFY_COUNTS` |
| 13 | 到位窗口配置与文档不一致 | 正式移动窗口当前为 20 counts，测试按配置值构造边界 | `MOVE_APPROACH_TOL_COUNTS` |
| 14 | 绳伸长/机架形变让正解不自洽 | 历史二维版本扣除共模；现为XY+yaw联合估计，每路剩余残差≤4 mm；可选柔度补偿仍默认关闭 | `YAW_FK_RESIDUAL_MM`、`SERVO_COMPLIANCE_*` |

## 3. 逐项说明

### 3.1 反馈丢包与运动超时解耦

**原来**：`advanceMove()` 先判截止时间再看 `freshMask`。某一路丢包时直接 return，`moveDeadlineMs` 继续流逝。总线抖一下超过 1 s（起步放绳/张紧小步的预算是 500×2 = 1000 ms）就报 `TIMEOUT_1/3/4`，而机械什么都没卡住——故障快照里 `last=FEEDBACK` 已经说明了这一点，但事件名是超时。

**现在**（`src/main.cpp` `advanceMove()`）：

```cpp
if (freshMask != 0x0F) {
    gCtx.moveDeadlineMs += MOTION_TASK_PERIOD_MS;   // 本拍不消耗运动预算
    ... // 停稳门照常 update（只冻结），看门狗计时
    if (now - gCtx.moveFbLostSinceMs >= MOVE_FEEDBACK_LOST_MS)
        abortMove(Event::MOVE_NO_FEEDBACK);
    return;
}
```

- 偶发丢包：预算随之平移，等效于"只要有反馈就继续算"，不会因为通信抖动超时。
- 真断线：连续 `MOVE_FEEDBACK_LOST_MS`（默认 1000 ms）没有完整四路反馈才中止，报 `EVT,MOVE,NO_FEEDBACK`。
- JOG 同样处理：丢包拍不判堵转、不消耗预算（`advanceJog()`）。

> 这样日志里"机械走不完"和"总线读不到"就分成了两种事件，不用再靠 `last=FEEDBACK` 反推。

### 3.2 停稳门 / 过载门：短时丢包只暂停

**原来**：`SettleGate::update()` 在 `freshMask != 0x0F` 时直接 `reset()`。要确认 100 ms 停稳必须"连续 5 拍四路全新鲜"，一次掉包就从头再来；1 Mbps、四路同步读、舵机侧电磁干扰的环境下，这会让停稳确认变成概率事件，张紧阶段每小步都要重来一遍。

**现在**（`include/move_aux.h`）：

- 丢包拍**冻结**：把 `sinceMs_`/`lastSampleMs_` 整体后移，丢包期间不计入已确认时长，已攒下的时长保留。
- 连续丢包超过 `MOVE_SETTLE_GAP_TICKS`（默认 2 拍）才真正 `reset()`——数据未知太久，不能沿用旧证据。
- 恢复后若位置相对锚点漂移超限（>`MOVE_STILL_TOL_COUNTS`），仍会重来，位移判据没有被放宽。
- 新增 `SettleGate::paused()`，供 `LoadHold` 判断"这次不满足停稳是因为丢包还是因为真在动"。

**OverloadGuard** 同理：本路丢包不再把 `ticks_[i]` 清零，而是累计 `gap_[i]`，超过允许拍数才清零。避免"偶发丢包让过载计数永远凑不满 3 次"。

**LoadHold**：`resetLow()` 只在停稳门真正重来时执行（`if (!settled_.paused()) resetLow();`），短时丢包不再清空连续低载样本。

### 3.3 总线超时收紧

`src/servo_bus.cpp` 原先把 `kSyncTimeOutMs` 和 `IOTimeOut` 都写成 10 ms。1 Mbps 下 11 字节包约 110 µs，最坏情况四路各等 10 ms，单拍可达 40 ms，超过 20 ms 的控制周期——既拖慢实时性，也让"丢包 → 超时"更容易发生。

现在由 `SERVO_SYNC_TIMEOUT_MS` / `SERVO_IO_TIMEOUT_MS`（均默认 3 ms）控制。若实机出现 CRC/超时反而增多（长线、干扰大、舵机 return delay 偏大），先把 3 调回 5，不要一次调回 10。

### 3.4 多圈模式自动补检

`ServoBus::init()` 只在初始化时检测一次多圈模式。上电瞬间某一路读回失败，掩码少一位，而 Ping 成功使 `busActive` 保持 true，于是再也不会重试——此后 MOVE/ZERO 一直报 `NO_MULTITURN`，只能靠切 DEBUG→STANDBY 重新 init。

新增 `ServoBus::retryMultiTurn()`：只补未启用的通道（已启用通道不重复写 EPROM），由运动任务每 `SERVO_MULTITURN_RETRY_MS`（2000 ms）调用一次，最多 `SERVO_MULTITURN_RETRY_MAX`（5）次；全部启用后停止重试。

### 3.5 堵转判据：负载 + 无位移

**原来**：`advanceJog()` 只要某路 Load ≥ `SERVO_STALL_LOAD_PCT`（80%，818/1023）连续 3 拍（60 ms）就发 `EVT,STALL`。而 `SERVO_MOVE_ACC = 0` 是瞬时启动，重载下启动电流尖峰持续 60 ms 完全正常。

**现在**：

- 每次点动记录位移锚点 `jogAnchorA/B`。某路相对锚点移动超过 `SERVO_STALL_MOVE_TOL_COUNTS`（3 counts）就把锚点跟上去——**有位移就不算堵转**。
- 开始后 `SERVO_STALL_ARM_MS`（150 ms）内不判堵转，避开加速段。
- 触发条件变为"负载超阈值 **且** 位移停滞"，连续 `SERVO_STALL_TICKS`（3）拍。
- 事件里的 ID 改为**实际堵转通道**。原实现固定报对边首路（`jogFirst`），PAIR 时可能指错路。

### 3.6 终点过载分档

**原来**：`APPROACHING` 停稳后同一路连续 3 拍 `Load ≥ 120` 就中止。但此时四路都已经在到位窗口内、速度为零，Load 高只说明绳被拉紧——这正是张紧要达到的状态。阈值 120（约 12% 输出）对"保持张力"来说太低。

**现在**：`OverloadGuard::update()` 增加 `convergedMask` 参数：

- 已进入到位窗口的通道：只有达到 `MOVE_LOAD_HARD_ABORT`（默认 200，约 20%）才算过载；
- 未进入窗口的通道：仍用 `MOVE_LOAD_OVERLOAD`（120），保留"受阻未收敛"的判断能力。

当前原始APPROACHING需四路先到±10 counts并停稳，所以这里使用200硬上限；张紧及带预紧纠正也按200检查。静态超限尚未满3次时继续保持，不追加张紧或纠正目标。后台HOLD使用120阈值，也先完成超限确认，不能靠位姿纠正跳过保护。

### 3.7 拒绝事件与后台补紧

**原来**：`handleCmd()` 里 MOVE 的多条拒绝路径（模式、忙、未 ZERO、多圈、反馈、逆解、范围、放绳行程）都是直接 `break`，上位机只收到 `OK,MOVE,QUEUED`，此后永远等不到结果。而且 `loadHold.stop()` 在检查**之前**执行，一次被拒绝的 MOVE 会把后台补紧永久关掉。

**现在**：

- 每条拒绝都发 `Event::MOVE_REJECTED`，`a` 为 `MoveRejectReason`，输出 `EVT,MOVE,REJECTED,reason=<MODE|BUSY|NOT_READY|NOT_ZEROED|NO_MULTITURN|NO_FEEDBACK|OUT_OF_GEOM|OUT_OF_RANGE|YAW_RANGE|RELAX_LIMIT>`。
- `loadHold.stop()` 移到全部检查通过、真正开始执行之前。被拒绝的 MOVE 不再影响补紧状态。

### 3.8 落点纠正

**原来**：张紧最多再收 350 counts（约 4.8 mm 绳长），平台会被带走；`finishMove()` 用正解判断 `|dx|,|dy| ≤ FWD_KIN_TOL_MM`（2 mm），超差直接 `EVT,MOVE,CHECK_FAIL` 并放弃。

**当前XY+yaw实现**（`MOVE_LANDING_RETRY_ENABLE`）：

- 联合正解每路残差≤4 mm，终点x/y各误差≤4 mm、yaw误差≤4°且四路静态Load≥50才成功。
- 位姿超差但XY欧氏偏差≤12 mm、yaw偏差≤30°时，把“目标位姿与实际位姿的模型绳长差”叠加到当前带张力目标。保留预紧误差，不把目标退回裸几何目标。
- 最多2次纠正，每次停稳后重新复核Load及张紧，再联合验收；纠正不强求加载目标误差回到20 counts以内。MOVE另有240 s总预算。
- 超过纠正范围/次数仍超差报 `EVT,MOVE,LANDING_FAIL,dx=<0.01mm>,dy=<0.01mm>`，快照追加MOVE_YAW；仅yaw超差也会触发。正解无效单独报FK_FAIL。
- 后台HOLD同样保存原XY/yaw目标及START原点，最多2次纠正；沿用MOVE配速/超时及yaw10°/s预算，纠正后复核Load。普通20-count补紧仍使用1000 ms时限。失败报POSE_FAIL，不靠重新定零隐藏漂移。

### 3.9 JOG 事件补全

- 写目标无应答：`ERR,JOG,WRITE_FAIL,id=<id>`（原来复用 `JOG_RANGE`，把通信失败报成超行程）。
- 超时：`EVT,JOG,TIMEOUT,id=<id>`（原来静默结束，上位机只能靠"没收到 STALL"猜）。

### 3.10 DIAG 不再阻塞控制拍

原 `DIAG_COLLECT` 在 Core1 内同步读 4 路电压 + 4 路温度，最坏 8×10 ms = 80 ms（现 8×3 ms），期间 MOVE 完全不受监控但截止时间照走。

现在电压/温度由运动任务每拍轮询一路写入 `gState`（4 拍 = 80 ms 更新一轮），`DIAG` 直接读缓存，不再阻塞。代价是电压/温度最多有 60 ms 的陈旧。

### 3.11 跨核前置检查改读快照

`handleLine()` 的 MOVE 前置检查原先直接调 `gCtx.bus.multiTurnOk()` / `feedbackOk()`，读的是 Core1 写的**非 volatile** 字段；双核下可能看到过期值，表现为莫名其妙的 `ERR,MOVE,NO_FEEDBACK` / `NO_MULTITURN`。现在统一在 `gState.mux` 下读 `zeroed / feedbackStale / multiTurnMask` 快照。Core1 侧仍会再做一次权威校验。

### 3.12 上电预设 ZERO 一致性检查

多圈圈数掉电不保存。若上电时某一路停在不同的圈，预设 `ZERO_PRESET_COUNTS` 的坐标就会差整圈，之后 MOVE 目标整体偏 4096 counts 量级，表现为无法解释的 OVERLOAD/TIMEOUT。

现在首次拿到四路完整反馈时（`checkPresetOnce()`）与预设计数比较一次，任一通道偏差超过 `ZERO_PRESET_VERIFY_COUNTS`（默认 2048，半圈）就发：

```
EVT,ZERO,PRESET_MISMATCH,mask=<bit1..4>
NOTE: 上电反馈与预设计数不一致，请确认平台姿态后重新 ZERO
```

`ZERO_PRESET_VERIFY_MODE`：`0`=关闭，`1`=只告警（默认），`2`=同时作废预设（置 `zeroed=false`，强制手动 ZERO）。默认用告警，避免新增一类拦截把现有流程打断。

### 3.13 到位窗口

此前 `MOVE_APPROACH_TOL_COUNTS` 已是10而测试和文档仍按5编写，因此改成按配置常量构造边界。2026-11-30又按要求将到位、停稳和运动学验收容差统一放宽2倍：正式移动20 counts（约0.276 mm）、放绳10 counts、张紧追加窗口20 counts、JOG/PAIR 4 counts、停稳漂移4 counts及速度反馈幅值100；FK每路残差4 mm、x/y各目标误差4 mm、yaw目标误差4°。完整参数对照见 [流程手册 §5.2](flow_manual.md#52-move-阶段与验收)。活动范围、自动纠正范围、负载保护、100 ms静稳时间和超时预算未变。新增模拟START测试验证约2.14 mm共同收绳偏差可接受，4.2 mm仍拒绝；该模拟不是缺少ZERO基准的现场日志完整重放。

### 3.14 弹性形变：旧二维共模方案记录与柔度补偿

> 以下现场数据和共模推导属于2026-11-29二维版本的历史记录。当前XY+yaw控制器已替代其中的forwardTolerant路径；四绳估计三个变量只剩一项冗余，不再额外拟合共模自由量。不可按本节旧参数放宽当前三自由度验收。

**现象**：`EVT,MOVE,LANDING_FAIL,dx=0,dy=0`。实测这一组数据（ZERO `{290,816,853,3634}`）：

| 轴 | 目标绳长 | 实测绳长 | 差值 | Load |
|---|---|---|---|---|
| M1 | 73.414 | 73.566 | −2.34 | 84 |
| M2 | 82.829 | 82.967 | −2.09 | 76 |
| M3 | 76.686 | 76.851 | −2.24 | 92 |
| M4 | 66.456 | 66.621 | −2.58 | 92 |

四路残差**同向、量级一致**（−2.1 ~ −2.6 mm），正解得到 z=145.45，而该 (x,y) 处的球面高度是 143.66，且 145.45 > L=144——按理想模型这组绳长是不可能出现的。

**根因**：编码器换算的绳长是"放出的绳长"，真实跨距还要加上绳的弹性伸长与机架/绳轮在拉力下的形变。张紧把 Load 从基准抬到 76~92，伸长量随之增加，于是四路读数相对模型整体变短。这个量无法由几何算出，但**与 Load 单调相关**，因此是系统性偏差而不是噪声。

> 注意：`dx=0,dy=0` 并不是"落点完全正确"，而是正解返回失败时 dx/dy 被置 0。这一版已把它们分开上报（见下）。

**历史改动一（当前已被替代）：验收只惩罚各轴不一致（`kinematics.h` `forwardTolerant`）**

- 先求解 `solve()`，再逐轮把残差的**共模分量**（四路均值）扣除后重新求解，最多 3 轮；
- 共模超过 `FWD_KIN_COMMON_MODE_MM`（默认 4 mm）→ 失败；
- 扣除共模后仍有单路超过 `FWD_KIN_TOL_MM`（2 mm）→ 失败——断线、丢包、方向符号错都在这一关被挡住；
- 迭代而不是"减一次均值"的原因：共模偏移会让 x、y 产生二阶偏差（20 mm 处约 0.6 mm），迭代后回到真实位姿，报告的坐标可以直接用于落点验收与 DIAG。

当时的updateFb/finishMove使用该版本。当前主控制器使用 `yawkin::Model::forward`，旧forward/forwardTolerant仍保留于原模型供历史对照和测试。

**当前保留并修正的正解失败诊断（`EVT,MOVE,FK_FAIL`）**

以前正解失败也发 `LANDING_FAIL,dx=0,dy=0`，看不出原因。现在：

```
EVT,MOVE,FK_FAIL
MOVE_FAULT,...
MOVE_YAW,actual=?,target=30.00,err=?
FK,reference=LAST_VALID,len_err=-2.34,-2.09,-2.24,-2.58 mm
```

`LAST_VALID`明确表示每路“当前观测绳长−最后有效位姿的模型绳长”，不是失败求解所得残差；无可用基准时输出 `FK,reference=UNAVAILABLE,len_err=?`。START的FK_FAIL也附此行。事件不附伪造的x=0/y=0，无法确定的实际yaw/误差用`?`。残差模式可辅助检查参考、弹性或方向问题，但不能仅凭同向残差判定机械正常。

**改动三：一阶柔度补偿（可选，需标定）**

`SERVO_COMPLIANCE_ENABLE` 打开后，绳长换算变为：

```
len = 编码器换算值 + c_i · (Load − Load_ZERO)
```

- `c_i` = `SERVO_COMPLIANCE_MM_PER_LOAD[4]`，单位 mm / load-count，每路一个系数（四路机构不一定完全对称）；
- `Load_ZERO` 是执行 ZERO 时记录的 `gState.zeroLoad[]`；使用上电预设时该基准为 0，需重新 ZERO 才能获得准确基准；
- 单路补偿限幅 `SERVO_COMPLIANCE_MAX_MM`（默认 8 mm），标定错误不会把坐标带飞；
- 默认关闭（系数为 0），行为与改动前一致。

柔度补偿仍在当前绳长换算中保留，但默认关闭；系数需要机械约束与实测标定，不能保证打开后就能消除模型失配或恢复真实yaw。

**标定 `c_i` 的方法**

柔度 = "负载每增加 1 count，绳长读数少多少毫米"。可以在平台基本不动的情况下测得：

1. 在INIT中使用夹具约束实际位姿，按原流程开所需转矩并建立ZERO；START不允许JOG，不能按旧记录在START下点动；
2. 对某一路 `JOG <id> 20` 连续收 5~10 次，每次等停稳后再发；
3. 记录该路 `S,pos` 与 `S,load`：`c_i ≈ (Δpos / K) / Δload`（Δpos 用 counts，K=72.433 counts/mm）；
4. 四路分别测，取各自的值填入 `SERVO_COMPLIANCE_MM_PER_LOAD`。

用上次的故障数据估算：Load 相对基准高约 60~80，绳长短了约 2.3 mm → `c ≈ 0.03 mm/count`。该量级仅为历史估算，不直接回填当前三自由度模型；需在已知位姿约束下重新测量，结合标明reference的FK诊断核对：**补偿合适时 `len_err` 应接近 0 且四路一致**。

> 如果标定后 `len_err` 变成"张紧步数越多越偏"，说明该系数偏小；如果反向偏正，说明偏大。

## 4. 对外输出变化

新增事件：

| 输出 | 含义 |
|---|---|
| `EVT,MOVE,REJECTED,reason=...` | 开始执行前被拒绝，未动作，后台补紧不受影响 |
| `EVT,MOVE,NO_FEEDBACK` | 连续丢包超时，按通信故障中止（不是机械超时） |
| `EVT,MOVE,LANDING_FAIL,dx=,dy=` | 到达并张紧后落点超差（已尝试纠正） |
| `EVT,MOVE,FK_FAIL` | 联合正解无效；FK行明确LAST_VALID或UNAVAILABLE，不报告伪造坐标 |
| `EVT,JOG,TIMEOUT,id=` | JOG/PAIR 超过预算 |
| `ERR,JOG,WRITE_FAIL,id=` | 写目标无应答（不再是 `OUT_OF_RANGE`） |
| `EVT,ZERO,PRESET_MISMATCH,mask=` | 上电反馈与预设计数不一致 |

语义变化：

- 当前MOVE/START在静稳后按硬上限200、连续3个有效样本判过载；后台HOLD按120。普通APPROACHING先要求全部到位，不能把辅助判据中的未到位120分支描述成主流程的运动中保护。
- `EVT,MOVE,CHECK_FAIL` 不再用于落点超差（改为 `LANDING_FAIL`），仍用于张紧行程不足（`last=TENSION_LIMIT`）。
- `EVT,STALL` 的 ID 是实际堵转通道。

> 如果上位机按精确字符串匹配 `EVT,MOVE,CHECK_FAIL`，需要同步更新对新事件的识别；匹配前缀的脚本无需改动。

## 5. 需要实机标定的参数

| 参数 | 默认 | 说明 |
|---|---|---|
| `SERVO_SYNC_TIMEOUT_MS` / `SERVO_IO_TIMEOUT_MS` | 3 | 线长/干扰大时先调到 5 |
| `MOVE_SETTLE_GAP_TICKS` | 2 | 允许连续丢包拍数；`DIAG` 的 `BUS,errors` 明显偏高时可调到 3（须小于 `FEEDBACK_STALE_TICKS`） |
| `MOVE_LOAD_HARD_ABORT` | 200 | 到位保持张力的上限；实测四路静止保持 Load 若接近该值需上调 |
| `SERVO_STALL_ARM_MS` | 150 | 点动加速段时长，重载时可能需要 200 |
| `SERVO_STALL_MOVE_TOL_COUNTS` | 3 | 单拍"无位移"上限；机械回差大时上调 |
| `MOVE_LANDING_RETRY_MM` | 12 | 可纠正的落点残差上限 |
| `ZERO_PRESET_VERIFY_COUNTS` | 2048 | 预设一致性窗口 |
| `FWD_KIN_COMMON_MODE_MM` | 4.0 | 仅旧二维模型历史参数，当前控制器不使用 |
| `YAW_FK_RESIDUAL_MM` | 4.0 mm | 当前联合正解每路剩余残差上限 |
| `YAW_DONE_TOL_DEG` / `YAW_MAX_DEG_PER_S` | 4° / 30°/s | yaw终点容差与规划速度上限 |
| `POSE_CORRECTION_MAX_PASSES` | 2 | MOVE/HOLD位姿纠正次数上限 |
| `SERVO_COMPLIANCE_MM_PER_LOAD` | 0 | 每路柔度 mm/count，标定见 3.14 |

建议的标定顺序：先用 `DIAG` 记录一批静止保持 Load（确认 `MOVE_LOAD_HARD_ABORT` 有余量），再记录 JOG 时的位移/负载曲线（确认堵转参数），最后看 `BUS,errors` 决定总线超时和丢包容忍。

## 6. 验证

```powershell
pio run -e esp32s3_n8r8
pio test -e native
```

历史记录：2026-11-29二维加固曾记录固件编译及102项native测试通过，不能作为当前XY+yaw版本的验证结果。当前版本须重新运行以上检查，以及 `python -m unittest discover -s reference/kinematics/xy_yaw_model -p test_model.py`；实际结果以本次测试输出为准。

新增/改写的单元测试：

- `test_short_feedback_gap_pauses_settle_without_restarting`：单拍丢包冻结、不清零，丢包时间不计入静止时长。
- `test_long_feedback_gap_restarts_full_settle_wait`：连续丢包超过允许拍数后必须重来。
- `test_short_feedback_gap_keeps_overload_history`：单拍丢包保留已累计的超限证据。
- `test_at_goal_axis_needs_hard_limit_before_overload`：到位通道需要硬上限才判过载。
- `test_long_missing_feedback_restarts_low_load_count`：长时间丢包后补紧的低载计数重来。
- `test_approach_accepts_endpoint_residual_within_configured_window`：到位窗口按配置值构造边界。

## 7. 回滚

所有行为开关都集中在 `include/project_config.h`：

- 想恢复"丢包即清零"：`MOVE_SETTLE_GAP_TICKS` 设为 0（下一拍丢包就 reset）。
- 想关掉落点纠正：`MOVE_LANDING_RETRY_ENABLE` 设为 0。
- 想关掉预设检查：`ZERO_PRESET_VERIFY_MODE` 设为 0。
- 总线超时：把 `SERVO_SYNC_TIMEOUT_MS`/`SERVO_IO_TIMEOUT_MS` 调回去。

与超时解耦、拒绝事件、堵转判据相关的改动没有开关（属于修正而非策略），需要回滚请按本节前面的条目还原对应函数。
