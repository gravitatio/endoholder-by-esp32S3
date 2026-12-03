# 实时协议 V2

2026-12-03：按当前源码逐项核对的完整命令、反馈、参数和故障说明见 [硬件与电脑通信协议](hardware_pc_protocol.md)。本文保留原始协议契约及部分预留项；当前实现行为和完整字段以新说明为准，实机参数以 PARAM_GET 为准。

实现说明：恢复期限默认 `55000 ms`，满足 `350/10×1.5=52.5 s` 的全局预算；只读/派生键写入固定返回 `INVALID_CONFIG`。`control_hz=200` 默认拒绝，须经台架验证并以 `RT_ALLOW_200HZ` 编译开放。比例补偿默认关闭，使用常数补偿；其他实施解释见 [交付记录](realtime_bench_validation.md)。下文落实修改后计划的协议契约，参数当前值以 PARAM_GET 为准。

## 8. 协议V2：固件与GUI共同契约

### 8.1 编码与身份

- UTF-8/ASCII文本行，LF终止，允许CRLF；命令名大写、英文逗号分隔、小数点固定为英文点。
- RX单行最大512字节，TX单行最大1024字节；超长行整行丢弃至换行并报告LINE_TOO_LONG。
- 数值必须完整消费字段且有限，拒绝NaN/Inf、空字段、额外字段、越界与整数溢出。
- seq为uint32请求序号；boot为设备启动标识，session为本次START会话号；TARGET/HB必须携带session。
- seq比较使用模2^32的半区间规则；同一会话只接受更新的TARGET，重复或倒序不覆盖新目标，也不刷新其TTL。
- ZERO/START等离散动作缓存最近16个seq及结果，同seq同内容重发返回原结果，不重复执行；同seq不同内容报SEQ_CONFLICT。
- TARGET和HB不使用离散动作去重缓存。
- STOP不依赖有效session，优先执行；STOP立即作废session，晚到TARGET不得重新启动。
- START接管时建立新session并发STARTING事件，GUI据此发送HB；完成后发READY。未READY前TARGET拒绝。

### 8.2 命令

| 行格式 | 语义 |
|---|---|
| HELLO,seq | 返回版本、boot、当前session、状态及能力 |
| ZERO,seq | 原位定义零点；完成后ACK,APPLIED |
| START,seq | 请求回零标定；ACK,ACCEPTED之后用EVT报告阶段/完成/失败 |
| TARGET,seq,session,x,y,yaw,ttl_ms | 发布最新目标；不等待到点 |
| HB,seq,session | 更新有效会话心跳 |
| STOP,seq | 高优先级停止两类电机并作废会话 |
| STATUS,seq | 请求立即发布一次状态/四路快照 |
| RESET,seq | 原因消失后清除故障，不启动 |
| TORQUE,seq,0或1 | 停止状态的转矩开关，规则见第3节 |
| FEED,seq,steps | RUN/PAUSED中独立步进；有符号整数，0沿上次方向连续进给（初始正向），不是停止 |
| PARAM_GET,seq | 返回当前revision及参数，必要时多行，END,seq结束 |
| CAL_GET,seq | 返回最近有效标定，四条CAL行后END,seq；没有标定则ERR,seq,CAL_GET,NOT_CALIBRATED |
| PARAM_SET,seq,base_rev,key=value,... | 在当前配置副本上应用字段，整组校验后下一拍原子生效 |
| PARAM_SAVE,seq,revision | 仅停止状态显式保存参数；不保存ZERO或声称恢复多圈参考 |
| DEBUG,seq | 停稳后透传；确认事件后停止普通文本解析，+++加LF退出 |

INIT、MOVE、PAIR、JOG及旧DIAG在新版返回UNKNOWN_COMMAND，不做隐式兼容。
首版不用JOG建立零点：TORQUE,0后手动摆正、ZERO，再START接管。
FEED运行中再次FEED返回BUSY，不覆盖正在运行的步数；STOP及故障必须终止连续FEED。

### 8.3 回复、事件和遥测

```text
ACK,41,TARGET,RECEIVED
ERR,42,TARGET,OUT_OF_RANGE
ACK,50,START,ACCEPTED
EVT,50,STARTING,session=7
EVT,50,PHASE,name=HOMING
EVT,50,PHASE,name=CALIBRATING
EVT,50,READY,session=7
EVT,51,STOPPED,reason=USER
EVT,70,DEBUG_READY
EVT,0,DEBUG_EXITED
CAL,71,rev=1,axis=1,c0_mm=1.000,g_cal=2072,p_cal=2050,load=60,t_us=123000
ACK,60,PARAM_SET,APPLIED,rev=4
INFO,40,proto=2,boot=123,session=7,state=RUN,cap=TARGET|CAL_GET|PARAM|DEBUG
```

所有应答的第一个字段是请求序号：ACK/ERR/INFO/PARAM/CAL/END 都带`seq`。命令引发的EVT带该命令的seq（例如`EVT,50,STARTING`），设备自发产生的EVT（例如`EVT,0,DEBUG_EXITED`）seq为0。STATE/CABLE不是应答，不带seq，用`sample_id`关联。

TARGET的RECEIVED只表示格式检查通过并进入邮箱。Core1仍校验session/状态/工作区；失败发带原seq的ERR；被更新目标覆盖属于正常行为，用superseded计数表示。
遥测分别报告rx_seq与applied_seq；applied表示控制器已采用该目标，不表示舵机到位或收到广播确认。
HB正常不逐条ACK，STATUS快照报告heartbeat_age_ms；错误时ERR。

默认两个快照行各10 Hz，Core0输出总预算8 KB/s，超预算先丢旧快照或降频，不阻塞控制：

- 行格式固定为 `STATE,<sample_id>,key=value,...` 与 `CABLE,<sample_id>,key=value,...`，STATE在前、CABLE在后，同一批共用同一个`sample_id`。
- STATE：boot/session/t_us/state/zero_valid/cal_valid/pose_valid、rx_seq/applied_seq、q_target/q_ref/q_est、heartbeat_age_ms/target_age_ms/paused、param_rev、fault、fault_latched/reset_allowed、load_pause、pause_reason。
- CABLE：同一sample_id、p[4]/goal[4]/speed[4]/signed_load[4]/load_filtered[4]/alpha[4]/comp_mm[4]/learn_state[4]/learn_allowed[4]、fresh_mask、age_ms[4]、voltage/temp/status、cycle_us/max_cycle_us/deadline_miss、telemetry_drop。
- 数组使用斜杠分隔；例如load=60/58/62/61，不在单值内部再使用逗号。
- 无效估计使用pose_valid=0且q_est=?；没有目标时target_age_ms=?。GUI不得将无效值画成0。
- READY之后自动发送四条CAL标定行；CAL_GET可重新获取。CAL的rev为cal_rev，与参数param_rev区分，axis取1..4，时间来自设备单调时钟。
- learn_state取MONITOR/TIGHTEN/RELEASE；learn_allowed为0/1，另按路提供freeze_reason，枚举MOVING/ACCEL/STALE/MODE/LIMIT/NONE。
- PARAM_GET每行格式PARAM,seq,rev=N,key=value,...，最后END,seq；每一行rev必须相同，GUI收全后一次发布。静态硬件/工作区信息由PARAM_GET提供，不要求猜测。
- STATE/CABLE可能因带宽分开发送，用sample_id对应，不能混成伪同一时刻数据。
- 关键故障除事件外锁存于STATE，事件丢失也能恢复显示。

PARAM_SET允许热更新速度/加速度、Load阈值、滤波tau、alpha变化率和遥测频率；完整校验所有关联字段。
运行调节新增热参数 `tension_low=50`、`tension_high=70`、`tension_recover_low=55`、`tension_recover_high=65`，分别控制收紧/放松触发与恢复区间。`load_high=180` 独立控制持续高载暂停，`recover_low/high=40/80` 保留标定与高载恢复语义。校验新增链 `0 <= tension_low < tension_recover_low <= load_target <= tension_recover_high < tension_high <= load_high`。新增字段由 PARAM_GET 返回；缺少这些字段的固件仍采用旧行为。存储 schema 4 兼容 schema 1～3。
运行中降低速度采用减速过渡，不瞬间缩放已有速度；提高限制不跳变参考。
运行中变更Load规则时清除触发计时、保留补偿状态，用新恢复带判断后续调节。
几何尺寸、方向、Lfixed、控制频率、硬保护和工作区只允许停止时更新；更改几何/方向/Lfixed作废ZERO/标定。
非法值或base_rev不是当前版本，整组拒绝。PARAM_SAVE不自动发生，不允许滑块拖动触发Flash写入。


参数键和单位固定如下，名称在两端不得另起别名。表列`r/w`约定读写属性，`PARAM_SET`必须按属性拒绝而不是静默忽略：

- `热`：RUN/PAUSED中可改，属于严格白名单；
- `停`：只有停止状态可改；
- `派生`：由ZERO/标定/硬件生成，任何状态都不可写，只能由CAL_GET/STATE读取；
- `只读`：静态硬件或固件标识，任何状态都不可写。

| 键 | r/w | 单位/内容 |
|---|---|
| vmax_xy、amax_xy、vmax_yaw、amax_yaw | 热 | mm/s、mm/s²、°/s、°/s² |
| vmax_count、amax_count | 热 | counts/s、counts/s² |
| load_low、load_target、load_high、recover_low、recover_high | 热 | Load原始幅值 |
| filter_tau_ms、confirm_ms、settle_ms | 热 | ms |
| alpha_min、alpha_max、comp_step_frac | 热 | 有符号倍率（初版−1.5/1.5）、每秒（窗口内修正量占当前c的比例，见第4.3节） |
| comp_rate_counts、comp_max_counts | 热 | counts/s、counts（有符号补偿的绝对值上限） |
| telemetry_hz | 热 | Hz |
| learn_while_moving | 热 | 0/1，默认0 |
| control_hz、estimator_hz、learn_hz | 停 | Hz |
| run_radius_mm、run_yaw_limit_deg | 停 | 试验圆半径、对称yaw范围 |
| workspace_side_mm | 只读 | 原菱形边长，机械常量85 |
| model_R、model_r、model_h、model_L、yaw_radius、winch_radius | 停 | mm |
| length_sign、Lfixed | 停 | 四项斜杠数组，分别为±1和mm |
| hard_load、instant_load、hard_confirm_ms、feedback_age_ms | 停 | Load、Load、ms、ms |
| heartbeat_ms、target_ttl_ms | 停 | ms |
| mechanical_min、mechanical_max | 派生 | 四项绝对计数软限位；由有效ZERO和已验证行程生成，不可写 |
| home_vmax_xy、home_vmax_yaw、home_vmax_count | 停 | mm/s、°/s、counts/s |
| calibration_timeout_ms、recovery_timeout_ms | 停 | ms，标定初始30000、恢复初始55000（须满足固件计划第4.3节约束） |
| voltage_min、voltage_max、temperature_max、firmware_version | 只读 | 硬件/固件信息，前两项0.1V、温度°C |
| step_running、step_position | 只读 | 位于STATE，分别0/1、steps |

写入`派生`或`只读`键一律返回`ERR,<seq>,PARAM_SET,NOT_RUNNING`（或`INVALID_CONFIG`，两者取一并固定），不得静默忽略——否则上位机会以为自己改成功了。`PARAM_SET`还必须校验第4.3节的约束：`min(comp_step_frac*|c|, comp_rate_counts) * recovery_timeout_ms/1000 >= 100 counts` 且 `comp_max_counts/comp_rate_counts*1000*1.5 <= recovery_timeout_ms`，任一不满足整组拒绝。

PARAM_SET热更新允许项严格白名单；未列入热更新的键仅停止时可改或只读。检测到减少机械运行范围可能使当前姿态在范围外时，拒绝更新并返回CURRENT_POSE_OUTSIDE，而不是瞬间回到新范围。
PARAM_SAVE采用带schema_version、revision和校验的完整NVS参数记录；写入失败保留旧完整记录并返回SAVE_FAILED，启动读取失败使用默认参数并告警，绝不恢复ZERO。

### 8.4 错误码闭集（两端冻结，不得各起别名）

错误行格式固定为 `ERR,<seq>,<CMD>,<CODE>`，必要时追加 `,key=value` 说明字段。下列为**完整闭集**，实现和测试只能使用这些字符串；新增码必须先改本节、`docs/realtime_protocol_v2.md` 和共享案例，并同步推进`proto`版本号。

| CODE | 含义 |
|---|---|
| `UNKNOWN_COMMAND` | 不认识的命令（含已删除的INIT/MOVE/PAIR/JOG/DIAG） |
| `PARSE` | 行格式错误、字段数不对、空字段、额外字段 |
| `INVALID_NUMBER` | 数值不是有限数，或整数溢出 |
| `INVALID_TTL` | TTL越界（允许50～2000 ms） |
| `INVALID_CONFIG` | 参数整组校验失败（含第4.3节的恢复能力约束） |
| `OUT_OF_RANGE` | 目标或参数超出当前允许范围 |
| `NOT_READY` | 会话未就绪（HOMING/CALIBRATING/PAUSED之外的未启动态） |
| `NOT_RUNNING` | 当前状态不允许该操作 |
| `NOT_CALIBRATED` | 尚无有效标定（CAL_GET等） |
| `SEQ_CONFLICT` | 同seq不同内容的重发 |
| `BUSY` | 步进或离散动作正在进行 |
| `LINE_TOO_LONG` | 超出行长上限，整行丢弃 |
| `NO_FEEDBACK` | 反馈过期，无法执行需要位置的操作 |
| `SAVE_FAILED` | 参数写入NVS失败，旧记录保持不变 |
| `CURRENT_POSE_OUTSIDE` | 收紧范围会令当前姿态落在新范围外 |
| `FAULT_LATCHED` | 存在未清除的锁存故障 |
| `LIMIT` | 行程/速度/加速度约束无法满足 |

`ACK`的动作字段同样固定：`RECEIVED`、`ACCEPTED`、`APPLIED`、`STOPPED`、`REJECTED`。

### 8.5 接口契约案例

案例落入test/fixtures/rt_protocol_v2.jsonl，至少包括：

```json
{"input":"INIT,1\n","expect":"ERR,1,INIT,UNKNOWN_COMMAND"}
{"input":"TARGET,2,7,nan,0,0,250\n","expect":"ERR,2,TARGET,INVALID_NUMBER"}
{"input":"TARGET,3,7,0,0,0,0\n","expect":"ERR,3,TARGET,INVALID_TTL"}
{"input":"PARAM_SET,4,0,load_low=120,load_high=100\n","expect":"ERR,4,PARAM_SET,INVALID_CONFIG"}
```

还须覆盖粘包、分包、CRLF、超长行、乱序seq、STOP后旧会话、START重试、参数revision竞争。错误码精确字符串由协议文档和共享案例共同固定。
