# 硬件与电脑通信协议说明

更新：2026-12-03；依据提交 `bbf3cb6` 的实时固件和电脑端源码核对。适用 `esp32s3_realtime`、`proto=2`。

本文说明**已经实现的 USB 串口协议**；[Agent 接口文档](agent_control_interface.md)中的 HTTP 接口仍待实现。旧固件的 INIT/MOVE/JOG/PAIR/DIAG 不适用。

## 1. 通信信息总览

| 方向 / 内容 | 数量 | 信息种类 |
| --- | --- | --- |
| 电脑→硬件命令 | 15条 | HELLO、ZERO、START、TARGET、HB、STOP、STATUS、RESET、TORQUE、FEED、PARAM_GET、CAL_GET、PARAM_SET、PARAM_SAVE、DEBUG |
| 硬件→电脑报文 | 9类 | INFO、ACK、ERR、EVT、STATE、CABLE、PARAM、CAL、END |
| EVT事件名称 | 10种 | STARTING、PHASE、READY、STOPPED、FAULT、FEED_DONE、FEED_ABORTED、DEBUG_READY、DEBUG_EXITED、PARAM_DEFAULTS |
| 运行状态 | 9种 | IDLE、HOMING、CALIBRATING、RUN、PAUSED、STOPPING、HOLD、FAULT、DEBUG |
| 参数导出 | 62个键 | 55个可写、7个只读或派生；另带参数版本rev |
| 命令拒绝码 | 实际使用16种 | 见ERR表；旧契约额外预留LIMIT，当前不作为ERR输出 |
| 锁存故障码 | 20种 + NONE | 与命令级ERR分开 |

通常电脑发TARGET/HB，硬件持续发STATE/CABLE；PARAM/CAL用于读取配置与标定，ACK/ERR/EVT用于确认请求及阶段变化。

## 2. 连接与编码

```mermaid
flowchart LR
    PC[电脑 GUI / 接口程序] <-->|USB Serial/JTAG：文本 V2| ESP[ESP32-S3]
    ESP <-->|UART 1 Mbps：飞特二进制协议| Servo[4个舵机 ID 1～4]
    ESP -->|GPIO相序| Stepper[TB6612步进电机]
```

电脑当前端口为COM16，按115200、8N1、无流控打开。端口名随电脑变化；原生USB Serial/JTAG的115200是电脑串口配置，不等同舵机总线速率，也不能直接用来计算USB实际吞吐量。GUI与接口程序不能同时打开同一串口。

正常模式下电脑只向ESP32发文本；舵机UART为1,000,000 baud，RX GPIO41、TX GPIO42，由ESP32管理。步进位置是软件累计步数，没有步进编码器反馈。

### 2.1 行规则

- 可打印ASCII，命令名大写，英文逗号分字段、英文点作小数点，LF（`\n`）结束，允许CRLF。命令中不附加中文、空格或注释。
- 请求一般为`COMMAND,seq,args`；返回一般为`TYPE,seq,...`，但STATE/CABLE第二字段是sample_id。
- 四项数组用`/`，如`load=60/58/62/61`；位姿用`x/y/yaw`；能力集合用`|`。
- `?`是未知/无效，不是0；无效位姿不可显示成原点。
- 固件接收器允许最多512字节正文，不计CR/LF。建议电脑保守限制为**整帧含换行不超过512字节**；现有Python编码函数不统一检查帧长，调用方需自行校验。设备输出正文上限1024字节，主机缓冲为换行留余量。
- 超长后丢弃整行直到LF。拒绝NaN/Inf、空字段、整数溢出、多余参数、数值尾部垃圾；允许科学计数法，参数键区分大小写。
- USB是字节流，一次read可为半行或多行；持续缓冲、按LF分帧。没有额外应用层CRC字段。

### 2.2 编号和时间

| 字段 | 类型及意义 |
| --- | --- |
| `seq` | uint32请求号，0～4294967295；建议普通请求从非零值开始、持续递增 |
| `boot` | uint32本次设备启动标识；改变后清旧会话/快照/未完成动作关联 |
| `session` | 每次受理START创建的uint32会话；0为无活动会话；TARGET/HB携带当前非零值 |
| `sample_id` | uint32快照号，同组STATE/CABLE相同；按控制拍增长，遥测降采样后可跳号 |
| `PARAM.rev` / `STATE.param_rev` | 参数版本，PARAM_SET成功后递增，用于防止旧配置覆盖 |
| `CAL.rev` | 标定版本，不能代替参数版本用于PARAM_SAVE |

设备`t_us`为上电后的单调微秒计时（uint64），不是北京时间/Unix时间。主机接收时间另记。

## 3. 电脑发送的全部命令

表中的seq/session/rev是占位符，实际用十进制整数。停止态指IDLE/HOLD；普通模式指未进入DEBUG原始透传。

| 格式 | 意义及条件 | 正常回应 / 后续信息 |
| --- | --- | --- |
| `HELLO,seq` | 查询版本、启动标识、会话、状态及能力，普通模式各状态可用 | INFO，无单独ACK |
| `ZERO,seq` | 停止态、反馈新鲜且静止；记录当前位置为(0,0,0)，清旧标定；不拉绳、不回零 | ACK APPLIED，随后zero_valid=1 |
| `START,seq` | 停止态、零点/总线有效且静止；当前位置须在接管范围；回零并重新张紧标定 | ACK ACCEPTED→STARTING→PHASE→READY，期间必须HB |
| `TARGET,seq,session,x,y,yaw,ttl_ms` | RUN/PAUSED发布最新绝对目标，mm/mm/°；ttl_ms必填，50～2000ms | ACK RECEIVED仅表示入邮箱，applied_seq表示已采用 |
| `HB,seq,session` | HOMING/CALIBRATING/RUN/PAUSED会话心跳，不刷新目标TTL | 正常无ACK，失败ERR |
| `STOP,seq` | 普通模式高优先级停止两类电机、作废会话；舵机停止后保持，不关闭力矩、不清故障 | ACK ACCEPTED；可能随后STOPPED，以新STATE确认 |
| `STATUS,seq` | 查询当前已发布快照，FAULT也可用 | ACK APPLIED，并尝试输出STATE/CABLE；无END，拥塞时快照可丢 |
| `RESET,seq` | FAULT且reset_allowed=1，清故障进入HOLD，不启动 | ACK APPLIED，新STATE确认 |
| `TORQUE,seq,0或1` | 0：关力矩、停止、清零点/标定，FAULT也可用；1：仅停止态、总线有效且静止，以实测位置接管开力矩 | ACK APPLIED，不自动标定 |
| `FEED,seq,steps` | RUN或PAUSED独立步进；正在进给则BUSY；int32但排除INT32_MIN | ACK ACCEPTED；有限步数完成FEED_DONE，中断FEED_ABORTED |
| `PARAM_GET,seq` | 查询全部参数，普通模式含FAULT可用 | 多行PARAM后END，无单独ACK |
| `CAL_GET,seq` | 读取最近有效标定，普通模式含FAULT可用；无标定则NOT_CALIBRATED | 4行CAL后END，无单独ACK |
| `PARAM_SET,seq,base_rev,key=value,...` | 基于当前revision整组原子更新，按热/停/几何权限校验，不自动保存 | ACK APPLIED,rev=新版本；整组失败则ERR |
| `PARAM_SAVE,seq,revision` | IDLE/HOLD将当前参数保存NVS，版本须匹配；不保存ZERO/标定/会话 | ACK APPLIED,rev=当前版本；失败SAVE_FAILED |
| `DEBUG,seq` | 停止态、反馈静止，将舵机总线交给电脑透传 | ACK ACCEPTED→DEBUG_READY，随后切换二进制 |

START的接管范围要求每路实测计数与当前补偿映射的零位目标相差不超过500 counts，且估算位姿在工作区内；它不是任意姿态都可用的长距离回零命令。

### 3.1 TARGET不是点动握手

新目标覆盖邮箱中未采用的旧点，固件每拍按速度、加速度和绳长约束推进参考，无需等前一个点运动完成。

- x/y/yaw是绝对值，不是增量。yaw不做最短路回绕，例如+170°到-170°是改变-340°。
- 目标须在运行圆、几何可达范围、菱形边界与yaw范围的交集；当前半径30mm、yaw±180°，(30,30)无效。
- TTL从固件接收时开始；重复/倒序seq不刷新TTL。
- ACK RECEIVED后仍可能有同seq的ERR：前者是接收线程入邮箱，后者是控制线程二次检查拒绝。
- **没有TARGET_DONE/MOVE_DONE事件。** applied_seq不代表舵机到位。主机自己结合参考/估算位姿、速度、有效性和持续时间判断完成。

### 3.2 FEED的特殊值

steps>0正向有限步数，steps<0反向有限步数。**steps=0是连续进给，不是停止；当前驱动保留上一次方向，初始为正向**。不能假设每次FEED,0都正向。连续进给没有正常FEED_DONE，通过STOP、关力矩、故障或会话停止终止。

当前固定约500 steps/s，没有独立步进速度通信参数。step_position/pos是累计软件步数，不是mm，也不证明没有失步。

## 4. 硬件返回的9类报文

| 前缀 | 格式 | 意义 |
| --- | --- | --- |
| `INFO` | `INFO,seq,proto=2,boot=...,session=...,state=...,cap=...` | HELLO查询结果 |
| `ACK` | `ACK,seq,CMD,ACTION[,rev=...]` | 收到/受理/应用，不统一等于动作完成 |
| `ERR` | `ERR,seq,CMD,CODE` | 该次命令被拒绝或未成功 |
| `EVT` | `EVT,seq,EVENT[,key=value,...]` | 阶段、完成、故障等通知 |
| `STATE` | `STATE,sample_id,key=value,...` | 机构及会话状态 |
| `CABLE` | `CABLE,sample_id,key=value,...` | 四路反馈、补偿及控制时序 |
| `PARAM` | `PARAM,seq,rev=...,key=value,...` | 参数快照的一部分 |
| `CAL` | `CAL,seq,rev=...,axis=...,c0_mm=...,...` | 一根绳的标定结果 |
| `END` | `END,seq` | PARAM_GET/CAL_GET导出结束，不是运动结束 |

INFO中proto=2是协议版本；当前cap为`TARGET|CAL_GET|PARAM|DEBUG|FEED|TORQUE|HB|STOP`，是能力标记，既非当前执行权限，也非完整命令枚举。

### 4.1 ACK的三个实际动作

| ACTION | 用于 | 含义 |
| --- | --- | --- |
| `RECEIVED` | TARGET | 已进入邮箱 |
| `ACCEPTED` | START、STOP、FEED、DEBUG | 已受理，继续看状态/事件 |
| `APPLIED` | ZERO、RESET、TORQUE、PARAM_SET、PARAM_SAVE、STATUS | 对应处理已应用；STATUS不保证快照送达 |

旧契约/解析器还允许ACK动作STOPPED/REJECTED，当前固件不这样发送：停止通知为EVT STOPPED，拒绝为ERR。

### 4.2 全部事件名称

| EVENT及附加字段 | 意义 |
| --- | --- |
| `STARTING,session=N` | 已建立会话N，立即开始HB |
| `PHASE,name=HOMING` | 慢速回零 |
| `PHASE,name=CALIBRATING` | 张紧标定；两种name属于同一种PHASE事件 |
| `READY,session=N` | 标定完成，可接目标；随后自动4行CAL |
| `STOPPED,reason=...` | 已进入HOLD；原本IDLE或仍FAULT不保证发送 |
| `FAULT,reason=CODE,axis=N` | 进入FAULT，axis=1～4，0为全局/未指定 |
| `FEED_DONE,pos=N` | 有限步进完成，pos为有符号累计步数 |
| `FEED_ABORTED,pos=N` | 步进中断 |
| `DEBUG_READY` | 可以开始原始二进制透传 |
| `DEBUG_EXITED` | 退出透传、重新接管总线，须重新ZERO |
| `PARAM_DEFAULTS` | 启动未成功加载有效已存参数，采用默认；首次启动也可能出现 |

STARTING/PHASE/READY与自动CAL使用START的seq；FEED事件使用FEED的seq；DEBUG_READY使用DEBUG的seq；DEBUG_EXITED/PARAM_DEFAULTS为0。FAULT在启动标定中可能带START的seq，运行中通常为0；STOPPED由停止来源决定seq，异步停止可为0。EVT第二字段不是session。

事件可能因拥塞丢失。丢READY可根据新会话RUN/PAUSED、cal_valid、CAL_GET恢复判断；FEED_DONE丢失时不能仅凭step_running=0断言成功，也可能是中断。

## 5. STATE全部字段

| 字段 | 类型/单位 | 意义 |
| --- | --- | --- |
| `sample_id` | uint32，第二字段 | 与同组CABLE配对 |
| `boot` | uint32 | 启动标识 |
| `session` | uint32 | 活动会话，0表示无 |
| `t_us` | uint64/µs | 设备单调时间 |
| `state` | 枚举 | 当前运行状态 |
| `zero_valid` | 0/1 | 零点有效 |
| `cal_valid` | 0/1 | 存在有效标定，可能是保留的上一轮结果，不单独证明本次START已完成 |
| `pose_valid` | 0/1 | q_est有效 |
| `rx_seq` | uint32 | 接收线程最近接纳入邮箱的TARGET序号，不是任意命令号 |
| `applied_seq` | uint32 | 控制器最近采用的TARGET序号，不代表到位 |
| `q_target` | x/y/yaw或? | 目标，mm/mm/°；无目标为? |
| `q_ref` | x/y/yaw或? | 规划参考，mm/mm/°；无ZERO为? |
| `q_est` | x/y/yaw或? | 编码器与模型估算位姿，mm/mm/°，不是外部传感器实测 |
| `heartbeat_age_ms` | uint64/ms | 距最近有效HB的年龄；无活动会话时不用于判运行健康 |
| `target_age_ms` | uint64/ms或? | 已采用目标的接收年龄；无目标为? |
| `paused` | 0/1 | 仅state==PAUSED，不涵盖高载暂停 |
| `param_rev` | uint32 | 当前参数版本 |
| `fault` | 枚举 | NONE或锁存故障码 |
| `fault_latched` | 0/1 | 是否FAULT |
| `reset_allowed` | 0/1 | 当前是否满足RESET条件 |
| `load_pause` | 0/1 | 高载暂停标记，可能仍state=RUN |
| `pause_reason` | 文本 | 暂停/停止原因，不能代替state/fault |
| `step_running` | 0/1 | 步进驱动正在执行 |
| `step_position` | int32/steps | 步进累计软件位置 |

q_est基于ZERO的几何估计，q_ref为运行参考。固件判断运行位姿误差时还加上标定时的位姿偏移；不能未经处理将两者差值当成外部绝对精度。标定位姿偏移当前未通过CAL直接导出。

### 5.1 状态与原因

| state | 意义 / 主机行为 |
| --- | --- |
| `IDLE` | 上电/调试退出空闲，可读取、设零、参数操作 |
| `HOMING` | 回零中，继续HB，不发TARGET |
| `CALIBRATING` | 标定中，继续HB，不发TARGET |
| `RUN` | 可接目标，也可能终点保持或高载暂停，不能等同正在运动 |
| `PAUSED` | 通常TARGET过期，冻结参考，会话保留，继续HB，新目标恢复RUN |
| `STOPPING` | 停止流程，等待参考和实测停稳 |
| `HOLD` | 停止保持、会话失效，再运动需START |
| `FAULT` | 故障锁存，条件满足后显式RESET |
| `DEBUG` | 原始透传，普通文本协议暂停 |

| pause_reason | 意义 |
| --- | --- |
| `NONE` | 无原因 |
| `TARGET` | 目标过期，通常PAUSED；高载暂停中目标过期则结束会话 |
| `HEARTBEAT` | 心跳过期，停止并作废会话 |
| `USER` | STOP请求 |
| `TORQUE` | 关力矩 |
| `DEBUG` | 进入透传 |
| `LOAD` | 高载暂停，参考减速停下等待恢复 |
| `LIMIT` | 规划约束无法满足，转入停止；不是当前ERR码 |

当前普通TARGET超时直接冻结近端参考并重置内部轨迹速度，不走与STOP相同的减速规划；不会停止已有FEED。需要明确停止两类电机时发送STOP。

## 6. CABLE全部字段

所有4项数组按舵机ID 1～4排列，用`/`分隔。

| 字段 | 单位/形状 | 意义 |
| --- | --- | --- |
| `sample_id` | uint32，第二字段 | 与STATE配对 |
| `p` | counts，4项 | 编码器位置，4096 counts/圈，有符号多圈值 |
| `goal` | counts，4项 | 控制器命令目标，不是独立舵机回执；IDLE时不保证已下发 |
| `speed` | 有符号寄存器值，4项 | 速度反馈，不直接等于rpm或counts/s |
| `signed_load` | 有符号Load，4项 | 带方向负载 |
| `load` | 非负Load，4项 | 原始负载幅值，不是N |
| `load_filtered` | 浮点Load，4项 | 滤波负载，在线调节/高载暂停使用 |
| `alpha` | 有符号倍率，4项 | 补偿倍率 |
| `comp_mm` | mm，4项 | 当前总绳长补偿，默认alpha×c0，不是总绳长 |
| `learn_state` | 枚举，4项 | MONITOR观察、TIGHTEN收紧请求、RELEASE放松请求 |
| `learn_allowed` | 0/1，4项 | 当前是否允许调节；TIGHTEN但此值0不代表正在收绳 |
| `freeze_reason` | 枚举，4项 | NONE/MOVING/ACCEL/STALE/MODE/LIMIT；当前主要输出NONE/MOVING/STALE/MODE，另两项保留 |
| `fresh_mask` | 0～15 | bit0～3对应本轮四路有效；15全部，5第1/3路 |
| `age_ms` | ms或?，4项 | 固件采样年龄，与主机接收年龄不同 |
| `voltage` | 0.1V，4项 | 122表示12.2V |
| `temp` | °C，4项 | 电机温度 |
| `status` | 原始状态值，4项 | 舵机反馈状态码/位值；任一路非零视为DEVICE，不是运行state枚举 |
| `moving` | 原始标志，4项 | 舵机移动反馈，单独不能证明机构停稳 |
| `read_us` | µs | 四路反馈读取耗时 |
| `calc_us` | µs | 控制计算及下发前检查耗时 |
| `write_us` | µs | 输出执行耗时 |
| `cycle_us` | µs | 控制周期工作耗时，不是配置周期1/control_hz |
| `max_cycle_us` | µs | 最大周期工作耗时 |
| `lateness_us` | µs | 本拍比计划晚开始的时间 |
| `deadline_miss` | 次 | 调度错过/跳过计数，增加不等同已锁存故障 |
| `estimator_us` | µs | 最近含正解的整个控制计算段耗时，不是正解独占耗时 |
| `max_estimator_us` | µs | 上述计算段最大耗时 |
| `telemetry_drop` | 次 | 成组STATE/CABLE因预算、缓冲或格式问题未入队次数，含STATUS请求尝试 |
| `event_drop` | 次 | 应答/事件丢弃统计，含步进事件队列丢弃 |
| `superseded` | 次 | 未采用TARGET被更新点覆盖次数，最新点模式下属于正常统计 |

当前舵机相位配置下`rpm≈speed×0.0146`、`counts/s≈speed×0.996693`；换型号/相位后需重新核对。

STATE/CABLE可分批到达。新STATE不应清空旧表格，也不能刷新旧CABLE接收时间；分别记录两种报文主机年龄。数据有效需结合fresh_mask、age_ms和主机年龄，fresh位无效时p/load可能是旧缓存。GUI默认500ms无STATE就标记过期并尝试STOP；固件feedback_age_ms默认30，两者不是一个超时。

默认遥测10Hz，可设20Hz；应答/事件/遥测共用约8000 bytes/s预算，拥塞会整组丢快照，实际频率可更低。sample_id跳号不能直接当通信故障。FAULT/HOLD中仍尽量更新Load，DEBUG中不发送常规遥测。

## 7. PARAM：全部参数键

PARAM_GET的多行PARAM具有同seq/rev，可与遥测交错；收到对应END才完整。导出捕获一致快照，同一时间只有一个PARAM/CAL导出任务，另一请求BUSY。

下表是**源码默认值，不是本次实机读取值**。已存Flash可能不同，以PARAM_GET为准。

权限：热=IDLE/HOLD/RUN/PAUSED可改；停=仅IDLE/HOLD；几何=仅IDLE/HOLD，实际变化清ZERO/标定。FAULT、HOMING、CALIBRATING不允许参数更新。只读查询在FAULT仍可用。

### 7.1 运动及调度（13键）

| 键 | 默认 | 权限 | 单位及意义 |
| --- | --- | --- | --- |
| `vmax_xy` | 30 | 热 | mm/s，XY合成速度上限 |
| `amax_xy` | 10 | 热 | mm/s²，XY加速度上限 |
| `vmax_yaw` | 60 | 热 | °/s，旋转速度上限 |
| `amax_yaw` | 20 | 热 | °/s²，旋转加速度上限 |
| `vmax_count` | 6826 | 热 | counts/s，每路计数速度上限，约100rpm |
| `amax_count` | 2000 | 热 | counts/s²，每路加速度上限 |
| `home_vmax_xy` | 2 | 停 | mm/s，回零上限，与运行上限取小值 |
| `home_vmax_yaw` | 5 | 停 | °/s，回零旋转上限 |
| `home_vmax_count` | 500 | 停 | counts/s，回零计数上限 |
| `control_hz` | 100 | 停 | Hz，普通构建50/100，200需编译开放 |
| `estimator_hz` | 20 | 停 | Hz，位姿估算，>0且≤control_hz |
| `learn_hz` | 20 | 停 | Hz，补偿提案，>0且≤control_hz |
| `telemetry_hz` | 10 | 热 | Hz，仅10/20，实际受输出预算限制 |

### 7.2 Load和补偿（22键）

| 键 | 默认 | 权限 | 单位及意义 |
| --- | --- | --- | --- |
| `load_low` | 20 | 热 | Load，兼容字段、参与参数校验，运行收紧已改用tension_low |
| `load_target` | 60 | 热 | Load，区间中心目标；改变它不会自动移动其他区间 |
| `load_high` | 200 | 热 | Load，滤波值>此值持续confirm_ms触发高载暂停 |
| `recover_low` | 40 | 热 | Load，标定/高载恢复下限 |
| `recover_high` | 80 | 热 | Load，标定/高载恢复上限 |
| `tension_low` | 50 | 热 | Load，运行收紧触发下限 |
| `tension_high` | 70 | 热 | Load，运行放松触发上限 |
| `tension_recover_low` | 55 | 热 | Load，运行停止调整的恢复带下限 |
| `tension_recover_high` | 65 | 热 | Load，运行恢复带上限 |
| `filter_tau_ms` | 100 | 热 | ms，一阶负载滤波时间常数 |
| `confirm_ms` | 200 | 热 | ms，运行越界/高载连续确认 |
| `settle_ms` | 100 | 热 | ms，普通静止确认；标定取它与calibration_settle_ms较大值 |
| `alpha_min` | -4 | 热 | 有符号补偿倍率下限 |
| `alpha_max` | 4 | 热 | 补偿倍率上限 |
| `comp_step_frac` | 0.1 | 热 | 每秒比例，以一次恢复窗口初始补偿幅度限制变化率 |
| `comp_rate_counts` | 10 | 热 | counts/s，补偿变化率另一个上限 |
| `comp_max_counts` | 350 | 热 | counts，总补偿幅值上限，标定净行程也受限 |
| `learn_while_moving` | 0 | 热 | 0/1，满足低速门控时允许运动中学习，默认停稳调节 |
| `hard_load` | 220 | 停 | Load，原始幅值≥此值持续hard_confirm_ms则故障 |
| `instant_load` | 300 | 停 | Load，原始幅值≥此值立即故障 |
| `hard_confirm_ms` | 30 | 停 | ms，持续硬过载确认 |
| `recovery_timeout_ms` | 55000 | 停 | ms，高载恢复最长期限及恢复能力校验预算 |

当前RT_LENGTH_RATIO=0，补偿alpha×c0，未开启随绳长线性缩放。alpha与c0都有符号，不能把alpha增加直接解释成每路都收紧。

### 7.3 标定和通信期限（10键）

| 键 | 默认 | 权限 | 单位及意义 |
| --- | --- | --- | --- |
| `calibration_timeout_ms` | 60000 | 停 | ms，总标定期限，粗/细各累计时间上限为其一半 |
| `calibration_xy_mm` | 5 | 停 | mm，标定X/Y各自容差，>0且≤20 |
| `calibration_yaw_deg` | 10 | 停 | °，标定角度容差，>0且≤45 |
| `calibration_settle_ms` | 250 | 停 | ms，连续静止确认，50～2000 |
| `calibration_wait_ms` | 2000 | 停 | ms，命令运动结束后最多等停稳多久，250～10000 |
| `calibration_speed_limit` | 100 | 停 | 速度寄存器值，标定静止幅值上限，0～1000 |
| `calibration_pos_counts` | 4 | 停 | counts，静止窗口内漂移容差，1～100 |
| `feedback_age_ms` | 30 | 停 | ms，反馈年龄限制，至少一个控制周期 |
| `heartbeat_ms` | 250 | 停 | ms，有效会话心跳期限 |
| `target_ttl_ms` | 250 | 停 | ms，保留配置字段，50～2000；**实际TTL取每条TARGET的ttl_ms，参数不覆盖命令值；GUI固定发250** |

### 7.4 工作区和几何（10键）

| 键 | 默认 | 权限 | 单位及意义 |
| --- | --- | --- | --- |
| `run_radius_mm` | 30 | 停 | mm，运行圆半径，不超过几何边界 |
| `run_yaw_limit_deg` | 180 | 停 | °，对称yaw范围，>0且≤270 |
| `model_R` | 68.9 | 几何 | mm，固定出绳点圆半径 |
| `model_r` | 16 | 几何 | mm，运动连接点圆半径 |
| `model_h` | 95.75 | 几何 | mm，支点至固定出绳平面高度 |
| `model_L` | 89 | 几何 | mm，支点至运动圆圆心距离 |
| `yaw_radius` | 7 | 几何 | mm，yaw绕绳有效半径 |
| `winch_radius` | 9 | 几何 | mm，卷筒半径，绳长/counts换算 |
| `length_sign` | -1/-1/-1/-1 | 几何 | 4项±1，计数/绳长方向，当前计数增加缩短绳长 |
| `Lfixed` | 0/0/0/0 | 几何 | mm，4项非负固定绳长，比例补偿使用；比例缩放当前关闭 |

### 7.5 只读或派生（7键）

| 键 | 当前值/形状 | 意义 |
| --- | --- | --- |
| `workspace_side_mm` | 85mm | 菱形边长，abs(x)+abs(y)≤85/√2 |
| `voltage_min` | 60 | 0.1V，即6.0V |
| `voltage_max` | 140 | 0.1V，即14.0V |
| `temperature_max` | 70 | °C，达到此值触发DEVICE |
| `firmware_version` | 2 | 硬编码版本标记，不是Git提交或唯一编译ID |
| `mechanical_min` | 4项counts或? | 有效ZERO下每路max(-30719,zero-4096) |
| `mechanical_max` | 4项counts或? | 有效ZERO下每路min(30719,zero+4096) |

无ZERO时机械边界为?。它们是软件计数范围，不是自动测量行程。只读键、未知键、重复键写入均INVALID_CONFIG。

### 7.6 原子更新和保存

```text
0 <= load_low < recover_low <= load_target <= recover_high < load_high < hard_load <= instant_load <= 1023
0 <= tension_low < tension_recover_low <= load_target <= tension_recover_high < tension_high <= load_high
```

load_high=200时hard_load不能仍为200，可同条命令设置200/220。还要满足正速度/加速度、模型、倍率、实际补偿、恢复预算等约束；单独每个字段在范围内不代表整组可用。calibration_wait_ms≥max(settle_ms,calibration_settle_ms)。

base_rev须与当前参数一致；成功revision加1，不匹配INVALID_CONFIG。已设零但位姿无效时可能NOT_READY；收紧范围/改几何令当前位姿在范围外则CURRENT_POSE_OUTSIDE。几何实际变化作废ZERO/标定，普通阈值变化不自动ZERO。

PARAM_SAVE ACK在NVS保存完成后返回；PARAM_GET只证明内存值。保存不恢复掉电后的多圈参考，不自动重新标定。存储版本兼容规则由固件处理，不是上位机通过firmware_version=2就能判断所有新增参数存在。

## 8. CAL标定信息

```text
CAL,71,rev=1,axis=1,c0_mm=1,g_cal=2072,p_cal=2050,load=60,t_us=123000
```

| 字段 | 意义 |
| --- | --- |
| `seq` | CAL_GET的seq，自动报告则START的seq |
| `rev` | 标定版本 |
| `axis` | 1～4 |
| `c0_mm` | 有符号补偿基准，最终命令目标相对ZERO差值换算为mm |
| `g_cal` | 标定结束命令目标counts |
| `p_cal` | 标定结束编码器反馈counts |
| `load` | 完成窗口平均负载，不是当前实时Load |
| `t_us` | 标定完成的设备时间µs |

位置误差=g_cal-p_cal。内部标定估算位姿没有通过CAL直接导出。按rev/axis汇总四路，不能混不同版本。CAL_GET有END；READY后自动4行CAL**没有END**，缺失可再查询。实时监视用CABLE.load/load_filtered，不用CAL.load。

## 9. ERR命令错误

ERR通常仅说明该请求未成功，设备可能仍正常运行；是否锁存故障看STATE.fault_latched。

| CODE | 主要含义 |
| --- | --- |
| `UNKNOWN_COMMAND` | 未知命令，含带合法seq的旧INIT/MOVE/JOG/PAIR/DIAG |
| `PARSE` | 格式/字段数/空字段/字符非法 |
| `INVALID_NUMBER` | NaN/Inf、溢出或数值格式非法 |
| `INVALID_TTL` | TARGET TTL不在50～2000 |
| `INVALID_CONFIG` | revision、未知/重复/只读键、关联约束或实验频率不允许 |
| `OUT_OF_RANGE` | 目标/START接管范围、TORQUE取值、FEED整数限制不符 |
| `NOT_READY` | 零点/总线/位姿未就绪、HB过期、TARGET重复/倒序/过期或本拍撤销等，结合CMD判断 |
| `NOT_RUNNING` | 状态或session不允许，准备阶段发TARGET也可能得到此码 |
| `NOT_CALIBRATED` | CAL_GET无有效标定，首次连接时不算链路失败 |
| `SEQ_CONFLICT` | 缓存中同seq对应另一原文 |
| `BUSY` | 已有步进、队列/导出任务忙、机构未静止或控制拍不宜接管 |
| `LINE_TOO_LONG` | 整行过长已丢弃 |
| `NO_FEEDBACK` | 命令所需新鲜反馈不可用 |
| `SAVE_FAILED` | NVS保存失败 |
| `CURRENT_POSE_OUTSIDE` | 新范围/几何不容纳当前位姿 |
| `FAULT_LATCHED` | 锁存故障禁止该动作 |

旧契约保留LIMIT，当前实际为pause_reason/STOPPED.reason=LIMIT。行级错误无法还原请求号时发`ERR,0,?,PARSE`或`ERR,0,?,LINE_TOO_LONG`。

## 10. FAULT系统故障

EVT即时通知，STATE持续报告。NONE无故障。进入FAULT作废session并停止步进，根据反馈条件尝试保持舵机；reset_allowed是当前设备条件，不是授权标记。

| 故障码 | 当前主要判断/意义 |
| --- | --- |
| `FEEDBACK_LOST` | 活动状态反馈缺失或年龄过限，默认30ms |
| `HARD_LOAD` | 原始Load≥220连续30ms，或≥300立即触发 |
| `DEVICE` | 舵机status非零、电压<6V或>14V、温度≥70°C |
| `COUNT_JUMP` | 位置跳变>max(500,vmax_count×采样间隔×4+10)，清ZERO/标定 |
| `COUNT_LIMIT` | 超±30719、相对ZERO行程限制或输出计数限制 |
| `TRACKING` | 命令-反馈误差相对标定误差增量>100counts持续100ms |
| `MODEL` | 运动学/位姿估计/补偿比例计算无效 |
| `POSE_ERROR` | RUN/PAUSED相对参考加标定偏移，XY合成误差>4mm或yaw>4°持续200ms |
| `COMP_LIMIT` | 所需补偿碰到alpha或总counts上限，不能继续按要求方向调整 |
| `RECALIBRATE` | 补偿基准过小等使倍率调节不可用 |
| `CAL_TIMEOUT` | 标定总时限或粗/细阶段累计时限超出 |
| `CAL_STEPS` | 某路粗调480counts或细调60counts预算不足，收放都扣除 |
| `CAL_TRAVEL` | 标定目标相对ZERO达到补偿行程/计数边界 |
| `CAL_POSE` | 标定位姿超容差或无符合预测限制的调整 |
| `CAL_SETTLE` | 命令运动结束后未在等待期限内连续静止，默认2000ms |
| `LOAD_RECOVERY_TIMEOUT` | 高载暂停后超过恢复期限，默认55s |
| `DEADLINE` | 活动状态连续多拍错过截止，控制器按连续3拍异常触发 |
| `ESTOP` | 硬件急停输入；当前台架编译RT_ESTOP_ENABLED=0，不读取GPIO4 |
| `BUS_CONFIG` | 总线初始化/配置未就绪 |
| `WRITE_FAILED` | 总线目标/力矩输出失败 |

以上阈值可调项以PARAM_GET为准。reset_allowed=1后显式RESET，只进入HOLD，不START。是否重新ZERO看zero_valid及故障来源；GUI可能建议重新设零，不等于固件所有相应故障都自动清ZERO。

高载暂停不是HARD_LOAD：前者看滤波Load>load_high持续confirm_ms，保留会话且可能RUN；后者看原始Load并锁存。恢复高载暂停要求有效目标、参考/实测静止、触发通道回recover区间及各路学习状态回MONITOR。二者并行，快速升载可能直接故障。

## 11. 握手及调用时序示例

以下仅示意顺序，不是可一次性粘贴的运动脚本。编号为示例值，真实程序使用实际回包；设备可在中间穿插遥测。

### 11.1 延迟连接也能握手

```text
PC> HELLO,1
DEV> INFO,1,proto=2,boot=123,session=0,state=IDLE,cap=TARGET|CAL_GET|PARAM|DEBUG|FEED|TORQUE|HB|STOP
PC> PARAM_GET,2
DEV> PARAM,2,rev=3,vmax_xy=30,vmax_yaw=60,load_high=200,hard_load=220
DEV> END,2
PC> CAL_GET,3
DEV> ERR,3,CAL_GET,NOT_CALIBRATED
PC> STATUS,4
DEV> ACK,4,STATUS,APPLIED
```

PARAM行是节选，真实程序收齐到END。再以新鲜STATE判断连接状态；不等待开机打印，连接成功、设零、启动READY是三件事。

### 11.2 设零、启动、连续目标

人工放置物理零位后：

```text
PC> ZERO,10
DEV> ACK,10,ZERO,APPLIED
PC> START,11
DEV> ACK,11,START,ACCEPTED
DEV> EVT,11,STARTING,session=7
DEV> EVT,11,PHASE,name=HOMING
PC> HB,12,7
DEV> EVT,11,PHASE,name=CALIBRATING
PC> HB,13,7
DEV> EVT,11,READY,session=7
DEV> CAL,11,rev=1,axis=1,c0_mm=1,g_cal=2072,p_cal=2050,load=60,t_us=123000
PC> TARGET,14,7,5,0,10,250
DEV> ACK,14,TARGET,RECEIVED
PC> HB,15,7
PC> TARGET,16,7,6,0,10,250
DEV> ACK,16,TARGET,RECEIVED
```

标定期间后台持续约10Hz HB，示例仅列两条；实际还发另3行CAL。START ACK等待约1s量级，而标定可持续数十秒，不可混用超时。

推荐TARGET 20Hz、HB 10Hz，固件控制100Hz，三者独立。即使目标不变也用新seq刷新，维持目标和RUN停稳补偿；停止TARGET通常PAUSED且停止运行补偿学习。STOP/心跳超时结束会话，必须新START。

### 11.3 停止与参数保存

```text
PC> STOP,30
DEV> ACK,30,STOP,ACCEPTED
DEV> EVT,30,STOPPED,reason=USER
PC> PARAM_SET,31,3,load_high=200,hard_load=220
DEV> ACK,31,PARAM_SET,APPLIED,rev=4
PC> PARAM_GET,32
DEV> PARAM,32,rev=4,load_high=200,hard_load=220
DEV> END,32
PC> PARAM_SAVE,33,4
DEV> ACK,33,PARAM_SAVE,APPLIED,rev=4
```

先以STATE确认停止态，revision换成实际回读值。回读核对再保存。PARAM_GET/CAL_GET不能并发，不用密集STATUS代替遥测。

### 11.4 DEBUG透传

```text
PC> DEBUG,40
DEV> ACK,40,DEBUG,ACCEPTED
DEV> EVT,40,DEBUG_READY
```

收到DEBUG_READY后改发飞特二进制字节，不是字符串“FF FF ...”，不自动加LF。普通HELLO/STOP文本此时不按V2解析，不能用来退出。退出发`2B 2B 2B 0A`（`+++\n`），相邻转义字节间隔<100ms。收到`EVT,0,DEBUG_EXITED`恢复普通协议，重新HELLO/STATUS和ZERO。

## 12. 重试与接入注意

- START/ZERO/STOP/RESET/TORQUE/FEED/PARAM_SET/PARAM_SAVE/DEBUG使用16项离散应答缓存；同seq同原文返回已有ACK/ERR，不重复执行；仍在执行时不重复入队。缓存不是完整EVT/CAL历史，也不是永久去重。
- 同seq不同原文返回SEQ_CONFLICT，参数顺序/数字格式不同也算不同。HELLO/STATUS/PARAM_GET/CAL_GET/TARGET/HB不使用此缓存。
- TARGET序号按uint32半区间比较：差值1～2³¹-1算更新，支持回绕；跨boot/session不复用旧状态关联。
- HELLO不清缓存。现GUI on_connected从seq=0重新分配，移植独立后台应改为跨重连继续分配，避免撞同boot缓存。
- 现GUI普通请求通常等1s，PARAM_GET/CAL_GET/PARAM_SAVE等1.5s；一般同seq同内容最多重试一次，STOP/PARAM_SAVE/DEBUG不自动重试。这是电脑策略，不是固件动作期限。
- 超时不证明动作未发生；START/FEED/保存结果未知时，不直接换seq重做，先查询状态/结果。
- 新的停止动作使用新seq；重发旧STOP可能只收到缓存ACK。电脑同时清除待发旧运动意图，避免STOP后又发旧START。
- 退出程序前显式停止、确认状态，再释放串口；关闭串口不是STOP。语言模型推理、GUI/HTTP、文件写入不能阻塞心跳线程。

## 13. 实现来源与验证边界

| 源码 | 对应内容 |
| --- | --- |
| [protocol.cpp](../src/rt/protocol.cpp) | 命令、解析、去重 |
| [runtime.cpp](../src/rt/runtime.cpp) | USB、应答、事件、参数导出 |
| [telemetry.cpp](../src/rt/telemetry.cpp) | STATE/CABLE/CAL字段 |
| [config.cpp](../src/rt/config.cpp) | 参数键/权限/校验 |
| [types.h](../include/rt/types.h) | 默认值与枚举 |
| [controller.cpp](../src/rt/controller.cpp) | 状态权限、TTL、停止、控制流程 |
| [safety.cpp](../src/rt/safety.cpp) | 反馈、负载及设备故障 |
| [stepper.cpp](../src/stepper.cpp) | FEED方向、步数和事件 |
| [protocol.py](../tools/rt_gui/protocol.py) | 电脑编解码/分帧 |
| [session.py](../tools/rt_gui/session.py) | 电脑握手/心跳/目标/重试 |

本文按当前源码核对；未连接串口、改变固件或执行运动。字段覆盖与示例用离线检查验证，不代表新实机时序/机械精度验收。协议扩展需同步更新文档、电脑解析器和共享用例。
