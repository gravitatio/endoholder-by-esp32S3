# Agent 控制接口文档

更新：2026-12-02。适用固件：`esp32s3_realtime`，串口协议 V2（`proto=2`）。

**实现状态：固件和 Python 会话核心已存在；本文的 HTTP 服务、动作管理器和无 Qt 后台程序尚未实现。** HTTP 示例是后续实现的契约，当前项目不能直接启动这些端点。本次交付是文档，复制文件见 [移植清单](agent_porting_guide.md)。

现有 USB 串口全部命令、返回字段和错误含义见 [硬件与电脑通信协议](hardware_pc_protocol.md)（2026-12-03 按源码核对）。

## 1. 推荐架构

采用一个常驻 Python 接口程序独占串口，Agent 通过本机 HTTP 提交动作和读取反馈。默认约定 `http://127.0.0.1:8765/v1`，使用 UTF-8 JSON，第一版只监听本机。

```mermaid
flowchart LR
    A[Agent / Python / CLI] -->|HTTP JSON| B[动作管理与状态缓存]
    B -->|线程安全意图队列| C[常驻串口线程]
    C --> D[Session + protocol + models]
    D <-->|协议 V2| E[ESP32-S3]
    E --> F[运动学、插值、张紧、舵机、步进]
    C -->|快照和事件| B
```

| 方案 | 取舍 |
| --- | --- |
| **常驻程序 + 本机 HTTP，推荐** | 不要求 Agent 使用 Python；一次请求结束后仍维护心跳、反馈和动作；容易包装成 Agent tool |
| 直接嵌入 Python Session | 适合同一长期运行的 Python 进程；调用方自己管理线程、定时和结束条件 |
| 每次单独打开串口发一行 | 无法持续维护心跳和目标流，不作为运动接口方案 |

Agent 提供绝对目标 `(x_mm,y_mm,yaw_deg)`。固件继续负责速度、加速度、绳长运动学和插值；Agent 不逐拍控制四个舵机。GUI 与接口程序不能同时占用 COM16：交接时先停止运动，再释放串口。重连不自动设零、启动、恢复旧目标或保存参数。

## 2. 坐标与当前配置

- XY 单位 mm，yaw 单位 °，均为机构坐标系的绝对目标。yaw 不做最短路回绕，从 +170° 到 -170° 是改变 -340°。
- 上电后先人工把机构放到物理零位，再显式 ZERO。ZERO 只记录参考，不运动；START 才回零并张紧。见 [标定流程](load_pause_200_calibration_2026-12-02.md)。
- XY 同时满足 `hypot(x,y)<=run_radius_mm` 和 `abs(x)+abs(y)<=workspace_side_mm/sqrt(2)`；当前半径 30 mm，因此 `(30,30)` 无效。yaw 当前 ±180°。
- 当前运行上限：XY 30 mm/s、yaw 60°/s、舵机 6826 counts/s（约 100 rpm）。实际运动还受加速度、运动学和补偿限制。
- Load 是舵机寄存器读数，不是牛顿。当前标定带 40～80；运行调节阈值 50/70、恢复带 55～65；高载暂停 200、持续过载 220、瞬时过载 300。
- **所有实际限制以连接后的 PARAM_GET 为准。连接时不把本机默认值写回设备。**
- `q_target` 是已接纳目标，`q_ref` 是规划参考，`q_est` 是编码器与模型的估算位姿。没有外部位置传感器，三者分别返回。

## 3. 后台时序

| 项目 | 第一版约定 |
| --- | --- |
| 串口 | 可配置；本机当前 COM16，115200 baud |
| 串口循环 | 目标每 5～10 ms 一次，单次读等待不超过 20 ms，写入超时有界 |
| HB | 默认 10 Hz；HOMING、CALIBRATING、RUN、PAUSED 都发送；周期必须小于设备 heartbeat_ms |
| TARGET | 默认 20 Hz，只保留最新目标，不排队补发旧目标 |
| 固件 TARGET TTL | 当前 Session 固定发送 250 ms；每个刷新帧使用新 seq |
| 控制 / 遥测 | 当前 100 Hz / 10 Hz，HTTP 查询不会提高遥测采样率 |
| STATE 过期 | 主机接收年龄 >500 ms，停目标流、禁止新运动请求并尝试 STOP |

语言模型推理、HTTP 请求、日志落盘和等待动作完成不能阻塞串口循环。普通运行中暂停目标发送但继续 HB，会在 TTL 过期后冻结当前参考、重置内部轨迹速度并进入 PAUSED，不走 STOP 的减速规划；已有 FEED 不会因此停止。高载暂停期间目标过期则结束会话。停止 HB 也会使会话失效，不能替代正常暂停。

接收使用 `LineSplitter` 拼接分包，不能把一次 read 当作一帧。出站优先级保留 `STOP > 普通命令 > HB > TARGET`，普通命令限流，避免查询挤占心跳。HTTP 查询读缓存，不每次向设备发送 STATUS。

## 4. HTTP 契约（待实现）

### 4.1 查询

| 方法与路径 | 返回 |
| --- | --- |
| `GET /v1/status` | 连接、设备 STATE、最近完整四路反馈及各自年龄 |
| `GET /v1/params` | 完整参数及 revision；未取得时 available=false |
| `GET /v1/calibration` | 当前有效标定；未标定时 available=false |
| `GET /v1/operations/{id}` | 对应动作进度、完成证据或失败原因 |

读取不引发运动。断开后可以显示缓存，但必须标记 connected=false、stale=true，不能当作当前有效反馈。

params 返回 `available,revision,values,host_age_ms`，其中 values 使用原协议参数键名；calibration 返回 `available,boot,session,revision,axes`，axes 按轴 1～4 排序，每项为 `axis,c0_mm,g_cal,p_cal,load,t_us`。available=false 时，revision 为 null、values/axes 为空；缓存存在但已失效不能返回 available=true。

### 4.2 提交动作

统一入口 `POST /v1/commands`：

```json
{"id":"move-0001","command":"move_to","args":{"x_mm":5.0,"y_mm":0.0,"yaw_deg":10.0,"timeout_ms":30000}}
```

受理返回 HTTP 202：

```json
{"id":"move-0001","status":"queued","operation_url":"/v1/operations/move-0001"}
```

查询操作的结果示例：

```json
{"id":"move-0001","command":"move_to","status":"succeeded","boot":123456,"session":7,"device_seq":105,"result":{"completion":"reference_reached"},"error":null}
```

status 为 `queued/running/succeeded/failed/cancelled`。入队、串口 ACK 和动作完成分开：Session.request 的 True 只表示入队，START 的 ACK ACCEPTED 只表示开始回零标定。

请求 id 在一次服务实例中唯一。记录存在时，同 id 同内容返回已有操作，不重复执行；同 id 不同内容返回 409 ID_CONFLICT。第一版保留最近 4096 条已结束记录，活动操作不驱逐；查询旧记录返回 404 OPERATION_UNKNOWN。**记录过期或服务重启后不保证 id 去重，客户端不能自动重发结果未知的动作。** 每次服务启动产生新的 instance_id，重启不恢复未完成动作。

参数非法返回 HTTP 400；状态不允许、端口占用、并发冲突返回 409；没有可用连接返回 503。受理后发生故障则操作变为 failed，查询该操作仍返回 HTTP 200。

没有单列 timeout_ms 的动作，接口等待上限为 5 s；读缓存的 GET 不等待串口。STOP/断开等超时必须返回停止状态未知，不能写成 succeeded。下表只列各命令特有 args；id 和 command 是必填，args 默认为空对象，未知命令或字段拒绝。

### 4.3 命令表

这些是 HTTP command 名称，不是新增固件命令。

| command | args | 前提及完成条件 |
| --- | --- | --- |
| `connect` | port；baud=115200 | open → HELLO/INFO proto=2 → PARAM 完成 → 新鲜 STATE；默认 5 s 超时 |
| `disconnect` | 无 | 有活动会话/步进先 STOP；确认停止或报告停止未知后关闭串口，不自动松力矩 |
| `zero` | 无 | IDLE/HOLD、反馈有效且静止；ACK APPLIED 后收到新的 zero_valid=true |
| `start` | timeout_ms=90000，范围 1000～120000 | IDLE/HOLD、zero_valid；等新会话 READY 与有效 RUN/PAUSED、cal_valid；不能仅凭 ACK 成功 |
| `move_to` | x_mm,y_mm,yaw_deg；timeout_ms=30000，范围 100～120000 | 已标定 RUN/PAUSED；后台刷新同一目标至规划到点或超时 |
| `target_set` | x_mm,y_mm,yaw_deg；valid_for_ms=250，范围 50～2000 | 流式跟踪，最新目标覆盖旧目标；成功仅表示固件已接纳，不表示到点 |
| `pause` | 无 | RUN/PAUSED 且无活动 FEED；关闭目标流、继续 HB，等 PAUSED；取消未完成 move_to |
| `stop` | 无 | 高优先级，停止两类电机并作废会话；确认停止，保留锁存故障 |
| `reset` | 无 | FAULT 且 reset_allowed；ACK 后进入 HOLD；不自动 START |
| `torque` | on：布尔值 | 开启仅停止态；关闭会停止并清除零点/标定；以 ACK APPLIED 和新状态为依据 |
| `feed` | steps：非零整数；timeout_ms 必填，范围 100～120000 | 接口层限定 RUN、无活动步进（固件本身也允许 PAUSED）；等待对应 FEED_DONE；超时 STOP；第一版拒绝 steps=0 |
| `params_set` | base_rev、values 对象 | 整组校验并按 hot/stop 权限提交；ACK 后回读 revision 和字段 |
| `params_save` | revision | IDLE/HOLD，显式保存，等 APPLIED；禁止目标更新时自动保存 |

第一版不向普通 Agent 暴露 DEBUG 或任意原始串口写入，维修透传另作入口。

一次最多一个回零/标定或有限目标移动动作；重复 START/move_to 返回 BUSY，不排队。move_to 可接管流式目标；move_to 活动时 target_set 返回 BUSY；流式模式中的 target_set 相互覆盖。模式切换清理旧发送槽。FEED 可与平台运动并行，但同一时刻只有一个 FEED；STOP 同时取消它们。

pause 不停止独立步进，所以有活动 FEED 时拒绝 pause，调用方改用 STOP。动作超时取消运动意图并提交 STOP，在结果记录 stop_confirmed；不能返回超时后仍继续后台执行旧目标。

### 4.4 有限移动与实时目标

**move_to 适合 Agent 的低频决策。** Agent 调用一次，后台按 20 Hz 刷新目标、维护 HB；HTTP 立即返回 id，Agent 轮询结果。成功后进入终点保持，继续刷新同一个终点与 HB，让设备保持 RUN 并继续停稳张紧补偿，直到收到新目标、pause、stop 或 disconnect。下一次移动复用当前标定，不自动 STOP/START。

终点保持是有限移动的明确后续行为，Agent 暂时不发请求仍继续保持；若要中断这个行为，显式 pause 或 stop。pause 进入 PAUSED 后，现有固件不会继续 RUN 模式的补偿学习；需要持续张紧调节时使用终点保持。move_to 超时/故障不进入终点保持，按失败处理。

第一版完成语义为 `reference_reached`，建议条件：同 boot/session 中 applied_seq 对应本操作的目标、q_target 与请求一致；q_ref 距目标 XY≤0.05 mm、yaw≤0.1°，在新鲜且不同 sample_id 的 STATE 上连续满足至少 300 ms；无故障、无 load_pause。超过 500 ms 的数据间断不能算连续。结果带 q_ref、q_est 及其有效性，**规划参考到点不等于已验证的真实物理精度**。

**target_set 适合视觉/轨迹控制程序。** 后台只在“最近一次 HTTP 目标仍有效”时刷新该点；valid_for_ms 从 HTTP 接收的单调时钟计时，过期停止刷新并清旧目标。固件此后还可能在最后一帧 250 ms TTL 内继续推进参考；普通目标过期后冻结参考，机械停止还取决于舵机跟随，因此 API 有效期不是立即刹停时间。

不能只依靠固件 TTL：后台无限重发失去上游更新的目标，会让它永不过期。这一上游期限需要新增，现有 GUI 的实时跟随目标没有此策略。

被新点覆盖且尚未接纳的旧 target_set 操作标记 cancelled/SUPERSEDED。START 后必须等新会话有效快照完成目标初始化，再受理移动，避免 Session 的 target_seeded 覆盖刚提交的目标。

## 5. 状态格式和有效性

下面是字段示例，不是实机数据；无效位姿返回 null，不能变成假零点。

```json
{
  "api_version":1,"instance_id":"bridge-example","connected":true,"port":"COM16","proto":2,"control_mode":"moving",
  "state_age_ms":22,"stale":false,
  "device":{
    "boot":123456,"session":7,"state":"RUN","sample_id":100,"t_us":1000000,"param_rev":3,
    "zero_valid":true,"cal_valid":true,"pose_valid":true,"rx_seq":104,"applied_seq":104,
    "q_target":{"x_mm":5,"y_mm":0,"yaw_deg":10},
    "q_ref":{"x_mm":4,"y_mm":0,"yaw_deg":8},
    "q_est":{"x_mm":3.8,"y_mm":0.2,"yaw_deg":7.9},
    "fault":"NONE","fault_latched":false,"reset_allowed":false,
    "paused":false,"load_pause":false,"pause_reason":"NONE","step_running":false,"step_position":0
  },
  "cable":{
    "sample_id":100,"host_age_ms":20,"stale":false,"fresh_mask":15,"age_ms":[0,0,0,0],
    "load":[60,58,62,61],"load_filtered":[59.5,58.5,62.5,61.5],
    "position_counts":[2000,2001,2002,2003],"speed_raw":[0,0,0,0],
    "alpha":[1,1,1,1],"comp_mm":[0.2,0.2,0.2,0.2]
  }
}
```

- 四路数组按轴 1～4 排列。fresh_mask=15 只说明该 CABLE 样本四路有效，仍须结合主机接收年龄。
- STATE/CABLE 分批到达，可保留最近完整 CABLE，但保留其独立 sample_id、接收时间和 stale 标记；不能因收到新 STATE 而刷新旧 CABLE 年龄。断线或 boot 改变后清关联缓存。
- state_age_ms、cable.host_age_ms 是主机年龄，CABLE age_ms 是固件侧采样年龄；缺失/未知用 null，不能混用。
- speed_raw 是寄存器值，不是 rpm。若公开电压，命名 voltage_raw（0.1 V）或明确换算 voltage_v。
- load_pause=true 时仍可能报告 RUN，不能仅凭 state 判断运动正常。
- control_mode 是桥接层目标策略：idle/moving/holding/streaming/paused/disconnected，不替代固件 state。move_to 成功为 holding；target_set 为 streaming，并受上游有效期约束。

## 6. 握手、完成和故障

连接时主动 HELLO，不依赖开机打印，所以不要求上电与连接同步。INFO 后先 PARAM_GET，等 END 再 CAL_GET；固件只有一个多行导出任务，不能并发。未标定时 CAL_GET 的 NOT_CALIBRATED 是正常状态，不算连接失败。

显式 START 后收到 STARTING/session，后台立即发 HB，不等下一个 STATE，更不能等 READY。READY 后结合新会话有效状态；事件丢失可用已观察到的新会话 RUN/PAUSED 恢复判断，不能用旧会话数据。连接时若已有活动会话，关闭目标发送，先显式 STOP 再新 START，不自动恢复旧目标。

| 操作 | 完成证据 |
| --- | --- |
| START | 新会话有效 RUN/PAUSED、cal_valid，配合 READY 或状态恢复 |
| TARGET | target_set 看 applied_seq；move_to 另看参考到点；ACK RECEIVED 不代表执行完成 |
| FEED | 对应 seq 的 FEED_DONE；FEED_ABORTED 为取消；事件丢失报告结果未知，不仅凭 step_running=false 判成功 |
| STOP | 新鲜停止状态 HOLD/IDLE，或仍锁存 FAULT，且 step_running=false；STOPPED 为辅助证据；不宣称外部测量意义上的静止 |
| PARAM_SET | 回读完整新 revision 和字段，浮点按编码精度比较 |
| PARAM_SAVE | APPLIED 表示保存成功；普通 PARAM_GET 不能独立证明已落 Flash |

HB 通常没有成功 ACK。TARGET 不在 Session 普通请求账本中，桥接层要跟踪发出的 seq 与对应操作。STOP 同样不能靠普通 request_done 结束。

失败操作的 error 至少包含 source（bridge/device）、code、message、device_seq、boot、session、stop_confirmed。保留固件原码 NOT_READY、BUSY、OUT_OF_RANGE、INVALID_CONFIG、FAULT_LATCHED 等；本机可用 PORT_BUSY、PROTO_MISMATCH、STALE、TIMEOUT、DEVICE_REBOOT、SUPERSEDED。

断线、boot 改变或故障时停目标流并结束相关操作，不自动 RESET/ZERO/START。RESET 只清故障，是否需要重新 ZERO 看新状态与故障类型。

普通串口请求沿用“同 seq、同内容、最多重试一次”；STOP、PARAM_SAVE、DEBUG 不自动重试。API id 与串口 seq 是不同层。不要超时后换新 seq 重做 START/FEED/PARAM_SAVE；结果不确定时如实返回未知并读取状态。

## 7. 调用样例（待接口实现后使用）

下面只展示 API 形状，不是当前可运行的控制脚本。每个依赖动作之间轮询 operation，确认 succeeded 后再继续。

```powershell
$base = 'http://127.0.0.1:8765/v1'
$body = @{id='connect-01'; command='connect'; args=@{port='COM16'}} | ConvertTo-Json -Depth 5
Invoke-RestMethod -Method Post -Uri "$base/commands" -ContentType 'application/json' -Body $body
Invoke-RestMethod -Uri "$base/operations/connect-01"
Invoke-RestMethod -Uri "$base/status"
```

后续 POST 请求体（每行一个独立请求，不能不等待结果就批量发送）：

```jsonl
{"id":"zero-01","command":"zero","args":{}}
{"id":"start-01","command":"start","args":{"timeout_ms":90000}}
{"id":"move-01","command":"move_to","args":{"x_mm":5,"y_mm":0,"yaw_deg":10,"timeout_ms":30000}}
{"id":"stop-01","command":"stop","args":{}}
{"id":"disconnect-01","command":"disconnect","args":{}}
```

参数更新先读当前 revision，替换下面的示例 3；完成后按回读的**新 revision** 单独 params_save，不硬编码下一版本：

```json
{"id":"param-01","command":"params_set","args":{"base_rev":3,"values":{"load_high":200,"hard_load":220}}}
```

Agent 的“移动到点”工具提交 move_to、轮询 operation，然后把 reference_reached、q_ref、q_est、fault 返回给 Agent；等待工具的线程不承担串口 HB/TARGET 定时。

## 8. 已有 Python 方法对照

这些方法已存在于 `tools/rt_gui/session.py`，要求由同一个串口工作线程调用：

| 需求 | 当前入口 |
| --- | --- |
| 连接 / 清理 | `Session.on_connected()` / `on_disconnected(reason)` |
| 收一行 / 推进定时 | `on_line(text)` / `tick()` |
| 设零、启动、停止、复位 | `request("ZERO" / "START" / "STOP" / "RESET")` |
| 目标位置 | `set_target(x,y,yaw)`，按策略 `set_target_enabled(True)` |
| 暂停目标流 | `set_target_enabled(False)`，心跳继续 |
| 进给 / 力矩 | `request("FEED",steps=n)` / `request("TORQUE",on=False)` |
| 更新 / 保存参数 | `request("PARAM_SET",base_rev=rev,assignments=values)` / `request("PARAM_SAVE",revision=rev)` |
| 事件 | 构造时传 `emit(kind,payload)`，监听 info/params/snapshot/ack/err/evt/request_done/request_timeout/fault/reboot 等 |

set_target 仅更新本地目标；不是阻塞式运动函数。`request("HELLO")` 不是公开分支，初始 HELLO 由 on_connected 自动发送。

## 9. 验收边界

实现后验证：延迟连接可握手；START 等待标定时 HB 不间断；move_to 后 Agent 不再发请求仍能完成；流式断更不会无限重发旧点；STOP 清旧运动意图；参数更新回读和保存；CABLE 缺失时不伪造零值；断线、重启、seq 重连和故障不会重放运动。

模拟验证只证明协议与后台时序，物理精度、负载变化另做实机验收。本次文档编写未连接设备、修改设备参数或执行运动。
