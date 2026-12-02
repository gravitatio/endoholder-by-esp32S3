# RCM实时控制GUI实施计划

> 执行方式：使用 executing-plans 技能逐项落实，使用复选框记录进度。本文为GUI独立实施计划，不表示界面或固件已经实现。
> 日期：2026-12-01。项目根目录：C:/Users/admin/Documents/PlatformIO/Projects/RCM-endoholder。
> 依赖：[固件实施计划](2026-12-01-realtime-firmware-plan.md)第8节协议V2；该节是字段、命令和状态含义的唯一来源。

**目标：** 提供一个可独立开发和模拟运行的上位机，用于实时更新XY/yaw目标、修改参数、观察四路Load/补偿/轨迹和保存日志。

**架构：** 首版为一个Python桌面程序、两个功能页面，共享一个串口连接和通信工作线程。GUI只发送目标和参数，不执行运动学插补、预紧闭环或故障恢复算法；这些均由ESP32负责。通过假设备在固件完成前验证协议、交互和掉线行为。

**技术栈：** Python 3.11+、PySide6、pyqtgraph、pyserial、pytest、pytest-qt。目标平台先Windows，软件通信格式不依赖平台。

---

## 1. 范围和交付形态

### 1.1 首版两个页面

1. 运动控制：连接、ZERO、START、STOP、XY/yaw目标、路径显示、步进进给。
2. 张紧监视与调参：四路Load曲线、补偿量/比例、参数修改、标定结果、故障和日志。

两个页面在同一个程序中运行，并可拆出为同进程窗口；不能各自打开同一个COM口。

若之后需要两个独立进程，新增单一串口服务和本机IPC，两个前端通过服务通信。首版不预先实现IPC服务、不允许两个进程抢占COM，也不要求用户为使用GUI启动两个程序。

### 1.2 本版不做

- 上位机100/200 Hz闭环或每拍舵机控制。
- INIT按钮、旧MOVE完成握手、旧DIAG文本解析。
- 自动连接后START、自动重新ZERO、掉线重连自动恢复轨迹。
- 将Load标成N、将编码器估计显示为外部实测。
- 将目标流轨迹示例宣称为严格时间轨迹执行。
- 在GUI中开放任意舵机相位/EPROM修改；DEBUG仅用于明确的维护操作。

## 2. 与固件的接口

### 2.1 协议关系

正式协议落地于docs/realtime_protocol_v2.md，共享案例位于test/fixtures/rt_protocol_v2.jsonl。
GUI不另起同名不同义的字段或错误码。开发期间以固件计划第8节作为基线。

必要命令：

```text
HELLO,seq
ZERO,seq
START,seq
TARGET,seq,session,x,y,yaw,ttl_ms
HB,seq,session
STOP,seq
STATUS,seq
RESET,seq
TORQUE,seq,0
TORQUE,seq,1
FEED,seq,steps
PARAM_GET,seq
CAL_GET,seq
PARAM_SET,seq,base_rev,key=value,...
PARAM_SAVE,seq,revision
DEBUG,seq
```

- seq为uint32请求编号，正确处理回绕；session来自设备STARTING/READY，不能自行猜测。
- boot改变时清除本地会话、未完成请求和目标发送状态。
- TARGET默认20 Hz、TTL=250 ms；仅RUN/PAUSED且用户明确启用目标发送时发送。
- HB默认10 Hz，在有效HOMING/CALIBRATING/RUN/PAUSED会话内发送；无有效session时不发送伪心跳。
- **TARGET到期和设备心跳到期在固件侧后果不同**（固件计划第3.3节）：TARGET断流只让设备进入PAUSED并保留会话、ZERO、标定；只有HB断流才进入HOLD并作废会话，需要重新START。因此GUI暂停发送目标不需要也不应该发STOP，一次卡顿不会导致重新标定。
- 默认显示10 Hz设备遥测，绘图与遥测同频（可选20）；目标发送/心跳不受绘图卡顿影响。绘图频率高于数据率没有收益，只会白烧CPU。
- STATE/CABLE按sample_id关联，不把不同时间的字段拼成一帧。
- 遥测rx_seq、applied_seq分别表示收到目标和控制器采用，不表示真实到位。
- ACK,TARGET,RECEIVED不解除所有错误检查，后续ERR仍可对应同seq。
- 无效q_est、过期反馈用“无效/过期”显示，曲线断开，不以0补齐。
- RUN且load_pause=1时显示“高载减速/恢复调节”，目标仍可更新但参考暂不推进；仅设备在当前目标/HB有效并恢复负载后续跑。用户STOP优先，不由GUI自行判断负载正常后发START。

### 2.2 连接与重连

连接 → HELLO并核对proto=2 → PARAM_GET/STATUS → 有标定时CAL_GET → 显示设备状态。

- 版本不匹配时只允许查看原始消息和断开，禁止发送运动命令。
- `INFO`的`cap=`字段决定功能可用性：缺失的条目对应按钮置灰并给出原因，不能发出去再吃`UNKNOWN_COMMAND`。能力集变化（固件升级）按重新握手处理。
- COM口被占用时明确显示端口占用，不重复强行打开。
- 自动重连只重建链路和读状态，不重发ZERO/START/TARGET/FEED/PARAM_SAVE。
- 断开时立即停止本地目标发送；若链路仍可写，可先发送一次STOP，但界面不能声称设备已停止。
- 人工退出程序时请求STOP并作有限等待，然后关闭串口；仍未确认显示“停止未确认”。设备端心跳看门狗是独立兜底。
- 未收到有效状态超过500 ms，显示“设备状态过期”，关闭目标发送并优先尝试STOP，提示检查链路；不能让HB持续维持一个结果未知的运行状态。
- 新连接不加载上次磁盘保存的目标作为自动运动目标。

### 2.3 请求类别和拥塞

| 类别 | 排队与重试策略 |
|---|---|
| STOP | 独立最高优先级，丢弃本地待发TARGET；不能等普通请求ACK |
| TARGET | 单槽覆盖，过期即丢弃；不重发旧目标，不排成长队 |
| HB | 通信线程周期生成，独立于GUI绘制 |
| ZERO/START/RESET等离散动作 | 等待对应ACK/EVT；超时显示未知结果，按协议允许同seq同内容有限重试一次 |
| PARAM_SET | 基于revision整组更新，收到APPLIED后才更新生效值 |
| PARAM_SAVE | 用户明确点击保存到设备才发送；不得自动重试导致不必要写入 |
| STATUS/PARAM_GET | 有界队列，允许重复读取，不能饿死STOP/HB |

未确认离散动作不通过新seq盲目再执行。特别是START的ACK仅代表接收，真正就绪必须等READY或读取到对应session的RUN状态。
若事件丢失，通过STATUS恢复阶段显示；不因为没收到READY事件就再次执行START。

## 3. 页面设计与行为

### 3.1 公共顶栏

- 串口选择、刷新、连接/断开。
- 协议版本、设备boot、运行状态、反馈年龄、有效会话；PAUSED单独显示为“已暂停”，不能并入RUN或HOLD。
- 常驻STOP按钮，任何页面都可用；连接未知时按钮可尝试发送，但明确结果未确认。
- 显示“Load为PWM代理值；位姿为模型估计”，不占用主要操作区域。
- 故障栏显示原因、发生时间及是否需要重新ZERO，不把所有故障都笼统提示为“通信错误”。

### 3.2 运动控制页面

左侧为XY平面视图，显示：

- 设备返回的当前工作区，而不是GUI写死原51.98 mm边界。
- 目标点、参考轨迹、估计轨迹三种不同样式。
- 明确x/y单位mm；视图与硬件+x/+y方向一致。
- 光标拖动只更新最新目标；是否发送由“实时发送”开关控制。
- 轨迹显示只保留有限时间窗口，例如60 s；丢帧画断点，不连成伪运动轨迹。

右侧操作：

- x/y/yaw数值输入，yaw连续显示，不自动把270°换成−90°。
- “设置零点”：发送ZERO；提示用户已在物理零位，但不引入INIT向导。
- “开始”：发送START；显示回零、标定、就绪三个阶段。
- START完成时将本地目标初始化为设备当前参考，避免旧输入在启用发送时导致突然跳变。
- “实时发送”：只在RUN/PAUSED下启用，发送用户当前目标。关闭时**不发送STOP**——停止发TARGET即可，设备进入PAUSED并保留会话、ZERO和标定，再次开启从当前参考平滑继续；否则每次暂停都要付一次回零加标定。真正结束会话才用STOP按钮。
- “转矩开关”：仅停止状态可操作；关闭后的参考失效按固件状态显示。
- “清除故障”：发送RESET，成功后仍不自动开始。
- 步进区域：有符号步数、发送FEED、连续正向运行（steps=0）及STOP。连续运行按钮明确标注，状态显示步数，不换算未经标定的毫米。
- 不提供旧JOG/PAIR/INIT流程。

实时发送关闭、正在标定、HOLD、FAULT、DEBUG、设备状态过期时，拖动只能编辑本地值，不能暗中发TARGET。
PAUSED不属于上面这一列：它是目标断流的正常结果，会话仍然有效，重新发送TARGET即可恢复推进，界面应显示“已暂停（目标超时）”并允许直接继续，不提示重新START。
向设备发送前检查目标是否有限、是否在当前范围；固件仍需独立校验，不能把GUI限制当成唯一保护。
目标被拒绝时保留“请求值”和“实际采用值”的区别，不假装已经移动。

可提供三种测试目标源：手动、低速往返、圆形目标流。只有用户明确启动后发送，参数受设备当前工作区约束；停止目标源只停止发送TARGET（设备进入PAUSED），不发送STOP、不结束会话。
图上标注“目标流”，不保证每个圆上采样点都被实际经过。

### 3.3 张紧监视页面

四路卡片按ID1..4显示：

- 原始有符号Load、滤波幅值Load。
- 当前计数、目标计数、速度、反馈年龄。
- c0、当前补偿c、alpha、学习是否允许/冻结原因。
- 电压、温度、状态位及报警。
- 反馈无效时卡片灰显，保留最后值并显示年龄，不改成0。

Load曲线：

- 四路可单独开关，纵轴标注“Load（0.1% PWM）”。
- 20与100触发线、60目标线、55～65恢复带；全部来自设备当前参数。
- 超阈值与已触发调节用不同标记，避免把单次尖峰当成已经调节。
- 记录标定开始/结束、STOP、故障、参数生效时间为事件标记。
- 补偿曲线独立显示alpha和c，不把长度mm与Load混在同一纵轴。

标定结果表包括每路c0、保持目标g_cal、实际p_cal、Load均值、目标偏差、时间及标定版本。数据来自READY后的四条CAL行或CAL_GET，按cal_rev聚合；不与参数param_rev混用。
GUI只显示设备标定结果，不自行估计c0后上传，也不在后台自动修改比例。

### 3.4 参数面板

分两组显示，分组依据是是否允许运行中修改。**下表的权威来源是固件计划8.3节参数表的`r/w`列**，这里只是界面分组，两边不一致时以协议文档为准；`派生`和`只读`键不进入编辑区，只显示。

| 运行中可修改 | 停止时修改 |
|---|---|
| XY/yaw速度和加速度上限 | 几何尺寸、方向、Lfixed |
| Load低/高阈值、目标与恢复带 | 控制频率、硬保护阈值 |
| 滤波tau、确认时长、补偿调节速率（`comp_step_frac`） | 工作区和机械软限位 |
| 遥测频率 | 会使ZERO/标定失效的参数 |

- 展示“编辑值”与“设备生效值”；有未提交修改时明确标注。
- 点击“应用”生成一个PARAM_SET事务；GUI本地先校验，但以设备APPLIED/ERR为最终结果。
- Load关系校验：low<recover_low<=target<=recover_high<high，且全部在寄存器有效范围。
- revision冲突后重新读取配置，保留用户编辑值供对比，不覆盖别人的更改。
- 调整速度限制不会在GUI侧重算轨迹；设备负责平滑生效。
- “保存到设备”独立按钮，只有确认当前revision已生效后可用；滑块变化不触发Flash写。
- “导出参数/导入参数”使用本地JSON，含schema_version、时间及单位；导入只填编辑区，不自动应用或启动。
- 恢复默认值也只修改编辑区，必须显式应用。

### 3.5 DEBUG和原始日志

- DEBUG入口放在维护菜单，停止状态可用。
- 等待设备DEBUG_READY事件后切换原始透传视图，停止TARGET/HB/普通文本轮询。
- 保留HEX发送/接收和+++加换行退出；退出后重新HELLO/STATUS，显示ZERO已失效。
- 禁止自动发送历史HEX命令或自动修改舵机相位/EPROM。
- 原始日志允许复制与导出，但接收日志不能解释成可执行命令。

## 4. 软件结构

所有路径相对于项目根目录。GUI单独位于tools/rt_gui，不混入固件src。

| 文件 | 职责 |
|---|---|
| tools/rt_gui/__init__.py、main.py | 应用入口、命令行参数、模拟模式 |
| tools/rt_gui/protocol.py | 纯协议编码/解析，引用共享案例 |
| tools/rt_gui/models.py | 不可变状态快照、参数、故障和数据有效性 |
| tools/rt_gui/transport.py | 唯一串口拥有者、收发分帧、队列、优先级、目标覆盖 |
| tools/rt_gui/session.py | seq、boot/session、握手、离散请求及重连状态 |
| tools/rt_gui/target_source.py | 手动/往返/圆形目标源，受范围限制 |
| tools/rt_gui/window.py | 主窗口、连接栏、页面组合 |
| tools/rt_gui/motion_panel.py | 目标输入、XY图、生命周期和步进操作 |
| tools/rt_gui/tension_panel.py | Load/补偿图与标定数据 |
| tools/rt_gui/parameters_panel.py | 编辑/生效值、事务、revision及配置文件 |
| tools/rt_gui/diagnostics_panel.py | 故障详情、原始日志与DEBUG |
| tools/rt_gui/recording.py | 有界日志队列、CSV/JSON导出、落盘线程 |
| tools/rt_gui/mock_device.py | 固件未完成时的假协议设备，不宣称机械仿真准确 |
| tools/rt_gui/requirements.txt | 运行依赖 |
| tools/rt_gui/requirements-dev.txt | pytest、pytest-qt等测试依赖 |
| tools/rt_gui/README.md | 安装、启动、模拟模式、操作流程和日志说明 |
| tools/rt_gui/tests/test_*.py | 协议、会话、通信、页面和模拟集成测试 |

依赖方向：协议/模型无Qt依赖；transport不导入页面；session处理设备状态；页面只能提交意图并接收快照。
GUI线程不能调用阻塞read/write或sleep。串口工作线程拥有端口，其他线程不直接访问serial对象。
通信线程处理高优先级STOP和定时HB；日志独立线程，队列满时记丢弃数，不阻塞控制通信。
QWidget仅在GUI线程修改，跨线程通过Qt信号/槽发送不可变快照。

## 5. 时序与数据预算

| 工作 | 初始频率/限制 |
|---|---|
| TARGET发送 | 20 Hz，可选10/20/50，默认TTL250 ms |
| HB | 10 Hz |
| 设备遥测 | 10 Hz，可选20 |
| 图表刷新 | 与遥测同频，10 Hz（可选20），不高于数据率 |
| 状态过期判定 | 500 ms无有效状态，停本地目标并提示 |
| 串口读取 | 有界超时<=20 ms，支持分包/粘包 |
| 单次写入 | 有界write_timeout，超时后报告链路异常，不永远阻塞STOP |
| 图表窗口 | 60 s；限制点数并按显示分辨率降采样 |
| 日志队列 | 有界，溢出计数，磁盘慢不影响HB |
| 应用待发目标 | 长度1 |
| 普通命令队列 | 上限16，满时显示BUSY；STOP独立 |
| 设备输出预算 | 与固件一致8 KB/s，超出时降遥测，不挤占命令 |

USB CDC的115200通常是配置值，不直接等于USB物理吞吐，但仍按实际收发统计和设备预算控制。界面显示接收字节/s、丢帧、状态年龄，而不是只显示“已连接”。

STOP已经在发出的字节之后才能发送，不能撤回操作系统缓冲中的数据；单次发送有界、目标不积压，测量最终延迟。GUI STOP不是断电急停。

## 6. 日志和参数文件

每次用户开始记录创建独立目录，例如logs/2026-12-01_193000：

- metadata.json：应用版本、协议版本、设备boot、参数revision、初始参数、设备/主机时间对应关系。
- state.csv：主机接收单调时间、设备时间、sample_id、状态、目标/参考/估计、有效性、seq/session。
- cable.csv：同样的时间与sample_id，加四路位置/目标/速度/Load/alpha/c、fresh_mask。
- events.jsonl：完整ACK/ERR/EVT及参数变更、连接/掉线、日志溢出。
- calibration.json：设备回传的标定结果，只作记录，不用于掉电后自动恢复ZERO。

CSV每列有稳定名称和单位，原始数据与估计值分开。缺失值留空，不能补0或按GUI插值填造原始记录。
磁盘满/权限错误时停止记录并显示原因，运动状态不由日志线程改变。
离线回放只驱动显示，transport保持禁用，不能把历史TARGET重放到真实设备。

## 7. 开发和测试环境

实施时创建专用虚拟环境，不修改用户全局Python环境：

```powershell
Set-Location 'C:\Users\admin\Documents\PlatformIO\Projects\RCM-endoholder'
python -m venv tools/rt_gui/.venv
& tools/rt_gui/.venv/Scripts/python.exe -m pip install -r tools/rt_gui/requirements.txt -r tools/rt_gui/requirements-dev.txt
& tools/rt_gui/.venv/Scripts/python.exe -m tools.rt_gui.main --mock
& tools/rt_gui/.venv/Scripts/python.exe -m pytest tools/rt_gui/tests -q
```

requirements.txt初始范围：

```text
PySide6>=6.6,<7
pyqtgraph>=0.13,<0.15
pyserial>=3.5,<4
```

requirements-dev.txt：

```text
pytest>=8,<9
pytest-qt>=4.4,<5
```

安装与测试成功后记录实际解析到的版本，形成可复现锁定文件。计划本身不表示这些依赖已在当前机器安装。
不提交.venv、logs及个人COM配置；.gitignore仅增加GUI产物规则，不覆盖已有规则。

## 8. 实施任务

### 任务G0：协议与项目骨架

文件：tools/rt_gui/__init__.py、main.py、requirements*.txt、README.md；tools/rt_gui/tests/test_imports.py。

- [ ] 阅读固件计划第8节，使用共享协议案例，不从旧文档复制MOVE/INIT。
- [ ] 创建最小模块入口和依赖文件；主模块导入不能打开串口或发命令。
- [ ] 创建虚拟环境并记录依赖解析版本。
- [ ] 启动空窗口与--mock入口，不发送任何真实设备操作。
- [ ] 只提交GUI骨架与依赖说明，不提交虚拟环境。

运行：python -m pytest tools/rt_gui/tests/test_imports.py -q。
验收：导入无副作用；没有真实串口时也可进入模拟模式。

### 任务G1：纯协议与状态模型

文件：protocol.py、models.py；tests/test_protocol.py、test_models.py。

- [ ] 先建立共享案例测试，确认未知命令、NaN、TTL、CRLF、分包和超长消息处理。
- [ ] 实现命令编码、ACK/ERR/EVT/INFO/PARAM/CAL/END/STATE/CABLE解析和数组斜杠分隔。
- [ ] 保留未知字段以兼容遥测扩展，但必需字段缺失时该帧无效。
- [ ] 实现pose_valid、fresh_mask、sample_id、年龄和参数revision的状态表示。
- [ ] 运行测试并检查无效值不会变成0。

可直接使用的编码基准：

```python
from math import isfinite

def encode_target(seq, session, x, y, yaw, ttl_ms=250):
    if not (0 <= seq <= 0xFFFFFFFF and 0 <= session <= 0xFFFFFFFF):
        raise ValueError("invalid identity")
    if not all(isfinite(v) for v in (x, y, yaw)):
        raise ValueError("invalid number")
    if not 50 <= ttl_ms <= 2000:
        raise ValueError("invalid ttl")
    return f"TARGET,{seq},{session},{x:.3f},{y:.3f},{yaw:.3f},{ttl_ms}\n".encode("ascii")

assert encode_target(9, 7, 1, 2, 3) == b"TARGET,9,7,1.000,2.000,3.000,250\n"
```

运行：python -m pytest tools/rt_gui/tests/test_protocol.py tools/rt_gui/tests/test_models.py -q。

### 任务G2：串口工作线程和会话

文件：transport.py、session.py；tests/test_transport.py、test_session.py。

- [ ] 用假串口先测试“1000个目标只保留最新、STOP优先、HB不被绘图阻塞”。
- [ ] 实现唯一串口所有权、有限读写超时、单槽TARGET与普通命令队列。
- [ ] 实现HELLO握手、boot/session变化、START阶段追踪和离散动作同seq有限重试。
- [ ] 实现设备状态过期、断连、自动重连只读状态及关闭流程。
- [ ] 注入阻塞写、半包、端口占用、旧session和丢ACK，验证不会自动恢复运动。
- [ ] 运行测试，记录可控假时钟下的STOP与HB延迟。

运行：python -m pytest tools/rt_gui/tests/test_transport.py tools/rt_gui/tests/test_session.py -q。
验收：队列长度有界；重连后没有TARGET/START；START事件丢失可用STATUS恢复显示，不重启标定。

### 任务G3：模拟设备

文件：mock_device.py；tests/test_mock_device.py。

- [ ] 实现IDLE/HOMING/CALIBRATING/RUN/**PAUSED**/STOPPING/HOLD/FAULT/DEBUG协议状态和session变更，模拟RUN内load_pause、恢复和被STOP打断；TARGET超时只进PAUSED、HB超时才进HOLD，两条路径要分别可测。
- [ ] 支持可控Load数据、反馈过期、参数revision冲突、STOP后旧目标、boot重启和故障注入。
- [ ] 支持READY延迟、关键事件丢失但STATE可恢复、不同sample_id的遥测。
- [ ] 禁止模拟器伪称真实张力/机械响应；标签始终显示“模拟设备”。
- [ ] 完成无真实硬件的ZERO→START→TARGET→STOP→START会话测试。
- [ ] 增加**真机录制回放测试**：固件任务8产出的`test/fixtures/rt_device_trace.bin`，由transport按字节喂入，断言解析结果与录制时一致。模拟设备和固件是同一份规格的两个实现，很容易用同一个误解互相验证通过，真机字节流是唯一能打破这种循环的证据。

运行：python -m pytest tools/rt_gui/tests/test_mock_device.py -q。
验收：两端使用同一协议案例；模拟行为与固件定义一致，而不是为绕过GUI错误修改假设备。

### 任务G4：运动页面

文件：window.py、motion_panel.py、target_source.py；tests/test_motion_panel.py、test_target_source.py。

- [ ] 先测试各状态下按钮权限、无INIT、START未READY禁发目标。
- [ ] 实现XY/yaw编辑、目标/参考/估计区分及动态工作区显示。
- [ ] 实现ZERO/START/STOP、转矩、故障复位和独立FEED。
- [ ] 实现20 Hz最新目标发送与开关；START完成初始化为设备参考，防旧目标跳变。
- [ ] 实现明确启停的往返/圆形目标流，所有生成点检查当前范围。
- [ ] 用pytest-qt模拟拖动、输入非法值、窗口卡顿和STOP。
- [ ] 手动运行--mock验证视觉布局、坐标方向和高DPI下按钮可见。

运行：python -m pytest tools/rt_gui/tests/test_motion_panel.py tools/rt_gui/tests/test_target_source.py -q。
验收：拖动不是排队逐点；yaw连续；关闭发送后设备进入PAUSED而非HOLD，重新开启无需START；无效估计图形断开。

### 任务G5：监视与参数页面

文件：tension_panel.py、parameters_panel.py；tests/test_tension_panel.py、test_parameters_panel.py。

- [ ] 先测试Load=19、60、101、数据过期和调节冻结的不同显示。
- [ ] 实现四路曲线、20/100线、60线和55～65恢复带，读取设备参数而非固定标签。
- [ ] 实现补偿/alpha及标定结果表，保留单位和有效性。
- [ ] 实现编辑/生效值双状态、完整参数事务、revision冲突、导入/导出。
- [ ] 实现停止才能改的字段禁用，以及显式保存到设备。
- [ ] 测试设备拒绝参数时界面不显示“已生效”，图线仍使用实际配置。

运行：python -m pytest tools/rt_gui/tests/test_tension_panel.py tools/rt_gui/tests/test_parameters_panel.py -q。
验收：滑块操作不写Flash；更改设备参数后曲线阈值同步；GUI不自己改变alpha。

### 任务G6：诊断、记录和回放

文件：diagnostics_panel.py、recording.py；tests/test_diagnostics.py、test_recording.py。

- [ ] 先测试磁盘错误、日志队列满、缺失遥测、重启时间映射。
- [ ] 实现故障详情、事件时间线、原始消息和复制/导出。
- [ ] 实现有限日志队列与独立写线程，按第6节保存数据。
- [ ] 实现离线回放仅更新显示，断言此时没有串口发送。
- [ ] 实现DEBUG交接/退出过程，进入后停止正常TARGET/HB，退出后显示需要ZERO。
- [ ] 运行日志压力测试，确认不改变通信线程的HB/STOP行为。

运行：python -m pytest tools/rt_gui/tests/test_diagnostics.py tools/rt_gui/tests/test_recording.py -q。
验收：记录中可区分目标/参考/估计，能复核Load超限时alpha何时变化；无伪造补点。

### 任务G7：模拟全流程与界面验收

文件：tests/test_end_to_end.py；README.md。

- [ ] 覆盖连接→ZERO→START阶段→实时目标→参数修改→STOP。
- [ ] 覆盖掉线/重连、故障RESET、重启boot变化、旧session晚到和记录失败。
- [ ] 覆盖500 ms状态过期，显示未知状态而非“已停止”。
- [ ] 验证1000条目标突发、重绘压力和大日志下无旧目标队列。
- [ ] 运行全部GUI测试；手动检查两个页面及分离窗口在常用屏幕缩放下可操作。
- [ ] README写清依赖安装、--mock、真实连接、零点条件、STOP限制及数据目录。

运行：python -m pytest tools/rt_gui/tests -q。
验收：无真实设备也能演示完整流程；未经用户操作不会产生START/FEED或加载历史目标。

### 任务G8：真实固件联调与交付

文件：README.md；docs/realtime_bench_validation.md中的GUI联调记录。

- [ ] 先核对proto=2、参数revision和START/STOP状态，不直接播放轨迹。
- [ ] 验证ZERO→START，观察标定四路Load、c0和状态，不由GUI重算结果。
- [ ] 在固件默认小工作区低速更新目标，核对rx_seq/applied_seq和参考轨迹。
- [ ] 实测停止、目标TTL、HB超时、拔线、重连和软件关闭后的设备行为。
- [ ] 验证GUI调参实际下一拍生效，参数保存不包含ZERO多圈参考。
- [ ] 对比日志与设备快照，确认sample_id、Load单位和时间轴正确。
- [ ] 联调通过后锁定依赖，提供启动命令；可选打包exe在源码版稳定后另做，不作为首版先决条件。

验收：GUI只依赖协议V2；运动控制独立于绘图，设备掉线后不会自动续跑；记录能支撑固件频率和补偿试验。

## 9. 与固件计划的依赖顺序

| GUI工作 | 需要的固件成果 |
|---|---|
| G0～G3 | 协议契约与共享案例即可，无需实机 |
| G4～G7 | 使用模拟设备独立开发；协议变更同步更新两端案例 |
| G8 | 固件任务8完成、新版能在台架运行 |
| 频率/补偿/工作区最终结论 | 由固件任务10决定，GUI只展示和记录 |

建议先固化协议和共享案例，再分别实现固件纯核心与GUI模拟工作。是否使用并行代理由执行时明确决定，本计划不自动派发任务。

## 10. 最终交付清单

- [ ] tools/rt_gui完整源码、依赖文件和可运行--mock模式。
- [ ] 一个程序两个页面，单一串口所有权。
- [ ] 无INIT；ZERO直接标零，START显示回零/标定阶段。
- [ ] 目标可实时更新，不等待前一点结束。
- [ ] 暂停发送目标只让设备进入PAUSED并保留会话，恢复不触发重新标定；界面不会把PAUSED显示成停止或故障。
- [ ] Load/补偿/位置有效性、设备参数和故障清晰可见。
- [ ] 阈值20/60/100与恢复带55～65含义明确且来自设备生效配置。
- [ ] 参数原子应用、revision校验、显式Flash保存。
- [ ] 断线、重连、STOP和重启均不会自动恢复运动。
- [ ] 完整GUI测试结果、人工视觉检查和真实联调记录。
- [ ] 不将模拟成功当作设备安全/真实张力控制的证明。
