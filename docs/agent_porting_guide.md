# Agent 接口移植清单

更新：2026-12-02。源项目：`C:/Users/admin/Documents/PlatformIO/Projects/RCM-endoholder`。下列源路径相对此目录。

目标是把现有上位机控制核心接入另一个 Agent 项目，板上继续运行 V2 实时固件。**不需要搬运 ESP32 运动学或舵机驱动到 Agent 端。** 对外约定见 [接口文档](agent_control_interface.md)，HTTP 与无 Qt 后台尚待实现。

## 1. 最小必须复制的 5 个文件

| 源文件 | 用途 | 复用范围 |
| --- | --- | --- |
| `tools/rt_gui/__init__.py` | 包初始化、版本常量 | 原样复制，导入无窗口/串口副作用 |
| `tools/rt_gui/protocol.py` | V2 编解码、数值校验、分包 | 原样复用 |
| `tools/rt_gui/models.py` | 位姿、参数规则、STATE/CABLE、标定、故障 | 原样复用；包含界面用模型但没有 Qt 依赖 |
| `tools/rt_gui/target_source.py` | ManualSource、TargetRunner | **必须复制**，Session 直接导入，只用手动目标也不能省略 |
| `tools/rt_gui/session.py` | 握手、会话、心跳、目标发送、超时 | 主体复用，补齐下文的接入边界 |

这五个文件仅依赖标准库，放在同一个包内，保留相对导入。只复制 session 和 protocol 不够。新包可以叫 `rcm_core`，外部改为 `from rcm_core.session import Session`；想少改测试也可保持包名 `rt_gui`。

## 2. 可选与参考文件

| 源文件 | 建议 | 注意 |
| --- | --- | --- |
| `tools/rt_gui/recording.py` | 建议 | 无 Qt；显式接入快照、事件、参数和标定。write_params/write_calibration 是同步写，应放在非串口线程 |
| `tools/rt_gui/mock_device.py` | 测试用 | MockDevice 无 Qt；MockLink 构造时导入 transport.FakePort，无 Qt 版本要改自己的 FakePort/泵 |
| `tools/rt_gui/transport.py` | 作为移植参考 | 顶层导入 PySide6，不能整文件当作纯串口库导入 |
| `test/fixtures/rt_protocol_v2.jsonl` | 建议 | 协议共享样例；迁移测试时修改其相对路径 |
| `docs/realtime_protocol_v2.md` | 建议 | 底层协议参考，实际参数以 PARAM_GET 为准 |
| `docs/load_pause_200_calibration_2026-12-02.md` | 建议 | 当前阈值和标定流程 |
| 本文与 `docs/agent_control_interface.md` | 交给接入者 | 现有边界和新增接口要求 |

不需复制 GUI 的 main.py、window.py、motion_panel.py、dashboard_widgets.py、parameters_panel.py、tension_panel.py、diagnostics_panel.py。不要复制 `.venv/`、`__pycache__/`、旧日志、`.pio/` 或整套 GUI requirements。

## 3. 推荐目标结构（待创建）

```text
agent-project/
├── rcm_core/
│   ├── __init__.py          # 复制
│   ├── protocol.py          # 复制
│   ├── models.py            # 复制
│   ├── target_source.py     # 复制
│   ├── session.py           # 复制并补齐接入边界
│   ├── recording.py         # 可选
│   └── mock_device.py       # 可选，MockLink 需适配
├── rcm_bridge/
│   ├── __init__.py          # 新增
│   ├── transport.py         # 抽取队列/串口，改标准线程
│   ├── controller.py        # 新增：动作、完成条件、超时、状态缓存
│   ├── api.py               # 新增：本机 HTTP / JSON 校验
│   └── __main__.py          # 新增：启动和关闭
├── tests/
│   ├── fixtures/rt_protocol_v2.jsonl
│   ├── test_protocol.py
│   ├── test_models.py
│   ├── test_session.py
│   └── ...                 # 其他移植测试及新增接口用例
├── requirements.txt
└── docs/
    ├── agent_control_interface.md
    └── agent_porting_guide.md
```

建议 Python 3.10+。纯核心仅标准库；串口后台安装 `pyserial>=3.5,<4`；HTTP 可用标准库 ThreadingHTTPServer，若目标项目已有 FastAPI 就复用它。测试安装 `pytest>=8,<9`。无 Qt 路径不需要 PySide6、pyqtgraph。

## 4. transport 移植方法

| 当前部分 | 处理 |
| --- | --- |
| Outbox | 保留有界普通队列、HB/TARGET 单槽覆盖与 STOP 优先级；由单线程拥有 |
| PortLike、SerialPort、异常类 | 抽出无 Qt 文件；保留有界读写，处理超时、拔出和短写；确保 serial 模块在异常处理作用域中可用 |
| CommsThread(QThread)、Signal | 替换为 threading.Thread、线程安全意图入口和事件队列 |
| FakePort | 可抽取供测试，不实例化原 GUI MockLink |
| DEBUG 二进制透传 | 第一版 HTTP 不开放，维修入口需要时再独立保留 |

串口线程唯一拥有 Session、Outbox 和串口。HTTP 线程只提交意图、读加锁快照，不能跨线程操作 Session 或直接写串口。事件回调快速入队，不运行 Agent 推理、网络请求、磁盘 flush 或阻塞等待。

正常收包保留 LineSplitter。JSON 转换可以借鉴 window.py 的 `_event_data()`，但不导入 window.py：dataclass 转 dict、集合转 list、无效位姿转 null，并拒绝 NaN/Inf 输出。

## 5. 必须补齐的适配

以下是新增后台的要求，**并非当前 GUI 已经全部具备**：

1. **动作关联。** Session.request 返回 bool，不返回句柄；新增公开提交结果（kind、seq、queued），或在串口线程发帧时可靠记录 seq。通过 ack/err/evt/snapshot 推进 operation。TARGET 和 STOP 不在普通 PendingReq 中，单独关联；内部 STATUS/PARAM_GET 不能串入用户动作结果。
2. **跨重连序号。** 当前 on_connected 把 seq 重置为 0；固件缓存最近 16 个离散命令且 HELLO 不清缓存。移植时注入序号分配器，重连延续；新进程预留并持久化新的序号区间，避免同一设备 boot 内复用本桥接器旧 seq。外部 GUI 使用另一套序号，交接也要测冲突，以新反馈确认动作；SEQ_CONFLICT 不自动重放运动。
3. **完整停止。** 当前 Outbox 的 STOP 清 TARGET，但不清普通队列；工作线程意图队列可能还留有 START/FEED。新增 STOP 屏障：优先识别 STOP，取消此前未执行的运动/参数写意图，清理对应串口待发项与重试账本，防止停后补发旧 START。
4. **连接与关闭。** open 成功不是握手成功，等 INFO、PARAM 完成和新鲜 STATE。CommsThread.disconnect 本身直接结束线程，不能照搬成“已停止设备”；新后台先停止并确认再关闭。异常断线返回停止未知，不伪造成功。
5. **目标生命周期。** move_to 刷新至完成/超时，成功后继续终点保持以保留 RUN 中的停稳补偿，超时则 STOP；target_set 检查上游接收期限，过期禁止旧目标继续续命。用单调时钟，不能依赖语言模型调用间隔。Session.clear_target 不清 ManualSource 内的值，过期至少同时关闭发送并清待发目标，不能只调 clear_target。
6. **参数事务。** 用 PARAM_SPECS、validate_param_relations 检查类型/范围、hot/stop 与关联关系；固件最终判断。PARAM_SET 基于回读 revision，成功后回读；PARAM_SAVE 单独显式调用。PARAM/CAL 导出串行化，包括 Session 自动刷新。
7. **数据有效性。** STATE 可能先到且没有 cable，再补同 sample_id 的完整快照；可缓存上一组 CABLE，但保留独立年龄与 fresh_mask，缺失不能补成有效 0。boot 变化后清旧标定缓存；/calibration 以当前 cal_valid 为准。
8. **输入校验。** 拒绝 NaN/Inf、bool 冒充整数、缺失字段、工作区外目标、重复 id 冲突。普通 API 不接受原始串口。底层 FEED steps=0 表示沿上次方向连续运行（初始正向），不是“不移动”，Agent 第一版拒绝；非零 steps 检查 int32 范围并排除 INT32_MIN。完整底层行为见 [硬件与电脑通信协议](hardware_pc_protocol.md)。

## 6. 测试清单

| 源测试 | 处理 |
| --- | --- |
| `tools/rt_gui/tests/test_protocol.py` | 改包导入后复用 |
| `tools/rt_gui/tests/test_models.py` | 改包导入后复用，同时带 mock_device 默认参数 |
| `tools/rt_gui/tests/test_session.py` | 自带假时钟与假 Outbox，可复用 |
| `tools/rt_gui/tests/test_target_source.py` | 改包导入后复用 |
| `tools/rt_gui/tests/test_mock_device.py` | 修改 fixture 路径后复用 MockDevice 用例 |
| `tools/rt_gui/tests/test_recording.py` | 保留记录器时迁移，提供其所需夹具 |
| `tools/rt_gui/tests/test_outbox.py` | 改为导入新无 Qt transport 的 Outbox |
| `tools/rt_gui/tests/test_firmware_contract.py` | 抽纯协议/数组/反馈用例；当前还导入 MainWindow/CommsThread，不能整文件算无 Qt 测试 |
| `test_integration_mock.py`、`test_window_integration.py`、UI 测试 | Qt 集成测试不直接搬；依据场景新写后台/API 测试 |

**不要原样复制 tests/conftest.py。** 当前文件加载时导入 PySide6 和 GUI 假控制器；新项目使用最小 pytest 配置，仅设置包路径及实际需要的无 Qt 夹具。

验收顺序：

1. 在没有 PySide6 的环境导入五个核心文件，验证依赖完整。
2. 假设备完成 HELLO → ZERO → START → READY → 目标 → PAUSED → STOP，等待期间 HB 继续。
3. API 重试不重复 FEED/START，超时不继续旧动作，流式断更不无限续命；STOP 后队列中的 START 不执行。
4. 重连不复用缓存结果，设备重启清 operation/session，参数 revision 冲突不静默覆盖。
5. 原始固件报文验证四路 `/` 分隔、STATE/CABLE 分批到达、无效位姿和年龄，用假时钟验证时序。
6. 实机先只读握手/参数/反馈，再由操作者安排设零、启动和小范围运动验收；确认 GUI 已释放串口。

## 7. 本次核对边界

清单基于源码 import 关系、Session/transport 方法、固件 V2 命令处理及现有测试核对。HTTP、无 Qt transport 与 controller 未创建，现有 GUI 测试不能证明新接口已验证。

本次已将五个核心文件复制到临时目录并改包名为 rcm_core，使用 Python `-I -S`（不加载 site-packages）验证全部导入成功；确认没有加载 Qt/pyserial，核对 TARGET 编码与工作区示例。文档中的 JSON 示例、相对链接和列出的源文件路径也已检查。这些检查证明复用清单可成立，不等于后台程序已实现。

移植到另一台电脑后，目标电脑仍需访问连接 ESP32 的串口。本机 HTTP 默认不接受远程请求。只有要改板端控制时才迁移整个 PlatformIO 工程，并继续使用 esp32s3_realtime；不能混用旧 MOVE/INIT 协议。
