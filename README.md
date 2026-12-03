# RCM-endoholder

ESP32-S3 四绳平台固件：四路 ST3032-C062 总线舵机联合控制平台 x/y 和原杆轴向 yaw，TB6612 步进轴独立进给。使用 PlatformIO + Arduino，FTServo 依赖固定为 2.0.0。

实时版本使用独立环境 `esp32s3_realtime`，入口为 `src/main_rt.cpp`。它采用协议 V2、ZERO 原位标零、START 回零标定和连续 TARGET，旧环境 `esp32s3_n8r8` 保留。新版使用说明、计划差异及台架待测项见 [实时版本交付记录](docs/realtime_bench_validation.md)，串口格式见 [协议 V2](docs/realtime_protocol_v2.md)，新增急停输入与指示灯见 [接线说明](docs/realtime_runtime.md)。桌面控制台位于 [tools/rt_gui](tools/rt_gui/README.md)，支持模拟设备、实时控制、张紧监视、参数编辑和日志回放。

默认构建环境现为 `esp32s3_realtime`。GUI 仅支持此环境的 V2 固件；旧环境对 `HELLO,<seq>` 返回 `ERR,UNKNOWN`，无法与 GUI 建立协议连接。仅更新电脑端代码不会更新板上固件，需要明确选择实时环境重新烧录。

```powershell
pio run -e esp32s3_realtime
pio test -e native_rt
```

完整的现有串口信息说明见 [硬件与电脑通信协议](docs/hardware_pc_protocol.md)：涵盖 15 条命令、9 类返回报文、全部状态/四路反馈字段、62 个参数键、事件和故障含义，并附握手及控制时序示例。

Agent 接入说明见 [接口文档](docs/agent_control_interface.md) 与 [移植文件清单](docs/agent_porting_guide.md)。文档定义了待实现的本机 HTTP 接口，并列出现有无 Qt 通信核心的复用与适配范围；当前尚无该 HTTP 服务程序。

下文原有流程及 INIT/MOVE 等命令属于旧环境，不能用于实时固件。

- [控制原理与项目说明](docs/proj_guide.md)：运动学、方向、配速、张紧和最低 Load 保持。
- [通信流程手册](docs/flow_manual.md)：命令、模式权限、ZERO、DEBUG 改 ID、诊断与错误处理。
- [XY + yaw 控制约定](docs/xy_yaw_control.md)：简化模型、连续绝对角度、START 零点与三自由度验收。
- [上下安装模型修正](docs/model_above_below_plane.md)：支持当前h>L尺寸，几何半径51.983 mm与菱形范围取交集。
- [运动报错加固说明](docs/motion_error_hardening.md)：丢包/超时解耦、停稳与过载判据、拒绝事件与落点纠正。
- [运行配置](include/project_config.h)：引脚、方向、速度、ZERO 预设、活动范围和保护阈值。

## 构建与测试

```powershell
pio run -e esp32s3_n8r8
pio test -e native
python -m unittest discover -s reference/kinematics/ideal_cable_model -p test_model.py
python -m unittest discover -s reference/kinematics/xy_yaw_model -p test_model.py
```

Windows 若 `pio` 不在 PATH，可用 `& "$env:USERPROFILE\.platformio\penv\Scripts\pio.exe"` 替代上述 `pio`。构建只生成固件，不自动烧录或运动。

## 目录

| 目录 | 内容 |
|---|---|
| `src/` | USB 命令处理、运动流程、舵机总线与步进驱动 |
| `include/` | 配置、共享消息、纯计算控制模块和驱动接口 |
| `test/` | 运动学、方向/速度换算、协议、张紧/保持和 ZERO 测试 |
| `docs/` | 当前项目说明、通信手册和引脚图 |
| `reference/kinematics/` | 原始机械资料、数学推导、Python 模型及对照数据 |
| `lib/` | TB6612 驱动芯片数据手册；FTServo 由 PlatformIO 获取 |
| `tools/rt_gui/` | Python/PySide6 桌面控制台、模拟设备和 GUI 回归测试 |

## 当前控制与接口

`MOVE <x_mm> <y_mm> <yaw_deg>` 的三个参数必填，旧二维命令返回 `ERR,MOVE,PARSE`。yaw 是绕倾斜后原杆自身轴线、相对最近一次成功 START 的连续绝对角度，范围 −270°..+270°，不做角度回绕或最短路转换；正角度为 1/3 收绳、2/4 放绳。

完成原 INIT/ZERO 流程后发送无参数 `START`。四路完整张紧至静态 Load≥50、模型估计有效并建立 yaw=0 后才返回 `OK,START`；准备中 MOVE 返回 `ERR,MOVE,NOT_READY`。MOVE 按“各放绳 30 counts → 一次到终点 → 静态 Load 50 张紧 → XY/yaw 验收”执行，必要时在带张力目标上最多纠正两次，并再次张紧。空闲停稳后同一路 Load<30 连续三次触发补紧，恢复至50，同时保持原位姿目标与 yaw 零点。XY、yaw 和四路模型残差容差分别为4 mm、4°、4 mm。

yaw/XY 均为编码器结合简化绳长模型的估计，没有真实角度传感器。MOVE 终点张紧、后台补紧和已就绪后的 STOP 不重新定零；再次成功 START 才重建 yaw=0。ZERO、INIT、STANDBY、DEBUG 会使 yaw 就绪状态失效。

当前活动空间边长为 **85 mm**，对角线沿 x/y 轴，判定 `abs(x)+abs(y) <= 85/sqrt(2)`。上电 ZERO 预设为 `{2190,2105,2820,2072}`；预设只加载参考，不自动归位，也不恢复舵机掉电丢失的多圈圈数。

当前速度换算按舵机相位 `0x7D` 的 `0.0146 rpm/单位`，yaw 规划上限默认30°/s。DIAG 增加独立 `YAW,ready=...,valid=...,deg=...,target=...` 行，仍读取至 `END`。改 ID 继续使用 DEBUG 原始帧；历史二维模型和推导保留在 `reference/kinematics/ideal_cable_model/`。
