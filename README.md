# RCM-endoholder

ESP32-S3 四绳平台固件：四路 ST3032-C062 总线舵机控制平台 x/y，TB6612 步进轴独立进给。使用 PlatformIO + Arduino，FTServo 依赖固定为 2.0.0。

- [控制原理与项目说明](docs/proj_guide.md)：运动学、方向、配速、张紧和最低 Load 保持。
- [通信流程手册](docs/flow_manual.md)：命令、模式权限、ZERO、DEBUG 改 ID、诊断与错误处理。
- [运动报错加固说明](docs/motion_error_hardening.md)：丢包/超时解耦、停稳与过载判据、拒绝事件与落点纠正。
- [运行配置](include/project_config.h)：引脚、方向、速度、ZERO 预设、活动范围和保护阈值。

## 构建与测试

```powershell
pio run -e esp32s3_n8r8
pio test -e native
python -m unittest discover -s reference/kinematics/ideal_cable_model -p test_model.py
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

## 当前控制与接口

MOVE 按“各放绳 30 counts → 连续到终点 → 静态 Load 张紧”执行。START 空闲停稳后，Load 低于 30 连续三次触发补紧，恢复目标 50。具体完成条件、超时和限制以通信手册及配置为准。

当前活动空间边长为 **85 mm**，对角线沿 x/y 轴，判定 `abs(x)+abs(y) <= 85/sqrt(2)`。上电 ZERO 预设为 `{290,816,853,3634}`；预设只加载参考，不自动归位，也不恢复舵机掉电丢失的多圈圈数。

2026-11-26 清理了失效联调脚本、旧独立 ID 示例、历史开发计划与检查点清单。改 ID 仍使用 DEBUG 原始帧。诊断取消重复的 `BUS bad` 和旧分段 `seg` 字段；命令、TIMEOUT_1..4、位置/Load 阈值及运动流程保持现有语义。历史文件可从 Git 记录查阅。
