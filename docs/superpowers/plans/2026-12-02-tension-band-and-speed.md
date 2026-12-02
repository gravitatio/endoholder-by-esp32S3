# 运行张紧区间拆分与速度核对实施计划

> 本会话按已获确认的方案直接执行，使用 executing-plans 与 test-driven-development 技能逐项验证。

**目标：** 静止后的运行张紧围绕 Load 60 调整，保留独立的标定与高载保护；核对速度单位、当前限制和日志实测速度。

**架构：** 在 Params 和参数导出表末尾追加 `tension_low=50`、`tension_high=70`、`tension_recover_low=55`、`tension_recover_high=65`。Compensation 对常规调整与 `load_high=180` 的暂停保护分别计时。启动标定继续使用原 `recover_low/high=40/80`。Flash schema 升到 4，兼容 1～3，保留旧字段，新区间围绕已有 load_target 初始化。

**技术栈：** PlatformIO / ESP32-S3 / C++17 / PySide6 / pytest。

## 1. 固件行为与持久化

- [x] 在 `test/test_rt_compensation/test_rt_compensation.cpp` 先验证：45 持续 200 ms 开始收紧，54 保持收紧，55 退出；75 开始放松但 highMask=0，66 保持放松，65 退出；181 单独触发 highMask。旧代码应在 45 未收紧处失败。
- [x] 修改 `include/rt/types.h`、`include/rt/compensation.h`、`src/rt/compensation.cpp`。滤波、调整速率、倍率范围和运动门控保持当前实现；过期反馈同时清除常规及高载确认计时。
- [x] 修改 `src/rt/config.cpp`，追加四个 Hot 参数，校验 `0 <= tension_low < tension_recover_low <= load_target <= tension_recover_high < tension_high <= load_high`。
- [x] 修改 `src/rt/params_store.cpp`，schema=4；旧 schema 的长度差分别为 10/7/4 个字。旧 target 的新半带宽取 `min(10, target/2, (load_high-target)/2)`，内带宽为其一半，避免覆盖旧用户参数或使合法旧配置失效。
- [x] 在 `test/test_rt_params/test_rt_params.cpp` 验证新字段事务、错误边界、保存回读和 schema 1/2/3 迁移；在控制器测试确认 75 只请求补偿、181 才暂停，以及标定仍接受 40～80。

## 2. GUI 与说明

- [x] 同步 `tools/rt_gui/models.py`、`mock_device.py` 中的新默认字段，添加与固件一致的关联校验。参数弹窗清楚区分运行触发/恢复、标定恢复和高载暂停。
- [x] 首页 `dashboard_widgets.py` 优先显示新运行阈值及独立高载线；未提供新字段的旧固件使用旧阈值回退，避免显示尚未生效的新设置。旧张紧组件同步该回退规则。
- [x] GUI 回归覆盖新区间校验、旧固件回退及曲线参考线。
- [x] 在 README 和协议文档记录使用方法与升级要求，不将历史日志数据改成新参数。

## 3. 速度核对与交付

- [x] 读取用户提供的公开内存表：确认相位 BIT2、速度指令与反馈单位、寄存器上限、0 的含义及出厂最大速度限制。
- [x] 从最新 params/state/cable 记录计算 XY 参考速度、编码器速度和补偿速率，区分软件限制与电机物理能力。速度本轮只分析，不自动提高。
- [x] 执行 `pio test -e native_rt`、`python -m pytest tools/rt_gui/tests -q`、`pio run -e esp32s3_realtime`，检查日志、产物及串口状态。串口可用时读取停止状态后按授权完成升级与回读；不可用时明确说明未烧录。
