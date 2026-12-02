# 反馈解码与界面闪烁修复（2026-12-02）

用户现象：GUI 四路电机表为空并闪烁，START 后四个电机持续放绳。

## 固件根因

`include/servo_feedback.h` 原来使用局部 lambda `word` 读取两个小端字节，随后调用 `word(0)`、`word(2)`、`word(4)`。Arduino.h 定义了 `#define word(...) makeWord(__VA_ARGS__)`，因此实机编译时这些调用变成 `makeWord(0/2/4)`，返回常数偏移，而非总线反馈数据。纯 native 测试没有引入 Arduino 宏，未暴露这个问题。

修复前 COM16 现场原始遥测正好是：

```text
p=0/0/0/0,speed=2/2/2/2,signed_load=4/4/4/4,load=4/4/4/4,fresh_mask=15
```

电压、温度与总线有效位仍正常，所以仅检查 fresh_mask 无法识别这种解码错误。错误位置会污染 ZERO 与 START 的当前位置/回零依据；错误低负载还会让标定持续判断张力不足。这是确定的异常运动诱因，但没有通过本轮实际 START 验证所有运动现象均消失。

将 lambda 改名为 `read_u16_le`，保留原小端与符号位算法。回归测试在包含解码器前定义与 Arduino 相同的宏，覆盖正负位置、速度和负载；已先观察旧代码测试失败，再确认修复通过。没有改变收放绳方向参数。

## GUI 根因与修复

固件分别发送同一个 sample_id 的 STATE 与 CABLE。会话层先发布不带 CABLE 的 STATE，再发布配对完整快照；电机表此前遇到 STATE-only 就清空，形成重复擦除/填入。

电机表现在只在显示层保存最近一次完整反馈，等待新 CABLE 时继续显示；不把旧 CABLE 拼入新 STATE，也不改变记录层的配对语义。反馈年龄显示设备采样年龄加主机等待时间的近似值，超过 500 ms 未更新则标灰。断开、设备重启、无快照或回放倒退清除缓存；回放使用记录时间，避免主机当前时间导致误判。

新增回归覆盖 STATE-only 保留数值、持续 STATE 但缺 CABLE 时过期、断开/重启/回放倒退清空，以及回放时钟。

## 验证结果

```powershell
tools/rt_gui/.venv/Scripts/python.exe -m pytest tools/rt_gui/tests -q
pio test -e native_rt -f test_rt_feedback -f test_rt_calibration -f test_rt_controller -f test_rt_safety
pio run -e esp32s3_realtime
pio run -e esp32s3_realtime -t upload --upload-port COM16
```

GUI 188 项通过；相关固件 30 项通过；实时固件构建及 COM16 烧录成功。RAM 43660 bytes，Flash 371709 bytes。固件 SHA256：`16FFE989A633E642D36591FB0C57E3C150020BBDCDDDB21282476791FC85C545`。

被动串口采集持续 6 秒（包含打开时已缓存的启动帧），取得 60 条完整 STATE 与 61 条 CABLE：

| 字段 | 全部已采集完整帧的结果 |
| --- | --- |
| state / fault / zero_valid | IDLE / NONE / 0 |
| 四路位置 p | 17 / 1495 / 951 / 1287 |
| 四路 speed / moving | 全部 0 |
| 四路 Load | 全部 0；当前尚未启动张紧 |
| fresh_mask | 15（四路均有效） |
| deadline_miss | 0 |

原始日志保存在 `.pio/feedback-before-fix.txt` 与 `.pio/feedback-after-fix.txt`，属于本机临时证据，清理构建目录时可能删除。通用 serial-monitor 将 `fault=NONE` 误判成错误关键词并返回 1；以上结果直接解析协议字段得出，并非采用其关键词错误统计。

旧 GUI 已关闭，新 GUI 从当前源码启动并连接 COM16。首次自动连接出现收到启动约 0.3 秒时的几帧后停止收数、HELLO/STATUS 无回复；断开再连接后持续收到遥测和 STATUS ACK，界面显示 COM16 · IDLE，四路表格数值保持显示且反馈年龄持续更新。此连接间歇现象的触发原因尚未确定，本轮未修改握手/串口打开逻辑，不能宣称连接可靠性已经验证。

## 使用与验证边界

本轮只执行烧录、被动读反馈与 GUI 连接检查，没有发送 ZERO、START、TARGET 或 FEED。GUI 断开/退出及状态过期时会按原逻辑尝试 STOP。未验证带负载运动、启动标定方向、持续运行稳定性或实际张力精度。

升级重启后零点已失效；旧版假位置下设置的 ZERO 不能使用。先将机构放回物理零位，再重新设零。ZERO 只记录当前零位，本身不驱动机构回零。
