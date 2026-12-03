# 重复 START 误报 COUNT_LIMIT 修复

## 原因与证据

2026-12-04 连接 COM16 时，控制板已经重新启动，状态为 IDLE、zero_valid=0、cal_valid=0、fault=NONE，因此没有保留用户那次故障的现场。四路实测位置约为 1327/2881/1899/2907，远低于绝对计数限制。

代码中可确定复现的问题在重复 START 的接管路径：START 首包写实测位置，后续直接进入 RUN；轨迹原本只在 HOMING 时允许最多 500 counts 的模型与实测残差，RUN 的首次接管要求残差不超过 1 count。实际舵机正常存在跟踪误差，而已有测试将每个反馈立即设为目标值，遗漏了这种情况。

新增回归先使停止位置偏离目标 4～7 counts：START 本身成功，下一控制拍立即 COUNT_LIMIT。再覆盖标定时已有 6 counts 跟踪误差的情况。该错误是轨迹接管条件不一致，不能简单解读为舵机已经超过行程边界。

## 修改

- 只有显式 START 接管可使用与回零相同的有界残差过渡；普通轨迹重置继续保留 1 count 一致性检查。
- 首包仍写实测位置。随后保持当前参考位姿，按原 home_vmax_count（默认 500 counts/s）和 amax_count 限制，将四路输出平滑接回原计算目标；完成后再跟踪新目标。不会重新进行张紧标定。
- 接管期间冻结张紧倍率学习，防止目标在对齐过程中不断变化。
- 修复插值进度接近 1 后因浮点分辨率停滞的问题。收尾仍检查每拍速度、加速度及制动余量。
- 目标超时进入 PAUSED 时，保留尚未完成的接管需求，后续 TARGET 可以继续。
- 绝对计数、相对 ZERO 行程、工作区、过载和其他保护保持原有边界；不更改 GUI、协议命令、字段、单位、事件或参数键。两份原协议说明保持不变。

## 回归范围

覆盖带编码器误差的重复 START、带标定跟踪误差的恢复、停止期间外部小位移后恢复、接管中 STOP、接管中 TARGET 超时再恢复、接管期间冻结学习，以及 7/200/500 counts 残差的速度/加速度和收尾。还检查普通 RUN 重置仍拒绝不一致点、接管拒绝超过 500 counts 的残差，以及绝对计数限制未被绕过。

测试、构建、烧录与串口证据保存在 [data/resume-count-limit-2026-12-04/](data/resume-count-limit-2026-12-04/)。实机的零位在本轮连接时无效，因此串口验证只执行只读 HELLO，不把未知姿态重新定义为物理零位；重复 START 运动行为由主机回归覆盖。

## 最终验证结果

- `pio test -e native_rt`：128 项全部通过。
- `pio run -e esp32s3_realtime`：成功；RAM 43876 bytes、Flash 376209 bytes，firmware.bin 为 376576 bytes。
- `pio run -e esp32s3_realtime -t upload --upload-port COM16`：成功，应用区 Hash 校验通过并复位。
- 固件 SHA256：`bb2e9d6a05d25b52e87469ae7fbcb93419389fc39f5a7bee0b11ae16c946af86`。
- 烧录后 15 秒串口检查：15/15 HELLO 得到 INFO，142 个 STATE、142 个 CABLE；单一 boot=772559192，fault=NONE，四路 fresh_mask=15、status 全零、deadline_miss=0，未观察到复位或通信错误。最大 CABLE 间隔 203 ms。采样结束已关闭 COM16。
- 原协议说明、协议解析文件未改，`git diff --check` 通过。

烧录造成新一次启动，本次需要在确认物理零位后执行一次 ZERO 和首次 START。此后在零点与标定仍有效的同次上电期间，STOP/重新连接/可恢复故障复位后 START 继续复用标定。
