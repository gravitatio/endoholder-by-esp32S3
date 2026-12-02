# 标定未稳定（CAL_SETTLE）修复

## 已确认原因

旧单步期限包含理论插值时间、连续静止时间和仅两拍余量。默认 100 Hz、24 counts 粗调时为 270+250+20=540 ms。从源码构造的时序仿真复现：机械停稳只比插值晚 20 ms 就报 CAL_SETTLE。到期判断又在静止判断之前，使刚好在截止时刻满足静止的反馈也被拒绝。

## 本次修改

- 从控制器报告命令插值结束后的第一拍开始，单独计时等待机械停稳；默认上限 2000 ms，粗调和精调一致。
- 在期限内任意时刻连续静止满 `max(settle_ms, calibration_settle_ms)`（默认 250 ms），即通过并开始后续 Load 采样；恰好在截止时刻满足也通过。
- 位置/速度超限重置连续静止窗口，不重置等待上限，防止一直抖动导致无限等待。
- 新停止参数：`calibration_wait_ms=2000`（250～10000 ms）、`calibration_speed_limit=100`（0～1000，速度寄存器单位）、`calibration_pos_counts=4`（1～100 counts）。等待上限不得小于连续静止时间。速度/位置默认值保持原值，仅允许用户调整。
- GUI 在原有参数弹窗新增三行，校验与模拟设备同步；无需改变页面布局。
- 参数存储 schema 3 兼容 schema 1/2：已有字段保留，缺少的新字段取默认值；后续保存写新格式。ZERO、单绳调整、Load 40～80 接受带、250 ms 连续静止、100 ms Load 采样及其余故障规则保持。
- 命令插值期间不消耗单步停稳预算；整段标定及分阶段总时限仍有效。

## 验证设计

先复现旧版对 20/100/800 ms 机械尾随、长命令插值、截止时刻恰好稳定的失败，再运行修复版本。另检查持续不稳定在 2 秒触发 CAL_SETTLE、位置抖动不能延长上限、自定义速度/位置门限生效、控制器完整标定允许 800 ms 机械尾随、参数边界、停止权限及 schema 1/2 迁移。

本次操作不自动执行实体机构的 ZERO/START/TARGET/FEED。串口仅用于读取状态、参数和静态反馈，另执行固件烧录。

## 最终验证结果

- native_rt：88/88 通过；GUI：196/196 通过。
- esp32s3_realtime 构建成功，RAM 43,788 bytes、Flash 373,677 bytes。硬件急停禁用配置保持。
- COM16 使用 esptool ROM no-stub 烧录成功，哈希校验通过；firmware.bin SHA256：`14265363b7640ec2d83925dd04f27e291bdf4105b1a36c9ebb18cc6d5efe763b`。
- 真机 PARAM_GET 已回读确认 `calibration_wait_ms=2000`、`calibration_speed_limit=100`、`calibration_pos_counts=4`、`calibration_settle_ms=250`；Load 40/80/150 保持。
- 烧录后 21 秒只读检测：20/20 HELLO 应答、193 组反馈；状态 IDLE、四路反馈始终新鲜、无故障、无重启，deadline_miss=0。最大反馈间隔 0.204 秒。
- 未执行实体张紧标定，串口已释放。重新打开 GUI 可见三个新增停止参数。

日志保存在 `.pio/cal-settle-native.log`、`.pio/cal-settle-gui.log`、`.pio/cal-settle-build.log`、`.pio/cal-settle-upload.log`、`.pio/cal-settle-after-params.log`、`.pio/cal-settle-after-fix.txt` 和 `.pio/cal-settle-after-fix-summary.json`。
