# USB 反馈停止与 START 心跳修复记录

## 现象与定位

2026-12-02，COM16 / ESP32-S3 / Arduino 2.0.17。用户报告收到几帧反馈后不再更新。退出 GUI 串口连接后，用独立 pyserial 只发送 HELLO、STATUS，仍能复现：首次抓取仅收到 591 字节，随后 7 次查询全部无回复。因此故障不只是 GUI 显示问题。

旧实时固件使用 Arduino HWCDC，先检查 `availableForWrite()`，为零就不再调用发送函数。实机临时诊断捕获到 TX 环形缓冲区已满，同时 `connected=1`、`plugged=1`、`int_ena=0x20c`、`int_raw=0x100`、`ep1_conf=0x2`：USB 在连接，TX 中断已启用、硬件 FIFO 可写，但没有 IN_EMPTY 完成事件继续搬运数据。控制任务仍在采样。临时重新触发发送可恢复查询，定位为 USB 发送通道停滞。

仅增加 HWCDC 连接检查不能解决：20 秒对照测试中，20 次查询只回复 2 次，约 1.312 秒后停止收数。临时 `flush()` 诊断可能清掉驱动缓存，已从最终实现移除。

## 最终实现

- `src/rt/runtime.cpp`：实时模式由 ESP-IDF USB Serial/JTAG 驱动独占外设，在 Core0 的 USB 任务内安装中断。该模式不再调用 Arduino `Serial.begin/write/flush`。
- 驱动 RX/TX 缓冲区分别为 512/256 字节；读写 API 的等待参数均为 0。缓冲区满即返回，命令解析和 Core1 控制任务继续运行。
- 本工程内置 IDF 4.4 驱动在无数据时会清除 IN_EMPTY，而 `write_bytes()` 只启用中断。每次尝试发送后，若 FIFO 可写且没有待处理的 IN_EMPTY，则提交空 USB 包产生后续完成事件。包括写入返回 0 的情况，避免满队列失去唤醒。
- 上述空闲唤醒在 Core0 临界区内完成，与同核心 USB ISR 互斥，避免在 ISR 填充 FIFO 期间提交半个包。没有清空待发数据，也没有循环等待主机读取。
- `include/rt/usb_serial.h`：64 字节分包与接收缓存。驱动返回 0 或负值时，应用输出队列保留原数据，稍后重试。
- DEBUG 透传改为 USB 接受一个字节后才消费总线 UART 对应字节，避免拥塞时直接丢弃回包。

协议 V2、8000 字节/秒输出预算、运动学、控制频率、舵机总线和 GPIO4 禁用配置不变。项目仍按现有 Arduino/PlatformIO 环境构建，没有修改全局框架安装目录。

API 依据：当前 SDK 的 `driver/usb_serial_jtag.h`、官方 [IDF 4.4.7 驱动源码](https://github.com/espressif/esp-idf/blob/v4.4.7/components/driver/usb_serial_jtag.c) 和 [USB Serial/JTAG 说明](https://docs.espressif.com/projects/esp-idf/en/v4.4.7/esp32s3/api-guides/usb-serial-jtag-console.html)。

## 已完成验证

- `pio run -e esp32s3_realtime` 编译通过。
- 固件已写入 COM16，烧录工具确认 Hash of data verified。普通下载辅助程序出现无响应后，采用 esptool 的 `--no-stub --baud 115200` ROM 下载路径写入应用分区 0x10000。
- `pio test -e native_rt`：13 个测试组、65 项全部通过。新增测试覆盖 TX 拥塞时 RX 仍可读取、部分写入后的字节完整性、跨 64 字节边界接收和驱动错误处理。
- 连续 25 秒独立串口查询：25/25 回复，237 组完整 STATE/CABLE，查询往返时间最大约 31 ms，最大接收间隔约 203 ms。
- 三次关闭/打开串口：每次 7/7 查询成功。此台架普通 pyserial 开关端口会伴随设备重启，不能将此结果当作“不复位热插拔”验证。
- 停止主机读取 10 秒，再恢复读取 12 秒：11/11 查询成功，最大查询往返约 16 ms。
- 直接使用 GUI 的 `Session`、`Outbox`、`SerialPort` 与 `LineSplitter` 连续运行 60 秒：572 组完整反馈，33 个请求均完成，无超时、重试、过期或重启事件；只有一个 boot，参数读取成功，完整反馈最大间隔约 275 ms。唯一 ERR 为未执行标定时预期的 `CAL_GET,NOT_CALIBRATED`。首尾四路位置均为 1440/3063/2300/2820，fresh_mask=15，deadline_miss=0。

原始抓取保存在本机 `.pio/usb-stall-before-fix.txt`、`.pio/usb-stall-diag.txt`、`.pio/usb-stall-after-fix.txt`、`.pio/usb-stall-recovery.txt`、`.pio/usb-gui-session.txt`。这些是本机调试产物，不作为版本控制文件。

## 同轮保留的 START/HOLD 修复

此前 START 收到后立即 HOLD 的记录包含 `pause_reason=HEARTBEAT`。当时静态查询往返约 297–500 ms，超过 250 ms 心跳窗口。已保留以下修复：

1. STATE/CABLE 只有在预算足够发送整组且队列没有历史遥测积压时才入队，防止 STARTING 被排在约 4 KB 遥测后面。
2. GUI 从 STARTING 或 HOMING/CALIBRATING 状态获知会话后即发送 HB，无需等 RUN。
3. 控制器计算心跳超时时先检查当前周期时间不早于 HB 时间，避免双核微小时差触发无符号下溢。

这次实机验证只进行只读协议查询，没有执行 ZERO、START、TARGET 或 FEED。张紧标定、轨迹运动及 DEBUG 舵机透传的实机行为仍需另行验收。
