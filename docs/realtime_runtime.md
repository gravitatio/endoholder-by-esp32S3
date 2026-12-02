# 实时固件接线与运行时

实时环境 `esp32s3_realtime` 沿用原工程的舵机总线和步进接线。当前台架未安装硬件急停开关，按用户要求在 `platformio.ini` 设置 `-DRT_ESTOP_ENABLED=0`：不初始化或读取 GPIO4，不再因该输入悬空触发 ESTOP。GUI/协议 STOP、心跳超时、负载、反馈和其他故障保护仍保留；此配置没有硬件急停输入保护。上电仍不会自动建立 ZERO 或启动。

后续安装急停开关时，将该编译定义改为 `-DRT_ESTOP_ENABLED=1` 并重新烧录。启用时默认 GPIO4 经常闭干接点接 GND，开路时内部上拉触发停止并锁存 ESTOP；释放触点、反馈恢复且设备停稳后才允许 RESET。此输入由控制任务采样，独立于 USB。

GPIO5 默认输出外接 LED 的高电平，串入适当的限流电阻。RUN 常亮，HOLD/PAUSED 每秒短闪一次，FAULT 每秒快闪四次。板卡接线不同可以通过编译定义 `RT_ESTOP_PIN`、`RT_LED_PIN` 改引脚。上电不会自动建立 ZERO 或启动。

正常模式下 Core1 独占舵机总线。一次硬件定时器通知唤醒一个周期，读取 56～66 后推进控制器，再广播四路目标。Core0 负责 USB 协议和输出预算。命令队列最多存八项，TARGET 和 HB 各用单槽，STOP 独立于普通队列。STOP 之前已排队的离散动作过期后返回 NOT_RUNNING。总线配置失败时在停机状态再次探测。

实时模式的 USB 由 ESP-IDF USB Serial/JTAG 驱动独占，收发使用零等待接口；不要同时初始化 Arduino HWCDC `Serial`。驱动及其空闲发送唤醒均运行在 Core0，避免发送缓冲区满后反馈永久停止。实现和实测数据见 [USB 修复记录](usb_serial_stall_fix_2026-12-02.md)。

DEBUG 进入时先确认停止，然后让出总线，等待 DEBUG_READY 发送后再接通透传。连续发送三个加号和 LF 退出，相邻转义字节应间隔小于 100 ms。启用硬件急停输入时，透传中急停也会交还总线。DEBUG 退出后须重新 ZERO。

启动标定在名义 24/4/2 counts 单绳调整前增加位姿预测，必要时缩小步长或尝试另一根绳；固定 ZERO 保持有效；当前标定位姿容差已改为可调，默认 X/Y 各 5 mm、yaw 10°。每拍最多增加一次候选正解计算，故障状态仍更新 Load 观测。原因、边界及验证记录见 [标定位姿与 Load 修复](calibration_pose_load_fix_2026-12-02.md)。

标定预算按每路实际目标增量累计：粗调各 480 counts、精调各 60 counts，收放均扣除；替代四路共用 20/15 次动作额度。当前总时限为 60 秒、阶段各 30 秒，见 [标定预算修复](calibration_budget_fix_2026-12-02.md)。

`PARAM_SAVE` 写入 ESP32 NVS，记录选用 A/B 两槽加激活标记。停机状态的显式保存有 Flash 延迟，可能出现在最大周期计数中。时序验收应分开记录平时跟踪、EEPROM 配置检查、停机存储及 DEBUG 交接。`estimator_us` 和 `max_estimator_us` 是含正解的控制计算整段耗时。输出预算默认共用 8000 字节/秒。遥测受拥塞时按整组丢弃，STATE 和 CABLE 使用同一 sample_id。


标定每次运动结束后，连续静止等待 `max(settle_ms, calibration_settle_ms)`（默认 250 ms），再采集约 100 ms 的原始 Load 平均值决定下一步。四路窗口均值在 40～80 内持续至少 300 ms 才完成，目标仍是 60。在线高载阈值默认 150，滤波/持续确认仍为 100/200 ms，默认不在运动中学习补偿。原始硬高载阈值 200（30 ms）和瞬时阈值 300 保留。参数入口和验证见 [松绳与动态 Load 调整](calibration_relaxed_limits_2026-12-02.md)。

参数存储升级为 schema 3，可读取 schema 1/2 的有效记录，保留原字段，仅对对应版本缺少的新字段使用默认值。新默认值不会覆盖已经保存的旧 Load 设置；升级后以 PARAM_GET 或 GUI 的设备参数回读为准。

单步停稳等待从命令插值结束后的第一拍开始独立计时，默认最多 2000 ms；连续静止 250 ms 即进入 Load 采样，恰好在截止时刻满足也有效。位置/速度抖动只重置连续静止窗口，不延长单步期限。停机参数 `calibration_wait_ms`（250～10000 ms）、`calibration_speed_limit`（0～1000，速度寄存器单位）、`calibration_pos_counts`（1～100 counts）已加入 GUI，默认分别为 2000/100/4。等待上限不能小于 `max(settle_ms, calibration_settle_ms)`。见 [标定停稳超时修复](calibration_settle_fix_2026-12-02.md)。
