# 检查点 B — 烧录与 STANDBY 命令集验证

固件：`.pio\build\esp32s3_n8r8\firmware.bin`（315264 B）
SHA256：`30FC26DE23F8331B9867855BA6AC2D36E38B25AFFA660D77081A758CCC0B02C9`

## 烧录

```
pio run -e esp32s3_n8r8 -t upload -t monitor
```

（若端口未自动识别，加 `--upload-port COM16`。串口 115200。）

## 验证序列（STANDBY 命令集）

| 步骤 | 输入 | 预期输出 | 目的 |
|------|------|----------|------|
| 1 | （上电） | `RCM-ENDOHOLDER READY (STANDBY)` | 双核任务启动正常 |
| 2 | `HELP` | 12 行命令帮助 | 协议层/格式化层 |
| 3 | `DIAG` | `STAT,STANDBY,0,?,?,?,0,IDLE` | 未 ZERO → 坐标 `?` |
| 4 | `PING` | `OK,PING,1111` | 四路舵机全部应答 |
| 5 | `DIAG` | S1..S4 位置/负载/电压/温度 + BUS 计数 | 同步读链路 |
| 6 | `FEED 50` | `OK,FEED` → 数秒后 `EVT,FEED,DONE,pos=50` | 步进 500 steps/s 计时核对 |
| 7 | `INIT` | `OK,INIT`（四路转矩关） | 模式切换 |
| 8 | `JOG 1 200` | 1 号绳收 200 计数（约 2.8 mm） | 舵机响应 |
| 9 | `JOG 1 -200` | 回到原位 | 反向 |
| 10 | `PAIR 1 100` | 1/3 号同时收 100 计数 | 对边同步 |
| 11 | `ZERO` | `OK,ZERO` + REF 计数/绳长 + NOTE | INIT 收尾 |
| 12 | `STANDBY` | `OK,STANDBY` | 返回 |

## 请回报给我

1. **第 4 步 PING 掩码**：若不是 `1111`，具体值（如 `1011`=2 号无应答）。
2. **第 8/9 步 JOG 手感**：速度 20 下动作是否顺畅、有无异响；并**用秒表计时** JOG 200 实际耗时（P3.5 标定：耗时 ÷ 0.2s×1000 = 实际 counts/s，回填 `CALIB_MAX_COUNTS_PER_S`）。
3. **第 6 步 FEED 计时**：50 步理论 0.1s，实际完成时间（判步进速率是否 500 steps/s）。
4. 任何一步不符合预期：完整串口输出贴回。

## 遇到问题

- 无输出/乱码 → 确认 115200；换 `--upload-port`。
- PING 某位 0 → 先查该路舵机供电与半双工接线（1Mbps 8N1）。
- JOG 抖动 → 大概率 SERVO_JOG_SPEED 20 偏低，回报手感与计时，我来调。
