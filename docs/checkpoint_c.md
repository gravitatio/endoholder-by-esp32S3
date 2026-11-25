# 检查点 C 烧录验证清单（v7 · 全功能 INIT/START/MOVE）

> 历史记录：本清单对应 v7 固件（软件解卷版），已被 [checkpoint_d.md](checkpoint_d.md)（多圈绝对位置版）取代，仅供参考。

> 状态：等待用户烧录复测（2026-11-20 18:10 发布）
> 固件：`.pio\build\esp32s3_n8r8\firmware.bin`（316336 B）
> SHA256：`44CEF1C5D2C96269A7EC208B1C48FEE3DA7F3A67B1E7715C9FD62E126D202B39`
> 本版改动：用户帧式解卷改进 + 提速（SERVO_JOG_SPEED 80、CALIB_MAX_COUNTS_PER_S 4000）

## 烧录

```powershell
pio run -e esp32s3_n8r8 -t upload -t monitor
```

（历史端口 COM16；monitor 115200，CRLF 行协议。）

## 验证流程（按顺序执行，结果回报）

### 1. 上电横幅

```
RCM-ENDOHOLDER READY (STANDBY)
```

### 2. INIT 五步流程（重点复测 JOG）

| 步骤 | 命令 | 期望 | 复测重点 |
|---|---|---|---|
| 进入 INIT | `INIT` | `OK,MODE_CHANGE`，四路转矩关 | |
| JOG 手感 | `JOG 1 200` | `OK,JOG`；理论 50 ms 完成 | **速度 80 是否明显变快、无卡顿异响** |
| JOG 反向 | `JOG 1 -200` | `OK,JOG`；等量反向 | |
| 连续 JOG | `JOG 1 200` ×5 | 方向全部一致、不回弹 | **方向位修复回归** |
| P3.5 标定计时 | `JOG 1 2048` | 秒表计时（理论 512 ms） | **实测耗时回报 → 回填 CALIB_MAX_COUNTS_PER_S** |
| 对边同步 | `PAIR 1 100` | 1/3 两路同步收紧 | 两路独立到位 |
| 确认姿态 → ZERO | `ZERO` | `OK,ZERO` + REF 行 + NOTE | 姿态=参考姿态 (0,0) |

### 3. START 与 MOVE

| 步骤 | 命令 | 期望 |
|---|---|---|
| 进入 START | `START` | `OK,MODE_CHANGE` |
| MOVE | `MOVE 20 10` | `OK,MOVE,QUEUED` → **约 1.1 s** 后 `EVT,MOVE,DONE` |
| DIAG 复核 | `DIAG` | `STAT,START,1,20.00,10.00,<z>,...`（x/y 与请求差 ≤ 0.5 mm） |
| 忙互斥 | `MOVE 20 10` 立即再发 `MOVE 20 10` | 第二次 `ERR,MOVE,BUSY` |
| STOP 打断 | `MOVE 20 10` 后立刻 `STOP` | `OK,STOP`，无 EVT,MOVE,DONE |
| 帧失效验证 | 拔掉舵机总线 → `MOVE 5 5` | `ERR,MOVE,FRAME_LOST` 或反馈过期；重插后需重 ZERO |

### 4. DEBUG 透传回归（可选）

`DEBUG` → `EVT,MODE,DEBUG_READY` → 透传舵机协议帧 → `+++`（后跟回车）→ `EVT,MODE,STANDBY_READY`。

## 回报内容

1. JOG 1 200 手感（快/慢/异响）；
2. 连续 JOG×5 方向一致性；
3. MOVE 20 10 的 EVT 与实测耗时；
4. DIAG 中 STAT 的 x/y/z；
5. **JOG 1 2048 秒表计时**（P3.5 标定回填用）。
