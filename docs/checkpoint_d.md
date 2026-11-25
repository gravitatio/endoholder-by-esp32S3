# 检查点 D 烧录验证清单（v8 · 多圈绝对位置 + 模式切换修复）

本文为 v8 历史烧录记录。当前实现已取消正式移动的 512-count 分段和段间停稳，改为放绳后一次广播最终目标、按全行程比例配速；当前速度单位、流程和验收条件以 `flow_manual.md` 为准。

> 状态：待实机验证（2026-11-21 构建）
> 固件：`.pio\build\esp32s3_n8r8\firmware.bin`（316224 B）
> SHA256：`b77ffff9efbfd12c38af36b367533138b0dba2144fbacad7756f4e35885177fe`
>
> 本版改动：
> 1. 位置改用舵机**多圈绝对位置模式**（内存表地址 9/11 角度限制置 0），固件删除软件解卷、
>    解卷帧、±2048 拒绝、FRAME_LOST、跨圈方向位分段——圈数由舵机固件维护。
> 2. `init()` 自动检测并按需写 EPROM 启用多圈模式，逐路读回校验（DIAG `BUS multi`）。
> 3. MOVE 不再依赖 GOAL_TIME（内存表标注该地址预留无功能），改为分段 + 同包广播 +
>    速度寄存器折算；每段 ≤512 counts，速度 64 ≈ 3200 counts/s。
> 4. 模式切换收口到 Core1：`OK,INIT` / `OK,START` / `OK,STANDBY` / `OK,DEBUG`；
>    INIT→START 自动"先保持当前位置再上转矩"（修复 START 后 MOVE 无输出）；
>    连发 `INIT`+`ZERO` 不再被旧模式拒绝（Core0 按在途模式解析）。
> 5. JOG/PAIR 增加软限位（相对 ZERO ±4096 counts），越界回 `ERR,*,OUT_OF_RANGE`。
> 6. 进出 DEBUG 不再作废 ZERO 参考（多圈计数未丢）；断线恢复后无需重 ZERO。

## 烧录

```powershell
pio run -e esp32s3_n8r8 -t upload -t monitor
```

（历史端口 COM16；monitor 115200，CRLF 行协议。）

## 验证流程（按顺序执行，结果回报）

### 0. 多圈模式启用（本版核心，先确认）

| 命令 | 期望 | 说明 |
|---|---|---|
| `DIAG` | `BUS,...,multi=15` | 四路全部启用多圈模式 |
| `DIAG`（若 multi≠15） | 记录具体值 | 先给舵机断电重启再试一次；仍不行说明型号/固件不支持（SCS 系列无此功能） |

`multi≠15` 时 `ZERO`/`MOVE` 会回 `NO_MULTITURN`，JOG/PAIR 仍可用（单圈 0..4095）。

### 1. 上电横幅与基础命令

| 步骤 | 命令 | 期望 |
|---|---|---|
| 1 | （上电） | `RCM-ENDOHOLDER READY (STANDBY)` |
| 2 | `PING 1` | `OK,PING,1111` |
| 3 | `DIAG` | `STAT,STANDBY,0,?,?,?,0,IDLE` |
| 4 | `FEED 50` | `OK,FEED` → `EVT,FEED,DONE,pos=50` |

### 2. 多圈跨圈验证（重点）

在 INIT 下做，注意软限位 ±4096（相对上电位置）：

| 步骤 | 命令 | 期望 |
|---|---|---|
| 1 | `INIT` | `OK,INIT` |
| 2 | `JOG 1 2048` | `OK,JOG`，约 0.5 s 完成 |
| 3 | `JOG 1 2048` | `OK,JOG`（累计一整圈） |
| 4 | `DIAG` | `S1,pos=` 应显示**跨过 4095 的绝对值**（如 5000 上下或负数），而不是回绕到 0..4095 |
| 5 | `JOG 1 -2048` ×2 | 回到起点，`DIAG` 位置一致 |
| 6 | 继续 `JOG 1 2048` 直到超限 | `ERR,JOG,OUT_OF_RANGE`（软限位生效） |

这一步同时验证了「无需软件解卷」和「方向位跨圈」两件事。

### 3. INIT → ZERO → START → MOVE

| 步骤 | 命令 | 期望 |
|---|---|---|
| 1 | `INIT` | `OK,INIT`（四路转矩关） |
| 2 | `ZERO` | `OK,ZERO` + `REF,...` + `NOTE` |
| 3 | `START` | `OK,START`（先保持当前位置再上转矩，**不应听到冲位异响**） |
| 4 | `MOVE 20 10` | `OK,MOVE,QUEUED` → 约 0.5 s 后 `EVT,MOVE,DONE` |
| 5 | `DIAG` | `STAT,START,1,20.00,10.00,<z>,...`，x/y 与请求差 ≤0.5 mm |
| 6 | `MOVE 20 10` 立刻再发 | `ERR,MOVE,BUSY` |
| 7 | `MOVE 20 10` 后立刻 `STOP` | `OK,STOP`，无 `EVT,MOVE,DONE`，平台保持原位 |
| 8 | `MOVE 80 0` | `ERR,MOVE,OUT_OF_GEOM` |

第 4 步是本次改造的关键回归：若舵机不支持多圈模式会看到 `ERR,MOVE,NO_MULTITURN`；若 START 后不动，检查转矩恢复。

### 4. 模式切换回归（重点）

| 步骤 | 操作 | 期望 |
|---|---|---|
| 1 | 一次性发送 `INIT` 换行 `ZERO` 两行（不等待第一个回执） | `OK,INIT` 后紧跟 `OK,ZERO`，**不是** `ERR,ZERO,MODE` |
| 2 | INIT 下 `MOVE 0 0` | `ERR,MOVE,MODE` |
| 3 | START 下 `JOG 1 10` | `ERR,JOG,MODE` |
| 4 | `STANDBY` | `OK,STANDBY` |
| 5 | `DEBUG` | `OK,DEBUG` + `EVT,MODE,DEBUG_READY` |
| 6 | 透传发读位置帧，再 `+++` 回车 | `EVT,MODE,STANDBY_READY` |
| 7 | `DIAG` | `STAT,STANDBY,1,...`：**仍为已 ZERO**，坐标有效（无需重 ZERO） |
| 8 | 拔掉舵机总线 1 s 再插回 | 期间 DIAG 的 `STAT` 坐标为 `?`；插回后恢复，`MOVE` 可直接重发 |

### 5. 断电语义

| 步骤 | 操作 | 期望 |
|---|---|---|
| 1 | 整机断电重启 | `DIAG` 中 `STAT` → `STAT,STANDBY,0,?,?,?,0,IDLE` |
| 2 | `INIT` → `ZERO` → `START` | 重新建立参考后可 `MOVE` |

圈数掉电不保存是舵机固件行为（内存表原文），无法绕过；本版只是把"运行期间"的多圈问题彻底移除。

## 回报内容

1. `DIAG` 的 `BUS multi` 值（0..15）；
2. 第 2 节跨圈后 `S1,pos=` 的具体数值（正/负、是否连续）；
3. `START` 后 `MOVE 20 10` 的实测耗时与 `EVT`；
4. `INIT`+`ZERO` 连发是否一次通过；
5. DEBUG 进出后 DIAG 中 `STAT` 的 zeroed 与坐标；
6. 任何一步不符合预期：完整串口输出贴回。
