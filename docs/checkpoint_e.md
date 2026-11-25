# 检查点 E 烧录验证清单（v9 · MOVE 张力辅助）

> 状态：待实机验证（2026-11-24 构建）
> 固件：`.pio\build\esp32s3_n8r8\firmware.bin`（317072 B）
> SHA256：`20880b504f4faf4d70886980a8669262c78649e068b828d89db3c228358ad6b8`
>
> v8 之后的改动：MOVE 增加三段式张力辅助，解决零点/装配误差导致的绳过紧；
> 到位后按实际位置做正解补偿并放宽落点校验到 2 mm。
> 同时修复 flow_manual 第 15 节列出的两个已知问题：末段目标从未下发（小行程不动、
> 长行程只走 2/3）、四路同速导致不同距离不同时到位（改为逐路配速）。

## 改动概要

| 项 | 值（project_config.h） |
|---|---|
| 松弛触发阈值 | `MOVE_LOAD_OVERLOAD = 120` |
| 张紧目标阈值 | `MOVE_LOAD_TENSION = 70` |
| 单次放绳量 | `MOVE_RELAX_COUNTS = 30` counts（≈0.41 mm 绳长） |
| 单次松弛最长 | `MOVE_RELAX_MAX_TICKS = 5` 拍 |
| 单次 MOVE 松弛次数上限 | `MOVE_RELAX_MAX_EPISODES = 10` |
| 张紧步长 / 上限 | `MOVE_TENSION_COUNTS = 20` / `MOVE_TENSION_MAX_COUNTS = 100` counts |
| 落点校验容差 | `FWD_KIN_TOL_MM = 2.0f`（原 0.5） |

MOVE 状态机：`APPROACHING →（load≥120）RELAXING →…→ TENSIONING → DONE/CHECK_FAIL`。

## 验证流程

| 步骤 | 操作 | 期望 |
|---|---|---|
| 1 | 上电 → `INIT` → `ZERO` → `START` | 与 v8 一致 |
| 2 | `MOVE 1 0`（小行程，N=1 的回归用例） | 必须实际移动约 1 mm 后 `EVT,MOVE,DONE`（旧版此处完全不动） |
| 3 | `MOVE 40 0`（贴近几何边界，最容易绷紧） | 无 `EVT,MOVE,TIMEOUT`；若中途松弛，表现为短暂停顿后继续，最终 `EVT,MOVE,DONE` |
| 4 | `DIAG` | 其中 `STAT` 的 x/y 与实际目测位置一致；与指令差 ≤2 mm |
| 5 | 连续 5 次往返 `MOVE 40 0` / `MOVE 0 0` | 无累积漂移（每次回来后 DIAG 的 `STAT` 都接近 0,0）、无 `CHECK_FAIL` |
| 6 | 观察绳子松紧 | 到达后应保持张紧但不僵（load 约 70）；途中不再出现过度绷直 |
| 7 | 故意把某个 MOVE 目标设到几何边界外 | `ERR,MOVE,OUT_OF_GEOM`（张力逻辑不介入） |

## 需要回报

1. `MOVE 40 0` 全程耗时、是否出现中途停顿（松弛被触发的次数）；
2. 到达后 `DIAG` 四路 load 值（应接近 70，未达 70 的看是否已到 100 counts 上限）；
3. DIAG 中 `STAT` 的 x/y 与指令的偏差；
4. 连续往返 5 次后的零位漂移量；
5. 若出现 `EVT,MOVE,TIMEOUT`（松弛超 10 次的安全网），记录命令与当时的 `DIAG`。
