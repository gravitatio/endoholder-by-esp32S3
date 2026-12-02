# RCM实时控制固件实施计划

> 执行方式：使用 executing-plans 技能按任务逐项落实，使用复选框记录进度。本文是实施计划，不表示固件已实现或硬件性能已验证。
> 日期：2026-12-01。项目根目录：C:/Users/admin/Documents/PlatformIO/Projects/RCM-endoholder。
> 配套计划：[GUI实施计划](2026-12-01-realtime-gui-plan.md)。本文件第8节是两端共同遵循的协议定义。

**目标：** 在现有四绳XY+yaw平台上实现持续更新目标、速度/加速度受限的任务空间插补，以及零位标定、绳长比例补偿和Load区间慢调节。

**架构：** 复用舵机总线通信、运动学、步进底层和双核职责分工；新建实时控制应用层，不沿用旧MOVE、LoadHold、上位机协议及故障状态机。Core1独占舵机总线并固定周期控制，Core0处理新协议、参数和遥测。新增独立PlatformIO环境保留旧版作为对照。

**技术栈：** ESP32-S3、PlatformIO、Arduino/FreeRTOS、C++、FTServo 2.0.0、Unity主机测试、现有Python运动学模型。

---

## 1. 已确定的范围

### 1.1 复用与重写

| 模块 | 决策 |
|---|---|
| src/servo_bus.cpp、include/servo_bus.h | 复用通信基础；增加反馈快照及逐路加速度写入接口，保留旧接口兼容旧环境 |
| include/kinematics.h、include/kinematics_yaw.h | 复用全部数学模型；公开4×3雅可比供新规划器使用，不改变原坐标约定 |
| include/device_math.h | 复用位置符号、绳长/计数和速度单位换算 |
| src/stepper.cpp、include/stepper.h | 复用TB6612驱动、相序、定时器及步数控制 |
| 双核架构 | 复用Core0通信、Core1运动/总线所有权；调度和数据交换重新设计 |
| 旧protocol、main中的应用流程、app_state | 新版不引用，重新实现 |
| move_plan、move_aux、load_hold | 不进入新版控制链；旧版保留供对照 |
| 旧故障代码和旧数值阈值 | 不直接移植；保护需求和故障经验转为新测试 |

参考边界记录：[旧项目复用边界](../../realtime_control_reuse_boundary.md)。该记录中的生命周期概述以本计划“删除INIT、ZERO直接标零”为准。

### 1.2 本版包含

- 删除INIT命令；ZERO无参数，直接记录当前已知物理零位；保留DEBUG。
- 每次START启动会话时低速回零，执行一次静态Load标定，再进入RUN。
- 一次会话内连续接收XY/yaw目标，不要求前一目标到位，也不在每个点前后放绳或张紧。
- 四路分别记录零位补偿，按正的受拉长度近似值缩放；Load低于20/高于100触发慢调节，恢复至60附近。
- 新参数接口、周期遥测、心跳、目标时效、故障停止和复位。
- 步进FEED继续独立运行；全局STOP及故障联动停止步进。
- 先100 Hz运行；完成时序测量后再评估200 Hz。

### 1.3 本版不包含

- 真实牛顿单位张力闭环、外部张力传感器集成。
- 严格按时间重放完整轨迹、长轨迹队列、路点必经保证。
- 复用旧逐点协议、旧阶段错误码或兼容旧GUI。
- 根据编码器模型自洽就宣称真实末端达到毫米/角度精度。
- 大范围内四绳恒等张力的保证。

上位机最新目标跟随与带时间戳轨迹执行不是同一功能。本版采用前者，轨迹队列以后另立需求。

## 2. 硬件与模型事实

### 2.1 参数及单位

- 舵机：当前项目ST3032-C062，ID依次为1、2、3、4，对应+x、+y、−x、−y。
- 总线：1 Mbps、8N1、半双工TTL；FTServo版本固定2.0.0。
- 四路计数增加均为收绳，放绳方向符号epsilon={−1,−1,−1,−1}。
- 编码器4096 counts/rev，卷筒半径9 mm，K=4096/(2π×9)=72.43318 counts/mm。
- XY模型R=68.9、r=16、h=95.75、L=89 mm；yaw绕线半径7 mm。
- yaw为相对ZERO的连续角度，单位度；范围−270°..+270°，不取最短角。
- 原几何边界：abs(x)+abs(y)<=85/sqrt(2)，同时hypot(x,y)<=51.98324 mm。
- 实际可运行范围还须与绳张力可行性、计数限位和实测范围取交集。
- 步进维持原500 steps/s与开环步数语义，不擅自宣称毫米或增加与XY/yaw同步轴功能。

### 2.2 舵机内存表结论

来源：[磁编码STS舵机内存表解析](http://doc.feetech.cn/#/f?q=2506abfb1cb0)。

| 地址DEC | 含义 | 使用方式 |
|---|---|---|
| 9、11 | 最小/最大角度限制 | 多圈模式配置；仅初始化检查，禁止控制拍中反复写EPROM |
| 18 | 相位 | 启动时读取、核对速度单位、方向和硬件特性，不随意修改 |
| 33 | 工作模式 | 使用位置模式；不改成开环PWM或恒速模式 |
| 41 | 加速度 | 0为最大加速度；外部限加速度必须实现，舵机加速度参数另做响应验证 |
| 42～43 | 目标位置 | 每拍更新近端插补点 |
| 44～45 | 运行时间 | 同步写必须显式写0（不限时）；禁止用它承担轨迹时间同步 |
| 46～47 | 速度上限 | 非轨迹时间戳，0在当前相位下表示最高速，禁止用0表示停车 |
| 48～49 | 输出限制 | 是输出能力限制，不等于张力设定 |
| 56～61 | 位置/速度/Load | 每拍同步采集，保留符号与幅值 |
| 62、63、65、66 | 电压/温度/状态/移动标志 | 随56～66同包解析，不额外逐台读 |
| 67～68 | 目标回读 | 可用于诊断模式核对广播是否被接收，首版不每拍读取 |
| 69～70 | 电流 | 首版不依赖 |

一帧同步写覆盖地址41～47共7字节。FTServo 2.0.0 的 `SyncWritePosEx(ID[], N, Position[], Speed[], ACC[])` 正是按这个布局发帧：41加速度、42～43目标位置、44～45运行时间、46～47速度；逐路加速度本来就是库的参数，本版只需把固定的 `SERVO_MOVE_ACC` 换成数组，不新增报文格式。

Load是PWM占空比，单位0.1%，20/60/100代表2%/6%/10%，不是20/60/100 N。
项目记录相位0x7D，BIT5=1按手册表示集成H桥/无电流反馈；实机需核对，不能默认电流可用。
0.0146 rpm是配置的指令单位，手册注明精度仍为0.732 rpm，约50 counts/s。低速效果必须实测。

### 2.3 已有数值证据与局限

此前两组Python运动学测试共17项通过。当前模型对(−20,0,0°)到(20,0,0°)的计算表明：四路起终点绳长直接线性插值，在中点比正确逆解多放约1.236/3.941/1.236/3.941 mm；因此必须逐拍任务空间逆解。

4根绳控制3个自由度，满秩时仅一个冗余预紧自由度。当前简化模型在(30,0)处的J转置零空间方向归一化约为(1,0.465,−0.070,0.465)，不存在忽略外部广义力时的全正自平衡预紧。该计算不是实机不可达证明，但说明原几何范围不能直接作为恒张紧运动范围。

必须把这条结论和第4.2节“四路同时进入55～65”的验收条件对齐，不能留给实现者自行取舍。正确的读法是：

- 在**刚性、无外力**的模型里，四路同时收绳必然有一路净放绳，因此不可能靠纯几何把四路张力一起抬高；这条零空间论证只否定“纯几何恒张力”，不否定预紧本身。
- 实机里绳有弹性、卷筒与机架有形变、平台受重力，四路一起收绳会被柔度吸收一部分、被外部广义力平衡一部分，因此**四路同时进入恢复带是可能且被本计划要求的**。
- 代价是姿态会偏离模型零位，偏离量随补偿量单调增长。第4.2节给出该偏移的验收上限：标定期间用正解估计的|Δx|、|Δy|、|Δyaw|都必须落在上限内，超限即判本次标定失败并保留旧标定，不允许用“反正能到55～65”为理由放行。
- 因此本计划承诺的是**小范围预紧**，不承诺大范围恒张力，也不承诺四路张力独立可控。第1.3节和最终验收清单都按这个口径表述。

## 3. ZERO、START及运行状态

### 3.1 简化零点规则

ZERO命令的用户含义只有一个：当前静止姿态就是零位。

- 操作者把平台摆在模型规定的物理XY原点，并确定此时杆轴yaw=0；不能把未知偏心姿态当作模型XY原点。
- 四路反馈新鲜且停止时，记录实际计数p_zero[4]及几何长度ell_zero[4]=IK(0,0,0)。
- 只保存到RAM；不驱动电机，不清零舵机多圈计数，不执行地址40写128，不自动张紧。
- 同时使旧标定、旧目标、旧会话失效。
- 不加载旧ZERO_PRESET，不恢复旧START建立yaw原点的逻辑。后续START不重新定义yaw=0。
- ZERO允许在IDLE/HOLD且无锁存故障时执行；运动、标定、DEBUG中拒绝。
- MCU重启、确认舵机掉电/计数跳变或退出DEBUG后要求重新ZERO。通信恢复不自动恢复运动。
- 无法仅凭一次串口丢包判断舵机是否掉电；参考是否失效按“重启证据/计数不连续/调试退出”等明确条件判定。

### 3.2 START流程

START → HOMING → CALIBRATING → RUN。

- 首次ZERO后仍在原位时，HOMING直接通过停稳检查，不先释放已有目标。
- 有有效历史标定时，回零沿用最近的几何+补偿映射，冻结比例学习，低速返回q=0。
- START是否被拒绝，判据是**映射是否可信**，不是当前位置偏了多少。
  - 拒绝条件：ZERO无效或已作废、无四路新鲜反馈、检测到计数不连续/舵机掉电、补偿映射不可用。
  - 允许条件：ZERO有效且计数连续。即使当前计数已明显偏离ZERO，也应从最近的几何+补偿映射低速回到q=0——HOMING存在的意义就是这件事。
  - 只有偏离大到该映射已无法安全插补时才拒绝，初版门限为任一路|Δp|超过500 counts（约6.9 mm绳长）；此时提示“姿态超出可安全回零范围，请在物理零位重新ZERO”，而不是笼统报故障。
  - 20 counts量级（约0.28 mm）只用于判断“是否仍在原位、HOMING能否直接通过停稳检查”，不用于拒绝START。
- 回零过程用同一限速插补器、保护及近端目标机制，不把四路直接跳到未补偿的p_zero。
- 回零结束后标定四路静态Load至55～65；该范围是60目标的初始试验恢复带。
- 标定记录基于固定ZERO的补偿，重复START不得把上一次补偿再累计一次。
- 完成后只更新标定数据、会话号和就绪状态，不修改ZERO计数或yaw原点。
- START过程中收到TARGET返回NOT_RUNNING，不排队到标定结束后突然执行。
- 标定超时或达行程上限仍不满足要求，进入FAULT，不返回成功。

### 3.3 内部状态和命令权限

| 状态 | 行为 | 允许的主要操作 |
|---|---|---|
| IDLE | 不主动运动，无有效运行会话 | HELLO/STATUS/ZERO/START/TORQUE/DEBUG/参数 |
| HOMING | 限速回零，冻结比例学习 | HB/STOP/STATUS |
| CALIBRATING | 静态小步标定 | HB/STOP/STATUS |
| RUN | 最新目标跟随；无新目标时保持当前参考 | TARGET/HB/STOP/FEED/STATUS/允许运行中参数 |
| PAUSED | 目标时效到期：停在最后目标，参考不再推进；会话、ZERO、标定全部保留 | TARGET/HB/STOP/FEED/STATUS/参数 |
| STOPPING | 有界减速，冻结补偿学习 | STOP/HB/STATUS |
| HOLD | 停稳保持，会话已作废，不自动学习 | ZERO/START/STATUS/TORQUE/DEBUG/参数 |
| FAULT | 禁止新运动，记录现场 | STOP/STATUS/RESET/TORQUE,0 |
| DEBUG | 总线透传，Core1交出Serial1 | 原始帧；+++加换行退出 |

STOP使步进立即停止、清空目标并立即作废会话；舵机根据反馈质量执行有界减速或故障保持。
HOLD再次启动必须显式START，重新回零标定。普通STOP后不重新ZERO，除非参考已失效。

**TARGET时效与心跳时效必须分开处理，两者后果不同等：**

| 到期项 | 语义 | 动作 | 会话 |
|---|---|---|---|
| TARGET TTL | “上位机暂时没给新目标” | 停在最后目标，参考冻结，不发新轨迹目标；恢复TARGET后从当前参考平滑继续 | **保留** |
| HB TTL | “上位机确实不在了” | 清目标、有界减速、进入HOLD；步进停止 | 作废 |

理由：上位机一次卡顿、一次拖动停顿、一次日志写盘抖动都可能让TARGET间隔超过TTL，而重新建立会话要付一次回零加最多30 s标定。把两件事绑在一起，等于让“暂停”的成本等于“重启”，上位机的实时发送开关也就无法做成无损的冻结/恢复。

PAUSED是RUN的子集：状态、会话、ZERO、标定、补偿全部保留，只是`target_age_ms`超过TTL后参考停止推进并置`paused=1`。PAUSED期间收到新TARGET且session有效即回到RUN，不要求START，不重新标定，不重新定零。STOP仍然可以随时把PAUSED打成HOLD。
RESET只在故障原因已消失、反馈恢复且停止时清除锁存，不开启转矩、不运动、不自动START。
TORQUE,0停止两类电机并作废标定/会话；为了避免手动搬动后误回零，同时作废ZERO。
TORQUE,1在停止状态接管当前实际位置后开转矩，不恢复运行。此命令是独立开关，不恢复INIT模式。
DEBUG进入前停止步进并确认舵机停止；退出重新核对总线，清除ZERO/标定/会话。

## 4. 补偿模型与标定

### 4.1 唯一目标公式

以ZERO时的几何基准为唯一基准，正补偿c表示额外收绳：

```text
ell_i(q) = 原XY+yaw逆解给出的有效绳长
p_nom_i(q) = p_zero_i + epsilon_i * K * (ell_i(q) - ell_zero_i)

Lratio_i(q) = geometry.inverse(x,y)[i] + Lfixed_i
Lratio0_i = geometry.inverse(0,0)[i] + Lfixed_i
c_i(q) = alpha_i * c0_i * Lratio_i(q) / Lratio0_i

p_goal_i(q) = round(p_nom_i(q) - epsilon_i * K * c_i(q))
```

- `c0_i`是**有符号量**：正=相对ZERO额外收绳（解欠张紧），负=额外放绳（解过张紧）。初版允许范围`-c_max <= c0_i <= c_max`，正负共用同一个`comp_max_counts`。
- `alpha_i`也是**有符号量**，范围`-1.5..1.5`，初值1。只有alpha可取负，在线学习才能把一条过紧的绳从“收绳”连续拉到“放绳”而不必重新标定；若alpha只能为正，它永远只能缩放收绳量，RELEASE在c接近0时就是空转，Load保持>100直到超时进FAULT。Lratio必须正。
- 补偿必须双向。若沿用“c0_i>=0”且alpha∈[0.5,1.5]（两者都非负），补偿恒≥0，只能越收越紧：ZERO时就落在65以上的那一路没有任何放松手段，第4.2节只能判失败；第4.3节的RELEASE状态在c≈0时是空转，Load保持>100直到超时进FAULT。这是设计缺陷，不是标定技巧问题。
- Lfixed_i初版为0，代表以正的几何跨距作为受拉长度代理；不是声称真实全部受拉长度已知。允许停机填写实测固定受拉路径。
- 禁止用可能为负的XY+yaw有效绳长直接作比例分子/分母。
- 此代理忽略yaw包绕对弹性长度的影响，必须通过独立yaw试验验证；未通过前缩小yaw范围，不以扩大残差容差掩盖问题。
- 量化一下这个代理到底值不值得：yaw±30°时yaw项对有效长度为±3.66 mm，与Lratio本身的变化量同量级；但在半径10 mm、yaw±30°的首版区间内，`Lratio_i/Lratio0_i`的整段变化不超过±3%，乘到c0≈1 mm上只有约0.03 mm。首版可以**先按常数补偿实现**（取`c_i(q)=alpha_i*c0_i`），把乘法比例留到yaw试验通过、c0量级确认以后再打开，用开关而不是改公式。这样标定、学习、限幅三条链路的首个版本都少一个变量，回归也更容易定位。
- 所有目标从绝对参考计算后最后一次舍入，不累计舍入后的counts。
- 本版统一采用上述p_zero基准，避免实现者混用“带载目标基准”而重复加c0。
- 数值例：epsilon=−1、p_zero=2000、K=72.433、c0=1 mm，则零位目标约2072；反复START或反复发送零位目标，不能变成2144。

### 4.2 标定算法

1. 四路先沿用当前安全保持目标，不先统一松绳；第一次可从p_zero接管。
2. 保留当前目标g_i，读取四路位置/速度/Load，按时间判断静止。
3. 初始门控：速度幅值<=100寄存器单位，连续100 ms位置漂移<=4 counts；这些只作初始台架参数，不移植旧状态机。
4. 步长自适应，不用固定小步。距恢复带边界超过20 counts时用24 counts快相收/放；进入边界±20 counts后降到4 counts精修；2 counts只用于“已经很接近但仍反复越带”的最后微调。
   - 必须这样改的理由：固定2 counts/步、单步1 s、总时限30 s，一个START周期最多只能推进30×2=60 counts≈0.83 mm；而第8步给出的c0上限是350 counts≈4.83 mm。两个数字差一个数量级，真遇到松绳的场合标定必然超时进FAULT，而350 counts这个上限永远触发不到。
   - 快相步长与单步等待要一起定：24 counts按1000 counts/s的预算约24 ms就走完，用1 s等它是浪费，快相单步等待上限取300 ms；4 counts精修受伺服死区影响，才用1 s。
5. 每次只改变一条绳，循环检查其他三条；变化后重新等待静止，不假定调一路只影响一路。
6. 四路同时处于55～65且连续稳定300 ms，才算本次标定完成。
7. `c0_i = −epsilon_i*(g_i−p_zero_i)/K`，**有符号**；同时记录g_i、实际p_cal_i、Load均值、目标与实际偏差、时间及标定版本。
8. 行程与时间预算（三者必须同时成立，缺一即为设计错误）：
   - 行程上限 `|c0_i| <= comp_max_counts = 350 counts`（约4.83 mm），正负共用；
   - 快相最多20步×24 counts = 480 counts（覆盖350上限并留余量），精修最多15步×4 counts，总步数上限35步；
   - 总时限30 s = 快相15 s + 精修15 s；任一维度先耗尽（时间或步数）即判本次标定失败，并在故障记录里说明耗尽的是哪一项。
9. 失败条件：任一路`|c0_i|`达到`comp_max_counts`、模型失效、反馈缺失、或第10步的姿态偏移超限时失败，不修改ZERO来消除误差。
   - `c0_i < 0`本身**不再**是失败条件——它是放松过紧绳索的唯一手段，只有低于`−comp_max_counts`才失败。
10. 姿态偏移验收（与第2.3节的收敛）：标定期间用正解估计的|Δx|、|Δy|、|Δyaw|上限初版取0.5 mm、0.5 mm、0.5°。超限即判失败并保留旧标定，不允许为了“四路都进带”而放行。四路一起收绳必然把平台推离ZERO，这条上限是允许它偏多少的唯一约束。

若初始Load已在恢复带且c0接近0，允许记录该路无需新增补偿，但乘法调节对该路无效。该路后来低载时进入“需重新标定”的停止流程，不人为生成一个未经标定的非零c0，也不无界增加alpha。

台架首次标定必须通过位置标记/量具确认仍在物理零位。编码器模型不能代替这项确认；实际收绳导致平台偏离零位时，此次标定不用于扩大范围。

### 4.3 在线Load慢调节

每条绳有MONITOR、TIGHTEN、RELEASE三个内部调节状态。

| 当前条件 | 行为 |
|---|---|
| MONITOR且滤波Load<20持续200 ms | 进入TIGHTEN |
| MONITOR且滤波Load>100持续200 ms | 进入RELEASE：减小c，必要时跨过0转为放绳 |
| TIGHTEN且负载进入55～65 | 返回MONITOR |
| TIGHTEN越过65 | 转RELEASE，防止一次越过恢复带后继续收绳 |
| RELEASE且负载进入55～65 | 返回MONITOR |
| RELEASE低于55 | 转TIGHTEN；每次更新仍限幅，避免大步来回 |
| 未触发且处于20～100 | 保持alpha，不宣称必然贴近60 |

TIGHTEN使alpha向`alpha_max`方向变化，RELEASE使alpha向`alpha_min`方向变化；因为`alpha_min<0`，RELEASE可以把`c=alpha*c0`从正值连续拉到负值，从而真正放绳，而不是只把收绳量减半。全程受`|c|<=comp_max_counts`与补偿速度上限约束。

初始低通时间常数100 ms，使用实际dt：filtered += dt/(tau+dt)*(sample-filtered)。丢包不更新滤波器，也不累计确认时间；超过反馈门限清除连续确认。

在线alpha范围-1.5～1.5（有符号，初值1）。**变化率改用“每窗口修正量占当前c的百分比”**（初版≤10%/s），不再用绝对0.02/s：绝对速率乘上c0后量纲会随标定结果放大，c0从1 mm变成4.83 mm时行为差近5倍，且永远算不准恢复时限。另限制补偿引起的额外目标速度<=10 counts/s，两者取较严格者。触发后回到恢复带才停止学习，补偿本身始终保留。

这三个限制必须和恢复时限算得通，否则“恢复”永远走不完就被判超时：

```text
每个恢复窗口内最大可修正量
  = min(comp_step_frac * |c|, comp_rate_counts) * recovery_timeout_ms / 1000
```

代入初值（comp_step_frac=0.1/s、c=1 mm=72.4 counts、comp_rate=10 counts/s、30 s），结果约217 counts≈3 mm，够用。若仍沿用绝对0.02/s，则只有约43 counts≈0.6 mm——低Load需要的修正只要超过0.6 mm就必然`LOAD_RECOVERY_TIMEOUT`，与“触发后回到恢复带才停止学习”直接冲突；同时补偿上限350 counts按10 counts/s要走35 s，也超过30 s。

因此必须同时落实两条：

- `recovery_timeout_ms`提高到不少于`comp_max_counts/comp_rate_counts`的1.5倍（初版取45～50 s），保证补偿走满也能在窗口内完成；
- `PARAM_SET`校验 `min(comp_step_frac*|c|, comp_rate_counts) * recovery_timeout_ms/1000 >= 100 counts`，不满足整组拒绝并返回`INVALID_CONFIG`，不能留到运行中才发现。

学习周期20 Hz，保护100 Hz。第一版仅实际停稳时学习；通过台架后可开启低速匀速学习，初始门控为参考XY速度<=1 mm/s、yaw速度<=2°/s且无加减速/换向，持续200 ms。参数可读，默认低速运动学习关闭。

学习门控不满足时冻结alpha，不清零。RUN中滤波Load>100持续200 ms时置load_pause，保持状态为RUN但参考有界减速至静止；暂停路径推进后允许有界恢复调节。记录触发通道，只有这些通道回到55～65、其他通道无触发异常、反馈/模型有效且最新目标与HB仍有效时，才从静止平滑继续。恢复时限30 s，超时进入FAULT并报告LOAD_RECOVERY_TIMEOUT；缺目标或HB则按普通停止进入HOLD。普通STOP/FAULT/HOLD始终冻结学习，并优先清除load_pause，绝不因负载恢复自行复活。硬过载随时有效，不等待学习条件。
Load方向按单路静止收绳试验校验；原始带符号值用于识别驱动状态，幅值用于阈值保护，不能仅凭低幅值断定绳松。

四路候选补偿统一合并后检查速度、计数和位姿估计偏移，任何一项不通过则拒绝本次学习增量。禁止分别钳制四路终点后继续声称保持原轨迹。alpha/c达到界限仍持续异常时停止并报告COMP_LIMIT。

### 4.4 观测和模型边界

- 每拍检查实际计数相对已发目标的跟踪误差；张紧造成的稳定目标误差需记录，不能把它机械地要求为0。
- 20 Hz运行现有联合正解，输出q_est、valid、残差及观测时间。使用真实反馈，不把q_ref或补偿后的命令当成实测姿态。
- 首版保留ZERO定义的编码器→绳长映射；不直接用“命令补偿c”冒充实际弹性伸长来校正观测。
- 不同时启用旧SERVO_COMPLIANCE逻辑和新补偿，避免重复补偿。
- 若标定后现有正解因真实柔度产生稳定偏差，记录独立测量结果后再增加经过验证的观测柔度模型；本计划的首版不通过偷偷重置ZERO/扩大容差解决。
- 首轮测试区间为hypot(x,y)<=10 mm且abs(yaw)<=30°；这是试验限制，不是已认证安全区。扩大范围必须通过任务10的验证。
- 故障判据中涉及位姿的值都明确标注“模型估计”；真正的机械位姿精度单独验收。

## 5. 连续规划及每拍工作

### 5.1 规划状态

保存q_ref、v_ref、最新目标q_target、已发四路目标及参考速度、alpha、反馈年龄、参数版本。
第一次启动从确认的当前姿态起步；目标更新不重置速度、不重置alpha、不重新标定。
固定目标、静止起步时沿任务空间直线推进；目标在运动中改变时允许短暂平滑转向曲线，不能同时要求瞬间改方向、严格直线和有限加速度。
到达最新目标后保持，下一目标立即重新推进，无逐点DONE握手。

### 5.2 限制关系

固定线段可写q=q0+s(qg−q0)，所有轴共享进度s。精确IK得到每拍绳长。
完整雅可比J是4×3，XY列沿用原解析式，yaw度单位列为YAW_CABLE_SIGN_i*7*pi/180。
绳速为J*qdot；计数速度还应包含预紧变化，不能只给几何部分限速：

```text
p_dot_i = epsilon_i*K*(J_i*q_dot - c_dot_i)
p_ddot_i含J变化与c_ddot影响；实现用候选目标及参考速度的有界差分检查。
```

在线规划采用保留速度的三自由度有限加速度目标跟随；静止起步时用共同缩放得到目标速度，使用制动距离提前减速。
新目标、工作区边界、单路限速和补偿限速都由一个候选轨迹检查器处理；优先减慢全局进度，无法找到连续可行下一步时进入STOPPING。
不采用每拍将参考重置为有噪声的反馈位置，也不对某一路目标独立裁剪后继续前进。

必须在移动前保留制动余量：v²/(2a)及控制/通信延迟期间可能继续运动的距离。新目标落在身后时允许先减速再反向，不瞬间反转。
浮点参考做速度/加速度限制，最终整数目标允许±1 count量化误差；不要用整数二阶差分把量化误判为机械超加速度。

### 5.3 每个100 Hz控制拍

1. 检查高优先级停止标志；同步读取四路56～66反馈。
2. 更新新鲜度、Load滤波、状态位及快速保护；检查目标/心跳年龄。
3. 按状态推进HOMING、CALIBRATING或RUN；20 Hz更新可学习的alpha和联合正解。
4. 取最新目标，推进连续参考，精确逆解，加入补偿，检查所有约束。
5. 一次同步写41～47，发布共享快照；Core0独立发送遥测。

常规控制拍最多一次同步读、一次同步写。少量转矩切换和模式探测只在状态迁移时执行，并计入延迟预算。
无任何变化时可跳过同步写；过期/故障时不发送新的正常轨迹目标。
禁止每拍串口printf、动态内存分配、EEPROM写、阻塞式等待到位、逐路电压温度读、持续清空命令队列。

### 5.4 频率预算与调度

| 项目 | 字节 | 1 Mbps、8N1时间 |
|---|---:|---:|
| 四路同步读请求 | 7 | 0.07 ms |
| 四路11字节反馈，每帧`FF FF ID LEN ERR DATA CHK`共16字节 | 64 | 0.64 ms |
| 四路同步写，每路ID+7字节，含8字节帧开销 | 40 | 0.40 ms |
| 合计 | 111 | 1.11 ms |

上表按FTServo 2.0.0的实际帧长计算（同步读请求是`FF FF FE LEN ADDR SIZE ID0..ID3 CHK`，7字节，不是早期草稿写的12字节），但仍然只是估算：实测值以任务7的`read_us/write_us/cycle_us`为准，不要拿这张表当验收基准。

纯线路上限约833 Hz；不是实际控制带宽或舵机机械响应频率。
100 Hz有8.8 ms供处理、应答间隔和调度；200 Hz有3.8 ms。
实测FTServo的整包/逐字节超时行为，不能仅依据IOTimeOut=3 ms就断定整拍<=3 ms。

用固定截止时间唤醒Core1；若FreeRTOS tick分辨率不足，则用esp_timer唤醒任务，定时器回调只通知，绝不访问总线。
dt来自单调时钟；过期拍不连续补跑历史轨迹点。第一次超期禁止追加路径进度并记录；连续3次超期进入停止/故障策略。
记录read_us、calc_us、write_us、cycle_us、lateness_us、最大值、超期计数，另统计20 Hz正解拍。

100 Hz台架目标：正常连续10分钟cycle最大值<8 ms且无deadline miss；200 Hz启用条件为最大值<4 ms且无miss。记录样本最大值不是硬实时证明。
丢包及人为延迟单独测量，要求有界退出和停止，不要求故障拍仍达到正常吞吐率。

## 6. 初始参数及保护

下表除用户指定20/60/100以外均为首版台架初值，进入实际使用前须按测试调整。不能由这些数值推断硬件安全认证。

| 参数 | 初值/约束 |
|---|---|
| control_hz | 100；停机可改50/100/200，200需时序验收 |
| estimator_hz / learn_hz | 20 / 20 |
| telemetry_hz | 10；可选20，受输出预算限制 |
| vmax_xy / amax_xy | 5 mm/s / 10 mm/s² |
| vmax_yaw / amax_yaw | 10°/s / 20°/s² |
| vmax_count / amax_count | 1000 counts/s / 2000 counts/s²，指几何和补偿合计 |
| home_vmax_xy / home_vmax_yaw | 2 mm/s / 5°/s，计数上限500 counts/s |
| Load低触发/目标/高触发 | 20 / 60 / 100 |
| 恢复带 | 55～65；须满足low<recover_low<=target<=recover_high<high |
| 触发持续时间 / 滤波tau | 200 ms / 100 ms |
| alpha范围 / 变化率 | −1.5～1.5 / 每窗口不超过当前c的10%（替代固定0.02/s，见第4.3节） |
| 补偿单独速度上限 | 10 counts/s，且服从总计数限速 |
| 补偿行程上限 | 相对固定ZERO额外收/放各350 counts（**有符号**，正负共用），禁止每次标定重置基准后累加 |
| 标定步长 | 自适应：距带>20 counts用24、进入±20用4、最后微调用2；不得用固定2 counts |
| 标定单步时限 / 总时限 | 快相300 ms、精修1 s；总时限30 s = 快相15 s + 精修15 s，总步数上限35步 |
| 标定姿态偏移上限 | \|Δx\|≤0.5 mm、\|Δy\|≤0.5 mm、\|Δyaw\|≤0.5°（正解估计，超限判本次标定失败） |
| START拒绝门限 | 任一路\|Δp\|>500 counts（约6.9 mm）才拒绝回零，不用20 counts拒绝START |
| 软件硬过载门限 | 原始幅值>=200持续30 ms；>=300单个有效样本立刻故障 |
| 完整反馈最大年龄 | 30 ms；首次缺帧冻结新进度/学习，到时限锁存故障 |
| 心跳期限 / TARGET默认TTL | 250 ms / 250 ms，TTL允许50～2000 ms；两者后果不同，见第3.3节 |
| 硬计数限位 | −30719..+30719，另加基于ZERO和已验证机械行程的软限位 |
| 初始运行区间 | 半径10 mm，yaw±30°，同时服从原几何范围 |
| 模型残差上限 | 暂沿用4 mm作为无效性门限，不是精度指标 |
| 增量跟踪误差故障 | 相对标定静态目标误差新增幅值>100 counts持续100 ms |
| 参考-估计位姿误差 | 相对标定基线新增XY>4 mm或yaw>4°持续200 ms则停止并检查 |

软件硬过载值是实验起点，不覆盖舵机自身温度/电压/负载保护；不可通过任意改相位或关闭保护绕过故障。

### 6.1 故障动作

| 原因 | 动作 |
|---|---|
| STOP | 冻结alpha、清目标、有界减速、进入HOLD；会话作废，不自动恢复 |
| TARGET超时 | 停在最后目标、参考冻结、进入PAUSED；会话、ZERO、标定、补偿全部保留，新TARGET到达即回RUN |
| HB超时 | 冻结alpha、清目标、有界减速、进入HOLD；会话作废，不自动恢复 |
| 软高载持续>100 | RUN内置load_pause并有界减速，静止后恢复调节；满足第4.3节恢复条件才平滑继续，普通STOP/超时优先且不自动恢复 |
| 硬过载、设备故障位 | 禁止正常目标，停止步进，锁存FAULT；可信反馈时限制为当前位置接管，不自动持续放绳 |
| 反馈失效 | 冻结所有参考/学习，停止步进、锁存FAULT；不把旧位置写成“当前实测保持点” |
| 补偿/软限位/模型不可行 | 拒绝候选步，停止并记录导致冲突的通道和约束 |
| 确认舵机掉电或计数跳变 | 作废ZERO、标定和会话，要求人工重新建立ZERO |

“停止写目标”不等于舵机已经停止：正常只下发近端点，限制未完成的在途距离；断总线时无法保证软件刹停，记录该物理限制，不宣称STOP可替代硬件急停。
软件默认不在高载时直接释放所有绳；最终机械断电/保持策略通过台架确认。
故障记录包含触发时间、4路位置/目标/Load/速度/新鲜度、q_ref/q_est、alpha/c、会话、最后目标序号、参数版本及停机执行结果。

## 7. 文件结构和接口

以下相对路径均相对于本文件页首的项目根目录。

| 文件 | 职责 |
|---|---|
| 新增src/main_rt.cpp | 两核任务、GPIO/USB启动、调用运行时；不放控制算法 |
| 新增include/rt/types.h | Pose、Feedback、Target、参数、状态、故障、Tick输入输出等纯数据 |
| 新增include/rt/config.h | 新版默认参数与校验声明，引用共享硬件/几何常量 |
| 新增include/rt/model.h | 唯一运动学入口：只用它构造 `kin::Model{MODEL_R,MODEL_r,MODEL_h,MODEL_L}` 与 `yawkin::Model`；禁止默认构造，见下方约束 |
| 新增include/rt/{protocol,trajectory,compensation,calibration,safety,controller}.h | 各纯模块接口 |
| 新增src/rt/{protocol,trajectory,compensation,calibration,safety,controller}.cpp | 对应纯C++实现，不能包含Arduino或FreeRTOS |
| 新增include/rt/schedule.h、src/rt/schedule.cpp | 纯C++控制拍截止时间、降频任务和超期策略，接受外部传入时间 |
| 新增include/rt/runtime.h、src/rt/runtime.cpp | 唯一总线拥有者、共享快照和真实时钟的适配；另含硬件急停GPIO采样与状态指示 |
| 新增include/rt/params_store.h、src/rt/params_store.cpp | NVS参数记录的schema_version/revision/校验、写失败回滚、启动读取失败用默认值告警 |
| 修改include/servo_bus.h、src/servo_bus.cpp | 新快照/签名扩展，保留旧接口；56～66解码 |
| 修改include/kinematics_yaw.h | 增加4×3雅可比公共接口，数值结果回归 |
| 修改platformio.ini | 新增esp32s3_realtime、native_rt环境，隔离旧测试与新源码 |
| 新增test/test_rt_* | 纯核心、协议、时序与故障注入测试 |
| 新增test/fixtures/rt_protocol_v2.jsonl | 两端共用的协议输入/预期输出案例 |
| 新增docs/realtime_protocol_v2.md | 从第8节落地的正式协议，固件和GUI共用 |
| 新增docs/realtime_bench_validation.md | 台架配置、测量、范围和参数结论 |

核心接口约束：

```cpp
// include/rt/types.h：统一类型，不复制旧CmdMsg。
struct Pose { float x_mm, y_mm, yaw_deg; };
struct Target {
    uint32_t seq, session;
    uint64_t received_us;
    uint32_t ttl_ms;
    Pose pose;
};
// Feedback含pos[4]、speed[4]、signed_load[4]、abs_load[4]、
// voltage[4]、temp[4]、status[4]、moving[4]、fresh_mask、sample_us[4]。
// TickInput含now_us、Feedback、可选最新Target、stop_requested。
// TickOutput含可选四路绝对目标/速度/加速度、转矩迁移请求、状态快照、故障。
// Controller::tick(const TickInput&)返回TickOutput；所有写总线由runtime执行。
// 协议输出只声明动作，不能在解析器中操作舵机。
```

运动学构造有一条必须写进代码的硬约束：`include/kinematics.h` 的 `Model` 默认参数是**旧几何**（`r=8.77`、`L=144`），而工程实际用 `r=16`、`L=89`（见 `src/main.cpp:40` 的显式构造）。新版是独立文件，最容易写成 `kin::Model m;`——不报错，但所有绳长全错。因此：

- 全工程只允许通过 `include/rt/model.h` 的工厂函数构造模型；
- 在 `kinematics.h` 里删除默认参数，或加编译期断言强制显式传参；
- 雅可比不必新写解析式：`kin::Model::jacobian(x,y,out[4][2])` 已存在，yaw 列是常数 `YAW_CABLE_SIGN[i]*7*π/180`，包装一层即可，用有限差分回归验证。

停止使用任务通知/独立原子标志，不通过可溢出的普通命令队列。
实时目标使用长度1的覆盖邮箱，包含完整seq/session/时间戳，临界区只复制结构。
参数使用完整快照+revision，在控制拍边界原子切换；一组非法更新全部拒绝，不部分应用。
Core0只能读发布的状态快照，不读Core1运动内部字段。

## 8. 协议V2：固件与GUI共同契约

### 8.1 编码与身份

- UTF-8/ASCII文本行，LF终止，允许CRLF；命令名大写、英文逗号分隔、小数点固定为英文点。
- RX单行最大512字节，TX单行最大1024字节；超长行整行丢弃至换行并报告LINE_TOO_LONG。
- 数值必须完整消费字段且有限，拒绝NaN/Inf、空字段、额外字段、越界与整数溢出。
- seq为uint32请求序号；boot为设备启动标识，session为本次START会话号；TARGET/HB必须携带session。
- seq比较使用模2^32的半区间规则；同一会话只接受更新的TARGET，重复或倒序不覆盖新目标，也不刷新其TTL。
- ZERO/START等离散动作缓存最近16个seq及结果，同seq同内容重发返回原结果，不重复执行；同seq不同内容报SEQ_CONFLICT。
- TARGET和HB不使用离散动作去重缓存。
- STOP不依赖有效session，优先执行；STOP立即作废session，晚到TARGET不得重新启动。
- START接管时建立新session并发STARTING事件，GUI据此发送HB；完成后发READY。未READY前TARGET拒绝。

### 8.2 命令

| 行格式 | 语义 |
|---|---|
| HELLO,seq | 返回版本、boot、当前session、状态及能力 |
| ZERO,seq | 原位定义零点；完成后ACK,APPLIED |
| START,seq | 请求回零标定；ACK,ACCEPTED之后用EVT报告阶段/完成/失败 |
| TARGET,seq,session,x,y,yaw,ttl_ms | 发布最新目标；不等待到点 |
| HB,seq,session | 更新有效会话心跳 |
| STOP,seq | 高优先级停止两类电机并作废会话 |
| STATUS,seq | 请求立即发布一次状态/四路快照 |
| RESET,seq | 原因消失后清除故障，不启动 |
| TORQUE,seq,0或1 | 停止状态的转矩开关，规则见第3节 |
| FEED,seq,steps | RUN中独立步进；有符号整数，0延续旧驱动连续正向语义 |
| PARAM_GET,seq | 返回当前revision及参数，必要时多行，END,seq结束 |
| CAL_GET,seq | 返回最近有效标定，四条CAL行后END,seq；没有标定则ERR,seq,CAL_GET,NOT_CALIBRATED |
| PARAM_SET,seq,base_rev,key=value,... | 在当前配置副本上应用字段，整组校验后下一拍原子生效 |
| PARAM_SAVE,seq,revision | 仅停止状态显式保存参数；不保存ZERO或声称恢复多圈参考 |
| DEBUG,seq | 停稳后透传；确认事件后停止普通文本解析，+++加LF退出 |

INIT、MOVE、PAIR、JOG及旧DIAG在新版返回UNKNOWN_COMMAND，不做隐式兼容。
首版不用JOG建立零点：TORQUE,0后手动摆正、ZERO，再START接管。
FEED运行中再次FEED返回BUSY，不覆盖正在运行的步数；STOP及故障必须终止连续FEED。

### 8.3 回复、事件和遥测

```text
ACK,41,TARGET,RECEIVED
ERR,42,TARGET,OUT_OF_RANGE
ACK,50,START,ACCEPTED
EVT,50,STARTING,session=7
EVT,50,PHASE,name=HOMING
EVT,50,PHASE,name=CALIBRATING
EVT,50,READY,session=7
EVT,51,STOPPED,reason=USER
EVT,70,DEBUG_READY
EVT,0,DEBUG_EXITED
CAL,71,rev=1,axis=1,c0_mm=1.000,g_cal=2072,p_cal=2050,load=60,t_us=123000
ACK,60,PARAM_SET,APPLIED,rev=4
INFO,40,proto=2,boot=123,session=7,state=RUN,cap=TARGET|CAL_GET|PARAM|DEBUG
```

所有应答的第一个字段是请求序号：ACK/ERR/INFO/PARAM/CAL/END 都带`seq`。命令引发的EVT带该命令的seq（例如`EVT,50,STARTING`），设备自发产生的EVT（例如`EVT,0,DEBUG_EXITED`）seq为0。STATE/CABLE不是应答，不带seq，用`sample_id`关联。

TARGET的RECEIVED只表示格式检查通过并进入邮箱。Core1仍校验session/状态/工作区；失败发带原seq的ERR；被更新目标覆盖属于正常行为，用superseded计数表示。
遥测分别报告rx_seq与applied_seq；applied表示控制器已采用该目标，不表示舵机到位或收到广播确认。
HB正常不逐条ACK，STATUS快照报告heartbeat_age_ms；错误时ERR。

默认两个快照行各10 Hz，Core0输出总预算8 KB/s，超预算先丢旧快照或降频，不阻塞控制：

- 行格式固定为 `STATE,<sample_id>,key=value,...` 与 `CABLE,<sample_id>,key=value,...`，STATE在前、CABLE在后，同一批共用同一个`sample_id`。
- STATE：boot/session/t_us/state/zero_valid/cal_valid/pose_valid、rx_seq/applied_seq、q_target/q_ref/q_est、heartbeat_age_ms/target_age_ms/paused、param_rev、fault、fault_latched/reset_allowed、load_pause、pause_reason。
- CABLE：同一sample_id、p[4]/goal[4]/speed[4]/signed_load[4]/load_filtered[4]/alpha[4]/comp_mm[4]/learn_state[4]/learn_allowed[4]、fresh_mask、age_ms[4]、voltage/temp/status、cycle_us/max_cycle_us/deadline_miss、telemetry_drop。
- 数组使用斜杠分隔；例如load=60/58/62/61，不在单值内部再使用逗号。
- 无效估计使用pose_valid=0且q_est=?；没有目标时target_age_ms=?。GUI不得将无效值画成0。
- READY之后自动发送四条CAL标定行；CAL_GET可重新获取。CAL的rev为cal_rev，与参数param_rev区分，axis取1..4，时间来自设备单调时钟。
- learn_state取MONITOR/TIGHTEN/RELEASE；learn_allowed为0/1，另按路提供freeze_reason，枚举MOVING/ACCEL/STALE/MODE/LIMIT/NONE。
- PARAM_GET每行格式PARAM,seq,rev=N,key=value,...，最后END,seq；每一行rev必须相同，GUI收全后一次发布。静态硬件/工作区信息由PARAM_GET提供，不要求猜测。
- STATE/CABLE可能因带宽分开发送，用sample_id对应，不能混成伪同一时刻数据。
- 关键故障除事件外锁存于STATE，事件丢失也能恢复显示。

PARAM_SET允许热更新速度/加速度、Load阈值、滤波tau、alpha变化率和遥测频率；完整校验所有关联字段。
运行中降低速度采用减速过渡，不瞬间缩放已有速度；提高限制不跳变参考。
运行中变更Load规则时清除触发计时、保留补偿状态，用新恢复带判断后续调节。
几何尺寸、方向、Lfixed、控制频率、硬保护和工作区只允许停止时更新；更改几何/方向/Lfixed作废ZERO/标定。
非法值或base_rev不是当前版本，整组拒绝。PARAM_SAVE不自动发生，不允许滑块拖动触发Flash写入。


参数键和单位固定如下，名称在两端不得另起别名。表列`r/w`约定读写属性，`PARAM_SET`必须按属性拒绝而不是静默忽略：

- `热`：RUN/PAUSED中可改，属于严格白名单；
- `停`：只有停止状态可改；
- `派生`：由ZERO/标定/硬件生成，任何状态都不可写，只能由CAL_GET/STATE读取；
- `只读`：静态硬件或固件标识，任何状态都不可写。

| 键 | r/w | 单位/内容 |
|---|---|
| vmax_xy、amax_xy、vmax_yaw、amax_yaw | 热 | mm/s、mm/s²、°/s、°/s² |
| vmax_count、amax_count | 热 | counts/s、counts/s² |
| load_low、load_target、load_high、recover_low、recover_high | 热 | Load原始幅值 |
| filter_tau_ms、confirm_ms、settle_ms | 热 | ms |
| alpha_min、alpha_max、comp_step_frac | 热 | 有符号倍率（初版−1.5/1.5）、每秒（窗口内修正量占当前c的比例，见第4.3节） |
| comp_rate_counts、comp_max_counts | 热 | counts/s、counts（有符号补偿的绝对值上限） |
| telemetry_hz | 热 | Hz |
| learn_while_moving | 热 | 0/1，默认0 |
| control_hz、estimator_hz、learn_hz | 停 | Hz |
| run_radius_mm、run_yaw_limit_deg | 停 | 试验圆半径、对称yaw范围 |
| workspace_side_mm | 只读 | 原菱形边长，机械常量85 |
| model_R、model_r、model_h、model_L、yaw_radius、winch_radius | 停 | mm |
| length_sign、Lfixed | 停 | 四项斜杠数组，分别为±1和mm |
| hard_load、instant_load、hard_confirm_ms、feedback_age_ms | 停 | Load、Load、ms、ms |
| heartbeat_ms、target_ttl_ms | 停 | ms |
| mechanical_min、mechanical_max | 派生 | 四项绝对计数软限位；由有效ZERO和已验证行程生成，不可写 |
| home_vmax_xy、home_vmax_yaw、home_vmax_count | 停 | mm/s、°/s、counts/s |
| calibration_timeout_ms、recovery_timeout_ms | 停 | ms，标定初始30000、恢复初始45000（须满足第4.3节约束） |
| voltage_min、voltage_max、temperature_max、firmware_version | 只读 | 硬件/固件信息，前两项0.1V、温度°C |
| step_running、step_position | 只读 | 位于STATE，分别0/1、steps |

写入`派生`或`只读`键一律返回`ERR,<seq>,PARAM_SET,NOT_RUNNING`（或`INVALID_CONFIG`，两者取一并固定），不得静默忽略——否则上位机会以为自己改成功了。`PARAM_SET`还必须校验第4.3节的约束：`min(comp_step_frac*|c|, comp_rate_counts) * recovery_timeout_ms/1000 >= 100 counts` 且 `comp_max_counts/comp_rate_counts*1000*1.5 <= recovery_timeout_ms`，任一不满足整组拒绝。

PARAM_SET热更新允许项严格白名单；未列入热更新的键仅停止时可改或只读。检测到减少机械运行范围可能使当前姿态在范围外时，拒绝更新并返回CURRENT_POSE_OUTSIDE，而不是瞬间回到新范围。
PARAM_SAVE采用带schema_version、revision和校验的完整NVS参数记录；写入失败保留旧完整记录并返回SAVE_FAILED，启动读取失败使用默认参数并告警，绝不恢复ZERO。

### 8.4 错误码闭集（两端冻结，不得各起别名）

错误行格式固定为 `ERR,<seq>,<CMD>,<CODE>`，必要时追加 `,key=value` 说明字段。下列为**完整闭集**，实现和测试只能使用这些字符串；新增码必须先改本节、`docs/realtime_protocol_v2.md` 和共享案例，并同步推进`proto`版本号。

| CODE | 含义 |
|---|---|
| `UNKNOWN_COMMAND` | 不认识的命令（含已删除的INIT/MOVE/PAIR/JOG/DIAG） |
| `PARSE` | 行格式错误、字段数不对、空字段、额外字段 |
| `INVALID_NUMBER` | 数值不是有限数，或整数溢出 |
| `INVALID_TTL` | TTL越界（允许50～2000 ms） |
| `INVALID_CONFIG` | 参数整组校验失败（含第4.3节的恢复能力约束） |
| `OUT_OF_RANGE` | 目标或参数超出当前允许范围 |
| `NOT_READY` | 会话未就绪（HOMING/CALIBRATING/PAUSED之外的未启动态） |
| `NOT_RUNNING` | 当前状态不允许该操作 |
| `NOT_CALIBRATED` | 尚无有效标定（CAL_GET等） |
| `SEQ_CONFLICT` | 同seq不同内容的重发 |
| `BUSY` | 步进或离散动作正在进行 |
| `LINE_TOO_LONG` | 超出行长上限，整行丢弃 |
| `NO_FEEDBACK` | 反馈过期，无法执行需要位置的操作 |
| `SAVE_FAILED` | 参数写入NVS失败，旧记录保持不变 |
| `CURRENT_POSE_OUTSIDE` | 收紧范围会令当前姿态落在新范围外 |
| `FAULT_LATCHED` | 存在未清除的锁存故障 |
| `LIMIT` | 行程/速度/加速度约束无法满足 |

`ACK`的动作字段同样固定：`RECEIVED`、`ACCEPTED`、`APPLIED`、`STOPPED`、`REJECTED`。

### 8.5 接口契约案例

案例落入test/fixtures/rt_protocol_v2.jsonl，至少包括：

```json
{"input":"INIT,1\n","expect":"ERR,1,INIT,UNKNOWN_COMMAND"}
{"input":"TARGET,2,7,nan,0,0,250\n","expect":"ERR,2,TARGET,INVALID_NUMBER"}
{"input":"TARGET,3,7,0,0,0,0\n","expect":"ERR,3,TARGET,INVALID_TTL"}
{"input":"PARAM_SET,4,0,load_low=120,load_high=100\n","expect":"ERR,4,PARAM_SET,INVALID_CONFIG"}
```

还须覆盖粘包、分包、CRLF、超长行、乱序seq、STOP后旧会话、START重试、参数revision竞争。错误码精确字符串由协议文档和共享案例共同固定。

## 9. 实施任务

所有任务是未来实施工作。仅写计划时不修改固件、不烧录、不操作电机。工作区已有用户未提交修改，禁止git reset或git add .；提交时只选本任务文件。

### 建议执行顺序

任务编号是交付物编号，不是执行顺序。按依赖关系应当这样推进：

1. 任务0：固化协议与错误码闭集、隔离环境、给旧基线打tag。
2. 任务1：类型与协议核心。
3. **任务5（轨迹与雅可比）提到这里**：它决定单拍的真实计算量（每拍精确IK+雅可比+候选检查），是整个计划里唯一可能推翻第6节参数表的风险点。先拿到实测数字，再决定100 Hz还是降到50 Hz。不先做这一步就按100 Hz写完全部控制器，是最容易返工的一条路径。
4. 任务2：反馈解码（此时已知每拍预算，知道超时参数该怎么定）。
5. 任务3、任务4：标定与补偿共用同一套Load语义，可以并行，但都必须先读第4.2/4.3节已更新的数值约束。
6. 任务6：安全与会话生命周期。
7. 任务7：双核运行时与实时预算。
8. 任务8、任务9：协议适配与主机仿真。
9. 任务10：台架验证。

任务之间的文件冲突：任务2改`servo_bus.*`，任务5改`kinematics_yaw.h`，两者与任务1的`rt/`目录不重叠，按上述顺序可以单线程推进，不需要并行代理。

### 任务0：隔离环境和建立基线

文件：platformio.ini；新建docs/realtime_protocol_v2.md和test/fixtures/rt_protocol_v2.jsonl。

- [ ] 保存git status和现有差异清单，确认当前工作区就是复用基线，不从旧HEAD丢弃未提交XY/yaw修改。
- [ ] 在现有未提交改动之外给复用基线打一个tag（如`rt-baseline-2026-12-01`），后续共用文件（servo_bus、kinematics_yaw）每次改动都能和它做diff；旧版固件因此才有真正的对照物。
- [ ] 固化本计划第8节协议、8.4节错误码闭集与共享案例，GUI从该协议实现。错误码必须在写第一行代码前冻结。
- [ ] 添加esp32s3_realtime环境，继承现有板卡/FTServo配置；源码过滤仅main_rt.cpp、servo_bus.cpp、stepper.cpp、rt/*.cpp，排除旧main/protocol。
- [ ] 添加native_rt环境，只编译纯rt模块，排除runtime.cpp；test_filter=test_rt_*。旧native增加test_ignore=test_rt_*。
- [ ] 两个native环境与板卡环境显式对齐C++标准（如`-std=gnu++17`），避免主机端用上板端编不过的语法。
- [ ] 运行旧基线，记录实际数量和失败，不预先填写“通过”。

```powershell
Set-Location 'C:\Users\admin\Documents\PlatformIO\Projects\RCM-endoholder'
& "$env:USERPROFILE\.platformio\penv\Scripts\pio.exe" test -e native
& "$env:USERPROFILE\.platformio\penv\Scripts\pio.exe" run -e esp32s3_n8r8
python -B -m unittest discover -s reference/kinematics/ideal_cable_model -p test_model.py
python -B -m unittest discover -s reference/kinematics/xy_yaw_model -p test_model.py
```


PlatformIO过滤必须同时修改旧板卡环境，否则旧环境默认会把新增main_rt.cpp也编进去：

```ini
; 在现有旧板卡环境中增加，不替换其原有其他配置：
[env:esp32s3_n8r8]
build_src_filter = +<*> -<main_rt.cpp> -<rt/*>

; 新环境继承硬件与库依赖，但覆盖源码过滤：
[env:esp32s3_realtime]
extends = env:esp32s3_n8r8
build_src_filter = -<*> +<main_rt.cpp> +<servo_bus.cpp> +<stepper.cpp> +<rt/*.cpp>

; 追加独立纯核心测试环境：
[env:native_rt]
platform = native
test_framework = unity
test_build_src = true
test_filter = test_rt_*
build_src_filter = -<*> +<rt/*.cpp> -<rt/runtime.cpp>
build_flags = -Wl,-static
```

现有[env:native]只追加test_ignore=test_rt_*，保留其原有过滤、测试桩与链接选项。不得在同一ini中重复声明已经存在的节名。

验收：旧版构建/测试基线明确；新版过滤不会重复链接两个setup/loop。

### 任务1：数据类型、参数及协议核心

文件：include/rt/types.h、config.h、protocol.h；src/rt/protocol.cpp；test/test_rt_protocol/test_rt_protocol.cpp。

- [ ] 先写可运行失败用例：上述4条协议案例、浮点溢出、seq回绕、超长行恢复、无INIT。
- [ ] 定义统一类型与参数完整校验函数，纯C++不得包含Arduino。
- [ ] 实现有界行缓冲、完整字段校验及命令解析；解析器只返回类型化命令/错误。
- [ ] 实现参数副本更新、revision检查和原子生效请求。
- [ ] 执行目标测试并确认失败→通过；提交仅这些文件。

运行：pio test -e native_rt -f test_rt_protocol。
验收：错误输入无动作；参数集合满足low<55<=60<=65<high等当前配置对应关系，不写死只能55/65。

### 任务2：反馈解码与总线接口

文件：include/servo_bus.h、src/servo_bus.cpp；新增include/servo_feedback.h；test/test_rt_feedback/test_rt_feedback.cpp。

- [ ] 对11字节反馈块写解码测试：位置−4096、负速度、Load方向bit10、电压/温度/状态/移动标志。
- [ ] 从FTServo读包中保留校验结果，将原始块送入纯解码函数，保留旧load幅值接口。
- [ ] 增加每轴时间戳、新鲜掩码及同步写逐路加速度接口；旧签名继续默认SERVO_MOVE_ACC。注意FTServo 2.0.0的`SyncWritePosEx(ID[],N,Position[],Speed[],ACC[])`本来就收逐路加速度数组，写的是41～47共7字节（含44～45运行时间=0），本任务只是把`servo_bus.cpp`里的固定值换成数组，不新增报文。
- [ ] 确认正常拍无逐台电压/温度读；扩展反馈不依赖电流。
- [ ] 运行新测试和旧device_math测试，并**跑完整的旧native**——`test/test_motion_integration`直接`#include "../../src/main.cpp"`并自己实现了一份`ServoBus`桩，`servo_bus.h`的成员或签名一改它就会编译失败，必须同步更新桩并保持全绿。

关键测试输入：position_raw=0x9000→−4096；load_raw=0x043C→signed_load=−60、abs_load=60。
运行：pio test -e native_rt -f test_rt_feedback；pio test -e native -f test_device_math。
验收：单路丢包保留其值但年龄增加，绝不标成新鲜；syncWrite成功只表示发送，不表示硬件已接收。

### 任务3：ZERO与启动标定核心

文件：include/rt/calibration.h；src/rt/calibration.cpp；test/test_rt_calibration/test_rt_calibration.cpp。

- [ ] 先测试ZERO只更新参考、不产生命令、不修改yaw原点以外的电机计数。
- [ ] 实现固定ZERO基准、首次/重复START的回零准备条件；START拒绝判据按第3.2节（映射不可信才拒绝，不用20 counts挡回零）。
- [ ] 实现**自适应步长**（24/4/2 counts快相→精修→微调）、100 ms静止门控、四路300 ms共同恢复带确认，以及“时间或步数先耗尽”的双重失败判据；不得写死固定2 counts。
- [ ] 记录有符号c0/g_cal/p_cal/Load/误差及标定期间的正解姿态偏移，覆盖c0=0、c0<0（放松）、±上限、姿态偏移超限和反馈缺失。
- [ ] 用假反馈执行10次START，确认参考不变、补偿不递增叠加。
- [ ] 执行测试；只提交本任务文件。

运行：pio test -e native_rt -f test_rt_calibration。
验收案例：全部Load=60且静止满300 ms才完成；一条Load=15时不能在30 s/35步内提前完成且失败原因指明是时间还是步数耗尽；一条Load=150时靠**负c0放松**回到带内而不是直接失败；四路进带但姿态偏移超过0.5 mm时判失败。

### 任务4：比例前馈与滞回学习

文件：include/rt/compensation.h；src/rt/compensation.cpp；test/test_rt_compensation/test_rt_compensation.cpp。

- [ ] 先写公式金样、触发/恢复、dt缩放和冻结用例。
- [ ] 实现c=alpha*c0*Lratio/Lratio0及唯一目标合成公式，**c0为有符号量**，正为收绳、负为放绳。
- [ ] 实现MONITOR/TIGHTEN/RELEASE、低通、有效时间确认、有符号alpha与补偿速度限制；RELEASE必须能让c跨过0真正放绳（alpha取到负值），不能只是“禁止增加收绳”。
- [ ] 实现反馈失效/加减速/换向/未通过运动学习开关时冻结。
- [ ] 实现候选补偿统一验收与COMP_LIMIT，确保目标更新不重置alpha。
- [ ] 把第4.3节的恢复能力约束写成参数校验并做失败用例：`min(comp_step_frac*|c|, comp_rate_counts)*recovery_timeout < 100 counts`或`comp_max_counts/comp_rate_counts*1.5 > recovery_timeout`时，PARAM_SET必须整组拒绝。
- [ ] 运行以下完整数值核对及native测试。

```python
def compensation(c0, alpha, length, length0, c_max, alpha_max=1.5):
    if not (-alpha_max <= alpha <= alpha_max) or abs(c0) > c_max:
        raise ValueError("invalid calibration")
    if min(length, length0) <= 0:
        raise ValueError("invalid length ratio")
    return alpha * c0 * length / length0

assert abs(compensation(1.0, 1.0, 60.0, 50.0, 350.0) - 1.2) < 1e-12
assert abs(compensation(1.0, 1.1, 50.0, 50.0, 350.0) - 1.1) < 1e-12
assert abs(compensation(-1.0, 1.0, 50.0, 50.0, 350.0) + 1.0) < 1e-12  # 标定即为放松
assert abs(compensation(1.0, -0.5, 50.0, 50.0, 350.0) + 0.5) < 1e-12  # 在线学习跨零放绳
```

运行：pio test -e native_rt -f test_rt_compensation。
验收：Load=19持续不足200 ms不动作；触发后Load=25仍继续；到60停止；Load=101触发减小alpha；50和100 Hz运行同样1秒得到近似同一alpha变化。

### 任务5：任务空间连续轨迹

文件：include/kinematics_yaw.h；include/rt/trajectory.h；src/rt/trajectory.cpp；test/test_rt_trajectory/test_rt_trajectory.cpp。

- [ ] 先写固定直线中点、运动中改目标、反向、yaw跨符号、停止和边界制动测试。
- [ ] 包装已有雅可比，不重写解析式：`kin::Model::jacobian(x,y,out[4][2])` 已经存在，yaw列是常数`YAW_CABLE_SIGN[i]*7*π/180`。加一层`yawkin`包装成4×3，用有限差分回归验证，明确yaw单位为度。
- [ ] 实现保留q_ref/v_ref的在线限速限加速度参考，静止起步使用共同进度。
- [ ] 对每拍精确IK目标与补偿合计检查计数速度/参考加速度、行程和制动余量。
- [ ] 实现统一减速和候选步拒绝，不独立截断四路后继续。
- [ ] 测试随机合法目标流与确定性急反向流，记录误差与约束峰值。
- [ ] **在ESP32-S3实机上测量单拍纯计算耗时**（精确IK + 雅可比 + 候选检查 + 正解），输出到`docs/realtime_bench_validation.md`；这是决定100 Hz还是50 Hz的唯一依据，必须在写控制器前拿到（见第9节执行顺序第3条）。

运行：pio test -e native_rt -f test_rt_trajectory。
验收：−20到20的中点用IK(0,0,0)而非四路端点均值；目标更新不使速度瞬间归零；−270到+270不变成−180最短路；初始试验工作区外目标必须拒绝。
注：大范围数学用例在纯规划测试专用宽范围参数下执行，硬件默认仍为半径10 mm/yaw±30°。

### 任务6：安全策略和会话生命周期

文件：include/rt/safety.h、controller.h；src/rt/safety.cpp、controller.cpp；test/test_rt_safety/test_rt_safety.cpp；test/test_rt_controller/test_rt_controller.cpp。

- [ ] 先写状态迁移表测试，特别是STOP后旧TARGET、START未完成时TARGET、复位不运动。
- [ ] 实现第3节状态、固定ZERO、会话、目标/心跳期限、故障现场，以及RUN内load_pause恢复流程；用STOP打断恢复后不得自行续跑。
- [ ] 实现软高载停稳、硬过载、跟踪误差、模型失效、反馈过期和计数边界。
- [ ] 明确缺反馈时只冻结近端命令而不能假装已经刹停，停步进输出始终有效。
- [ ] 组合规划/补偿/标定模块；一个tick只有一份最终执行器输出。
- [ ] 运行故障注入：单路掉包、三拍过载、方向异常、参考跳变、alpha耗尽。

运行：pio test -e native_rt -f test_rt_safety；pio test -e native_rt -f test_rt_controller。
验收：每个故障都有唯一可测试处置、锁存现场和恢复条件；关键状态不会因为事件队列丢包而消失。

### 任务7：双核运行时与实时预算

文件：src/main_rt.cpp；include/rt/runtime.h；src/rt/runtime.cpp；include/rt/schedule.h；src/rt/schedule.cpp；test/test_rt_runtime/test_rt_runtime.cpp。

native_rt中测试真实纯schedule和controller模块，使用假时钟及输入输出适配；Arduino/FreeRTOS运行时通过板上时序测试验证，不能用重写一份调度算法的假对象冒充测试生产代码。

- [ ] 用假时钟/邮箱测试Core1决策顺序、目标覆盖、停止优先级和超期不补跑。
- [ ] 实现Core0仅解析/输出、Core1唯一总线所有权和单槽目标邮箱。
- [ ] 每拍限制离散命令处理数为1；STOP独立标志，普通参数/状态请求不得饿死运动。
- [ ] 设置无堆分配的快照和环形事件缓冲；故障持续保留在共享状态。
- [ ] 添加耗时统计和20 Hz降频任务，确认不按累积tick盲目推进。
- [ ] 加一个**硬件急停输入**：GPIO普通输入（常闭按钮或干接点即可），Core1每拍最先采样，按下即置STOP标志、停步进；软件STOP不能替代它，但有了它才有一个不依赖USB和协议栈的停止路径。
- [ ] 加一个**状态指示**：至少FAULT/HOLD/RUN三态可辨（单灯闪码或三色灯），台架调试时不看串口也能知道当前状态。
- [ ] 接入`params_store`：PARAM_SAVE写NVS（schema_version+revision+校验），写失败保留旧记录并返回SAVE_FAILED，启动读取失败用默认值告警且绝不恢复ZERO。
- [ ] 编译新旧环境；在未连接执行器时检查上电不自行归零/运动。

运行：pio test -e native_rt -f test_rt_runtime；pio run -e esp32s3_realtime；pio run -e esp32s3_n8r8。
验收：1000条TARGET突发只采用最后有效目标，不排队走1000点；STOP延迟不随目标数量增长。

### 任务8：新协议适配、步进与DEBUG

文件：src/main_rt.cpp、src/rt/runtime.cpp；test/test_rt_integration/test_rt_integration.cpp；docs/realtime_protocol_v2.md。

- [ ] 用真实协议解析器+假总线+假步进完成完整会话测试。
- [ ] 接入ACK/ERR/EVT、离散动作去重、参数revision、快照输出及带宽限制。
- [ ] 适配Stepper::feed/stop和事件，STOP在两核侧均不会因队列满失效。
- [ ] 接入DEBUG安全切换，只有确认Core1交出Serial1后透传；退出清除参考。
- [ ] 确认新环境不解析旧INIT/MOVE/DIAG且GUI无依赖。
- [ ] 运行共享协议案例与新旧环境回归。
- [ ] **录制一段真实串口原始字节流**（完整会话：HELLO→ZERO→START→若干TARGET→STOP），存为`test/fixtures/rt_device_trace.bin`。GUI的transport测试回放这段真机数据，比再写多少人工案例都可靠——两套实现最容易犯的错是"用同一个误解互相验证通过"。

运行：pio test -e native_rt -f test_rt_integration。
验收：上位机读取暂停不会拖慢运动；事件丢弃计数可见；连续FEED在STOP/故障/DEBUG转换时终止。

### 任务9：主机仿真与完整回归

文件：test/test_rt_simulation/test_rt_simulation.cpp；docs/realtime_bench_validation.md。

- [ ] 建立最小含滞后、死区、弹性和可注入丢包的假舵机/绳模型，用于软件约束验证。
- [ ] 执行直线、圆形目标流、随机改点、突停、反向、反复START、动态Load扰动和掉线。
- [ ] 验证在速度改变造成Load变化时学习不会错误持续收绳。
- [ ] 验证每拍目标/补偿/速度/加速度、整数边界、参考生命周期和所有协议错误。
- [ ] 运行全部native_rt、旧native、两组Python以及新旧固件构建。
- [ ] 在记录中区分仿真通过与真实设备验证，不用假模型证明真实张力范围。

运行：pio test -e native_rt；其余命令采用任务0和任务7命令。
验收：无未解释失败；所有保护分支都有明确注入用例；无重复补偿、旧目标重放或无限收绳。

### 任务10：台架标定、频率与范围验收

文件：docs/realtime_bench_validation.md；参数保存由显式PARAM_SAVE执行。

- [ ] 读取实机版本、相位、模式、多圈配置，检查方向和低速响应；记录，不盲改相位。
- [ ] 在机械零位执行ZERO/START，独立确认四路静态55～65、位置未明显偏移。
- [ ] 先只开前馈、关闭在线学习，测试中心附近XY轴向和对角线往返。
- [ ] 开启静止学习，测试20/100触发及回到55～65后停止，检查反复返回零位无持续漂移。
- [ ] 单独测试固定XY的正负yaw；代理绳长补偿不适用时保持小角范围。
- [ ] 通过外部位置/角度测量评估位姿；初始工程目标XY<=2 mm、yaw<=3°，不以编码器自洽替代。
- [ ] 在安全台架注入断目标、断心跳、单路掉包与可控阻力，核对实际停止行为和恢复。
- [ ] 连续10分钟测量100 Hz正常/最坏拍；达到第5节条件后再尝试200 Hz。
- [ ] 逐步扩大范围，记录能同时满足位姿、负载、行程和时序的区域；不得直接开放原全部几何范围。
- [ ] 固化实测参数及版本，明确哪些测试尚未通过；没有通过的模式保持关闭。

## 10. 交付与最终验收清单

- [ ] 独立esp32s3_realtime固件和可复现构建命令。
- [ ] 删除新版INIT；ZERO、START、STOP、DEBUG行为与本计划一致。
- [ ] TARGET超时只进PAUSED、保留会话；只有STOP与HB超时才作废会话并进入HOLD。
- [ ] 上位机持续改目标不等待到位，不重复放绳/张紧。
- [ ] 参考轨迹逐拍逆解，几何与补偿合计受限。
- [ ] 零位补偿不重复叠加，**双向可调**（欠张紧收绳、过张紧放绳），20/100触发后恢复至60附近，比例更新有界。
- [ ] 三处数值约束有对应测试且能复现：标定步程覆盖c0上限、alpha/补偿速率能在恢复时限内走完、TARGET与HB到期后果不同。
- [ ] 低Load、断线、快速换向不会引起无限收绳。
- [ ] 硬件急停输入可独立停止两类电机，不依赖USB链路和协议栈。
- [ ] GUI和串口工具均可独立驱动完整会话。
- [ ] 新旧测试与构建结果、时序统计、台架验证记录齐全。
- [ ] 输出模型估计/失效状态，不把Load当牛顿或承诺未经测量的运动带宽。
- [ ] 旧工程用户修改保留，提交只包含授权实施的文件。

建议提交边界：协议与参数、总线反馈、零位标定、补偿、轨迹、安全核心、运行时、集成、台架记录。每个实现提交先运行相应测试；不要将当前用户的其他未提交修改一并提交。
