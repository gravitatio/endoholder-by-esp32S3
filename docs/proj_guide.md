# ESP32-S3 四绳平台控制原理与项目说明

更新日期：2026-11-30

本文说明当前固件的运动控制模型、MOVE 与负载控制细节、坐标和方向约定，以及关键保护条件。串口命令的完整格式与收发示例见 [flow_manual.md](flow_manual.md)。

## 1. 系统概览

四个 Feetech 总线舵机通过卷轮收放绳索，联合控制球面四绳平台的X/Y位置及绕倾斜后原杆自身轴线的yaw。TB6612 驱动的两相四线步进电机负责独立进给轴；进给位置不是运动学模型中的 Z，也不随 MOVE 自动联动。

舵机顺序为 +x、+y、-x、-y，对应总线 ID 1、2、3、4；对边为 1/3 和 2/4。固件通过 USB CDC 接收行命令，通过 1 Mbps 半双工 UART 与舵机通信。状态机和双核任务属于基础调度设施，此处不展开；本文重点说明运动控制本身。

## 2. 几何模型、零点与位置换算

### 2.1 运动学

项目将四绳球面机构模型移植为 C++。当前几何参数为基座半径 R=68.90 mm、平台半径 r=16 mm、基座平面高度 h=95.75 mm、球面半径 L=89.00 mm。

逆解在原XY绳长 `f_i(x,y)` 上叠加轴向绕线量 `s_i×7 mm×θ_rad`，其中s={−1,+1,−1,+1}。正yaw使1/3收绳、2/4放绳，球面高度仍为z=sqrt(L²−x²−y²)。轴向半径7 mm、平台半径16 mm、电机卷筒半径9 mm各有用途，不能混用。

反馈由四路编码器联合估计x/y/yaw，使用有界求解并检查每路残差≤4 mm；当前控制器不调用旧二维forwardTolerant，也不扣除4 mm共模偏移。反馈不新鲜、松绳或估计无效时不报告有效位姿。MOVE最终要求x/y各误差≤4 mm、yaw误差≤4°且四路静态Load≥50；正解失败报FK_FAIL，位姿超差且有界纠正失败报LANDING_FAIL。

这是恒定半径绕线量与XY叠加的工程简化模型，没有真实角度传感器；数值回代不能代替实机角度标记。详细方程及参考生命周期见 [xy_yaw_control.md](xy_yaw_control.md)。

运动学使用绳长，不直接使用舵机位置计数。两者之间的换算由绳轮半径和 ZERO 参考共同决定，避免将单圈角度或多圈计数误当成平台坐标。

### 2.2 绳长与设备计数的统一方向

绳轮有效半径按 9 mm 计算，舵机每圈 4096 counts，因此 K_COUNTS_PER_MM=4096/(2π×9)≈72.433 counts/mm，1 count 约对应 0.013806 mm 绳长变化。

当前 SERVO_CABLE_LENGTH_SIGN={-1,-1,-1,-1}：四路计数增加表示收绳，减少表示放绳。绳长方向集中在一个配置中，MOVE 坐标换算、JOG/PAIR、起步放绳、终点张紧和反馈绳长都使用相同定义。核心关系是：

- 目标计数 = ZERO计数 + 方向符号 × counts/mm × (目标绳长 - ZERO绳长)
- 反馈绳长 = ZERO绳长 + 方向符号 × (当前计数 - ZERO计数) / counts/mm

JOG/PAIR 的正增量统一表示收绳，负增量表示放绳。DEBUG 是原始协议透传，不做方向转换；独立步进进给也不使用绳索方向配置。修改某路绕线或安装方向后，应核实符号并重新建立 ZERO 参考。

### 2.3 多圈位置与 ZERO

位置控制使用舵机多圈绝对计数，范围为 -30719..30719。初始化时固件检查并启用多圈模式（角度限制寄存器 9、11 设为 0），目标和反馈直接使用有符号多圈位置，不由软件将单圈角度解卷。

ZERO 由四路当前计数和当时平台姿态 (x,y) 构成参考：计数作为 zeroRef，逆运动学计算四根绳的参考长度 zeroLen。手动 ZERO [x y] 只更新本次运行的 RAM 参考，不驱动平台、不清零舵机计数，也不写入 Flash；可在 STANDBY 或 INIT 执行。省略参数表示参考姿态(0,0)，只给x时y=0；INIT/ZERO不增加yaw参数。成功ZERO将内部模型角度设为0并作废旧yaw就绪；对用户有效的yaw=0须等START完整张紧后建立。

当前固件上电自动加载配置中的预设：

- ZERO_PRESET_COUNTS = {2190, 2105, 2820, 2072}
- ZERO_PRESET_X_MM = 0，ZERO_PRESET_Y_MM = 0
- ZERO_PRESET_ENABLE = 1

上电加载只建立计算参考，不执行回零动作。它成立的前提是舵机当前多圈计数坐标仍与这组参考一致；舵机掉电或圈数坐标改变后不能盲目沿用预设，应先核实机械姿态和计数，必要时重新 ZERO 并回填配置。手动 ZERO 不会覆盖下次启动所用的预设值。

## 3. MOVE 控制：松绳、连续到点、按负载张紧

`MOVE <x_mm> <y_mm> <yaw_deg>`三个绝对目标必填，旧二维命令返回ERR,MOVE,PARSE。MOVE须在START完整张紧成功后执行，要求ZERO、多圈和四路新鲜反馈，且组合目标通过活动空间、机构几何和多圈范围检查。

START先完整张紧四路至静态Load≥50，联合估计有效后保存yaw原点，再回OK,START。输入yaw是相对最近成功START的连续绝对角度，范围−270°..+270°，不回绕；−270°到+270°执行完整+540°。准备中MOVE报NOT_READY，失败/STOP取消不回成功START。再次空闲START重新张紧定零；ZERO、INIT、STANDBY、DEBUG使yaw就绪失效，MOVE张紧、HOLD、已就绪后的STOP保留原点。

每条MOVE先放绳、一次到终点、静态张紧，再联合验收及必要的有界纠正。

### 3.1 阶段一：统一起步放绳

收到 MOVE 后，固件先读取四路新鲜位置，以当前位置为基准令四路各放绳 30 counts，约 0.41 mm。当前方向配置下，四路计数各减 30。无论起始 Load 大小，都先执行这一步，避免直接改变平台目标时把绳索进一步拉紧。

四路放绳目标通过一次同步位置写入下发，速度请求为 2000 counts/s。该阶段要求四路位置都进入目标 ±10 counts，并通过静止检测；超过阶段时限会报告 TIMEOUT_1。若起步放绳目标超出多圈计数范围，则整次 MOVE 在发出放绳命令前失败，不执行部分通道。

### 3.2 阶段二：一次下发最终坐标

放绳完成后，固件从当前位置计算四路最终绝对计数目标，一次同步广播给全部舵机；不把大行程切成 512-count 小段，也不在中间位置停稳。各路按自己的目标距离比例设置速度，使四路共享全程时长预算；计数行程和yaw默认30°/s共同决定计划时长：

T = max(50 ms, max(|目标计数 − 当前计数|) / 2000 counts/s × 1.25, |Δyaw| / 30°/s)

计划时长至少 50 ms。各路速度由自身距离除以共同时间换算为速度寄存器，并受物理速度预算限制。项目当前按ST3032-C062相位0x7D的速度单位 0.0146 rpm/寄存器单位计算，约为 0.9967 counts/s/单位；最大请求约 2000 counts/s，即约 29.3 rpm。把单位换算放在 counts/s 域，避免将不匹配的 0.732 rpm 单位用于实际规划。

到位判断要求四路误差都在 ±20 counts 内（起步放绳仍为 ±10 counts）。然后用连续新鲜反馈确认静止至少 100 ms：速度反馈幅值不超过 100、移动标志为 0，且相对静止锚点的位置漂移不超过 4 counts。低速或单次“未移动”标志都不足以独立证明停稳。

正式移动期间不以 Load 判过载，因为加速和动态负载会造成瞬时读数偏高。只有最终位置到位并通过停稳窗口后才读取静态 Load；到位通道的高 Load 属于保持张力，同一路连续 3 次有效样本达到硬上限 200 才报告 EVT,MOVE,OVERLOAD 并停止；带预紧纠正和START/终点张紧同样使用200硬上限，后台HOLD使用120，均需连续3个有效静态样本。反馈不完整的拍不消耗超时预算，连续丢失超过 1000 ms 报 EVT,MOVE,NO_FEEDBACK。正式移动超时预算为 2 × (1.5 × 规划时长 + 500 ms 余量 + 100 ms 静稳窗口 + 40 ms 过载确认采样余量)；此阶段超时报 TIMEOUT_2。放绳和每次张紧小步的基础时限为 500 ms，再乘整体系数 2，即各自最多约 1000 ms。

### 3.3 阶段三：以静态 Load 为终点的小步张紧

静态过载确认通过后，固件以当时四路实际位置为张紧基准，保留当前正式移动目标作为初始保持目标；纠正轮保留含预紧修正的目标。张紧按需逐路收绳，每次增加 20 counts（约 0.276 mm），单路累计最多 350 counts（约 4.83 mm）。

每次 Load 判断前都经过停稳门控：四路反馈必须新鲜，速度幅值不超过 100，并连续 100 ms 保持在 4 counts 位置漂移以内。为适应低弹性绳在负载下尚未到位置但已经产生拉力的情况，张紧阶段允许舵机 moving 标志仍为 1；但不能有明显速度或位置持续漂移。达到这些条件后，才使用 Load 决定是否继续补紧。

每路Load达到50后，该路不再增加收绳目标，不要求位置误差归零。Load 未达标时，只有当前位置进入当前张紧目标 ±20 counts，固件才追加一个小步；否则继续等待该目标执行。控制器保留正在产生拉力的位置目标，不把目标改成反馈位置，以免清除位置误差后卸掉舵机输出。任一路累计达到 350 counts 仍未达目标，或受多圈边界限制无法继续收绳，会以 CHECK_FAIL 结束。

张紧小步各自重新确认停稳，让 Load 样本反映动作后的静态负载，而非运动瞬态。初次张紧等待超时标为 TIMEOUT_3；具体某次张紧小步等待超时标为 TIMEOUT_4。

### 3.4 MOVE 成功与移动后保持

四路Load≥50后，以实际计数联合估计x/y/yaw。模型每路残差≤4 mm、x/y各误差≤4 mm且yaw误差≤4°才报告EVT,MOVE,DONE。超差时，在当前带张力目标上叠加目标与实际位姿的模型绳长差；只允许XY欧氏偏差≤12 mm、yaw偏差≤30°且计数合法的纠正，最多2次。纠正保留预紧位置误差，不要求加载目标误差回到20 counts以内；停稳100 ms后重新复核Load并张紧，最终联合验收。超出范围/次数仍超差报LANDING_FAIL，正解失败报FK_FAIL。MOVE总预算240 s，START初始张紧总预算30 s。

MOVE 成功后，固件进入 START 空闲期间的最低 Load 保持。每路停稳 Load 低于 30 连续 3 个新鲜样本时，触发自动补紧；目标恢复值沿用50。补紧沿用 20 counts 小步，以及停稳、过载和单路累计 350 counts 行程限制。达到目标后继续监测，但不重置累计预算，避免长期保持时反复无限收绳。START必须先完成完整张紧和yaw建零，才启用保持。保持还检查原XY/yaw目标，最多2次纠正，纠正后复核张力；整个过程不重建yaw原点。后台位姿纠正沿用MOVE配速（含yaw30°/s）与按行程超时，普通20-count补紧仍用固定速度和1000 ms小步时限。

保持动作发出EVT,HOLD,STARTED，张力恢复且原XY/yaw目标验收通过后发EVT,HOLD,DONE。超时、行程受限或静态过载会产生相应HOLD事件和快照，并关闭补紧；模型/位姿纠正失败发EVT,HOLD,POSE_FAIL并关闭，不重新定零掩盖漂移。MOVE 过程中不运行后台保持；STOP、离开 START 或开始新的 MOVE 时会停止保持器。

## 4. 活动范围与设备行程保护

活动空间以原点为中心，是一个对角线与 X/Y 轴重合的正方形。判定为：

|x| + |y| <= 边长 / √2

边界允许。该检查在命令解析时执行，越界或非有限坐标返回 ERR,MOVE,OUT_OF_RANGE,运动范围超限，命令不会入队；Core1 执行 MOVE 前还会再次检查。活动空间限制 MOVE 请求的 (x,y) 目标，不是实测机械行程，也不检查实际绳索路径、张紧后的偏移或碰撞。运动学模型还会独立拒绝几何不可达目标；目标计数也必须处于舵机多圈范围。Core1在执行前复查失败会发EVT,MOVE,REJECTED及明确原因；全部通过才放绳或停止后台保持。

当前运行配置 MOVE_WORKSPACE_SIDE_MM=85.0，先按 |x|+|y| <= 60.104 mm 检查，再按当前几何半径 sqrt(x²+y²)<=51.983 mm 检查。实际为两个区域的交集；超出几何圆的点返回OUT_OF_GEOM。当前h>L安装与平面边界推导见 [上下安装模型修正](model_above_below_plane.md)。

JOG/PAIR 另有相对软限位：目标通常不能超出 ZERO 参考计数 ±4096 counts；未 ZERO 时以总线初始化时记录的位置为中心。每次 JOG/PAIR 的增量绝对值不得超过 2048 counts，较长操作需要拆分。设备多圈绝对位置范围为 ±30719 counts。

## 5. Load 与故障诊断语义

舵机反馈 Load 在总线层去掉方向位并取幅值。项目把它作为驱动输出负载的量化代理；它不是由拉力传感器标定的绳索牛顿值，也不能直接等同于实际张力。关键阈值为张紧目标50、最低保持触发值30、MOVE/START静态硬上限200、后台HOLD静态上限120；过载均需连续3个有效样本。

MOVE 超时按等待阶段编号：TIMEOUT_1 是起步放绳；TIMEOUT_2 是连续正式移动到位或静稳；TIMEOUT_3 是初次张紧静稳等待；TIMEOUT_4 是某次张紧小步等待。张紧步骤会记录 step_no；正式移动一次到点，故障快照不再保留旧分段字段 seg。

MOVE 超时、静态过载或张紧行程耗尽时，固件先保存当拍快照，再尝试以最近可用位置停止舵机并输出快照。快照包含阶段、等待编号、已等待时间与时限、最近阻塞原因、静稳累计时间，以及四路各自的 pos/goal/err/load/fresh/speed/moving。开始执行前的检查失败改报 EVT,MOVE,REJECTED,reason=...（未动作，后台补紧不受影响）；落点超差报 EVT,MOVE,LANDING_FAIL 并附故障快照。具体串口格式和限制见 [flow_manual.md](flow_manual.md)。

主要故障类别如下：

- TIMEOUT_n：对应控制阶段超过等待预算。
- OVERLOAD：停稳后静态 Load 连续超限。
- CHECK_FAIL：张紧行程或多圈边界耗尽；落点超差另见 LANDING_FAIL；执行前拒绝见 REJECTED。
- OUT_OF_RANGE / OUT_OF_GEOM：目标超出活动空间或机构模型几何范围。
- FK_FAIL：联合正解无效，不输出伪造零坐标；FK残差标明LAST_VALID或UNAVAILABLE。
- HOLD_POSE_FAIL：后台位姿不能有效估计或有界纠正失败。
- HOLD_TIMEOUT / HOLD_LIMIT / HOLD_OVERLOAD：后台最低 Load 保持失败，控制器停止本轮自动补紧。

## 6. 手动控制、进给与模式概述

JOG 控制单路，PAIR 控制一对对边；正增量都表示收绳。二者适用于 STANDBY/INIT，并受增量、多圈和相对软限位约束。JOG/PAIR 使用固定请求速度 2000 counts/s；目标尚未到位时，以 Load 阈值（当前 80%）且几乎无位移，连续 3 个控制拍作为堵转保护；点动开始 150 ms 内不判定，事件 ID 为实际堵转通道。MOVE 的静稳后 Load 判断不替代 JOG/PAIR 自己的堵转保护。

FEED 驱动独立步进轴，固定 500 steps/s，正负步数决定方向；FEED 0 表示连续运行，STOP 停止并释放绕组。步数为开环计数，当前未换算为实际毫米，也不检查软件行程。MOVE 不控制进给。

模式概述：STANDBY 为上电待机；INIT 用于手动调整且进入时关闭舵机转矩；START开启四路转矩，完整张紧至50并建立yaw原点后允许MOVE/自动Load保持；DEBUG 将 USB 数据透传到舵机总线，通过 +++ 退出。模式权限和收发顺序见通信流程手册。

## 7. 实时任务与代码入口

系统支撑简述如下：Core 0 约每 1 ms 解析 USB 命令、输出回复和事件；Core 1 约每 20 ms 独占舵机总线，读取同步反馈并推进 MOVE/Load 控制；硬件定时器每 2000 µs 推进一步进相序，即 500 steps/s。双核队列和临界区负责分隔总线/USB 所有权并保护共享状态。

控制实现主要分布于：

| 文件 | 职责 |
|---|---|
| [project_config.h](../include/project_config.h) | 绳轮、方向、速度、MOVE、Load、范围与 ZERO 参数 |
| [kinematics.h](../include/kinematics.h) | 原XY几何基础；旧二维正解保留用于参考/测试 |
| [kinematics_yaw.h](../include/kinematics_yaw.h) | XY加轴向绕线量的逆解与三变量联合正解 |
| [device_math.h](../include/device_math.h) | 方向、绳长/计数、速度寄存器和多圈位置换算 |
| [move_plan.h](../include/move_plan.h) | 连续正式 MOVE 的统一时长与各路配速 |
| [move_aux.h](../include/move_aux.h) | 起步放绳、张紧步进、静稳门控和静态过载确认 |
| [load_hold.h](../include/load_hold.h) | START 空闲期间的最低 Load 自动保持 |
| [workspace.h](../include/workspace.h) | MOVE 目标活动空间检查 |
| [zero_reference.h](../include/zero_reference.h) | 上电 ZERO 预设校验和加载 |
| [main.cpp](../src/main.cpp) | 阶段编排、模式/命令执行、故障快照和反馈更新 |
| [servo_bus.cpp](../src/servo_bus.cpp) | 多圈模式、四路同步读写和反馈解码 |
| [stepper.cpp](../src/stepper.cpp) | 独立步进进给及定时器相序输出 |
| [flow_manual.md](flow_manual.md) | 主机串口命令、结果与诊断格式 |


## 8. 机械结构方面

采用四个总线舵机同时控制平移的两个自由度和旋转的一个自由度，混合控制，对侧电机同方向绕绳，两个对侧互为张紧控制中心安装杆旋转

使用上下两片摩擦片的夹紧式结构制作更加符合使用条件的球铰，同时做到了减少间隙，扩大运动范围和减小重量

## 9. 创新点与文献查新

更新日期：2026-11-25。检索渠道：Google Scholar 索引页（scholar.google.com 直接访问被反爬拦截，改由其 scholar_lookup/citations 索引页检索）、OpenAlex 学术数据库（标题/摘要匹配计数）、Google Patents。新颖性分级：真创新（无先例）、组合创新（各单点有先例、组合未见）、半新（方向有先例、具体做法未见）、工程方法创新（无同款流程）、常规（不算创新）。

### 9.1 结论总表

| # | 候选创新点 | 最接近的文献先例 | 分级 |
|---|---|---|---|
| 1 | 摩擦片夹紧式球铰：消隙、扩运动范围、减重（§8） | 未检索到"两片摩擦片夹球头构成球铰"的文献或专利 | 真创新 |
| 2 | 整体方案组合：四绳球面并联平台 + RCM 持镜 + 无传感器 Load 张紧闭环 | 绳驱腹腔镜持镜臂（MICCAI 2001）；球面并联机构用于腹腔镜（Robotica 2002）；无传感器绳张力估计（Sensors 2019）——各自存在，组合未见 | 组合创新 |
| 3 | 无张力传感器、舵机 Load 反馈 + 静稳门控 + 滞回阈值（张紧50/保持触发30/后台过载120（MOVE静态硬上限200））逐路补紧（§3.3/§5） | Sensors 2019 ANN 张力估计间接力控；sensorless 肌腱驱动 PTP（2017）；sensorless 绳驱机器人建模控制（2023） | 半新 |
| 4 | 三阶段 MOVE：统一放绳→连续同步到点→按 Load 小步张紧（§3） | 恒张力控制（2022）；正张力控制器（2005）；过约束 CDPR 混合关节空间控制（2023）——原理散见，无同款流程 | 工程方法创新 |
| 5 | 空闲最低 Load 自动保持（§3.4） | 最小张力/防松弛是 CDPR 经典问题（2005 起），无传感器实现未见 | 旧问题新实现 |
| 6 | 四绳 2T1R 球面构型、对侧同向绕绳差动（§8） | 绳驱球面关节（2009/2015/2025）；CoSPM 共轴球面并联机构（2019–2026，3R 纯姿态、共轴输入）；Guckert & Naish 2011 紧凑 3-DOF 球关节；绳驱 2T1R 检索仅 7 篇且无真正 2T1R（最近为 1T3R，2023） | 构型层面创新（有条件，需对比 CoSPM） |
| 7 | 多圈绝对计数换算绳长、方向符号统一配置、四路共享时长配速 | 常规工程实现 | 常规 |

### 9.2 关键对位文献

- 无传感器张力：[Choi et al., Sensors 2019, Indirect force control of a cable-driven parallel robot: tension estimation using ANN](https://doi.org/10.3390/s19112520)（训练期依赖力传感器）；[Load torque estimation for cable failure detection in CDPRs: a machine learning approach](https://rd.springer.com/content/pdf/10.1007%2Fs11044-024-10023-3.pdf)（Springer 2024）；Sensorless point-to-point control for a musculoskeletal tendon-driven manipulator（2017）
- 绳驱持镜：[Development of a compact cable-driven laparoscopic endoscope manipulator](https://scholar.google.com/scholar_lookup?hl=en&title=Development%20of%20a%20compact%20cable-driven%20laparoscopic%20endoscope%20manipulator&doi=10.1007/3-540-45786-0_3)（MICCAI 2001）；[Design, control and testing of a novel compact laparoscopic endoscope manipulator](https://scholar.google.com/scholar_lookup?hl=en&volume=217&publication_year=2003&pages=329-341&journal=Proc+Inst+Mech+Eng+I&issue=4&author=P+Berkelman&author=P+Cinquin&author=E+Boidard&author=J+Troccaz&author=C+L%C3%A9toublon&author=JM+Ayoubi&title=Design%2C+control+and+testing+of+a+novel+compact+laparoscopic+endoscope+manipulator)（Berkelman 2003）；[Development of a robotic endoscope holder for nasal surgery](https://research.cuhk.edu.hk/en/publications/development-of-a-robotic-endoscope-holder-for-nasal-surgery-2/)（CUHK 2013）
- 球面机构：[Design of spherical parallel mechanisms for application to laparoscopic surgery](https://scholar.google.com/scholar_lookup?title=Design+of+Spherical+Parallel+Mechanisms+for+Application+to+Laparoscopic+Surgery&author=T.+Li&author=S.+Payandeh&publication_year=2002&journal=Robotica&volume=20&pages=133-138)（Robotica 2002）；[A review of spherical motion generation](https://scholar.google.com/scholar_lookup?title=A+review+of+spherical+motion+generation+using+either+spherical+parallel+manipulators+or+spherical+motors&author=Bai,+S.&author=Li,+X.&author=Angeles,+J.&publication_year=2019&journal=Mech.+Mach.+Theory&volume=140&pages=377%E2%80%93388&doi=10.1016/j.mechmachtheory.2019.06.012)（MMT 2019 综述）；[A compact 3 degree of freedom spherical joint](https://scholar.google.com/scholar_lookup?title=A+Compact+3+Degree+of+Freedom+Spherical+Joint&author=Guckert+Mark+L.&author=Naish+Michael+D.&publication_year=2011)（2011）
- 控制类：[A Practical Approach for the Hybrid Joint-Space Control of Overconstrained Cable-Driven Parallel Robots](https://scholar.google.com/scholar_lookup?title=A+Practical+Approach+for+the+Hybrid+Joint-Space+Control+of+Overconstrained+Cable-Driven+Parallel+Robots&author=Mattioni,+V.&author=Id%C3%A0,+E.&author=Gouttefarde,+M.&author=Carricato,+M.&publication_year=2023&pages=149%E2%80%93160)（2023）；[Cable-Driven Parallel Mechanisms: State of the Art and Perspectives](https://scholar.google.com/scholar_lookup?title=Cable-Driven+Parallel+Mechanisms%3A+State+of+the+Art+and+Perspectives&author=C.+Gosselin&publication_year=2014&journal=Mecha.+Eng.+Rev.&volume=1&pages=DSM0004)（Gosselin 2014 综述）

### 9.3 结论与建议

1. **摩擦片夹紧式球铰是最硬的结构创新点**，两轮检索均无同类文献/专利。建议在 Google Patents 与国家知识产权局正式查新后申请实用新型/发明专利，论文中作为机械结构贡献单独成节。
2. **论文主线建议写"组合创新"**：四绳球面并联机构 + RCM 持镜 + 无传感器负载张紧闭环的整体方案。单点原理均有先例（绳驱持镜 2001、球面并联手术应用 2002、无传感器张力估计 2017–2024），组合与实现是新的；引言需逐条引用 9.2 对位文献。
3. **四绳 2T1R 球面构型**可作为构型层面创新点（但不可表述为"首个纯绳驱球面机构"）：绳驱 2T1R 输出类型组合在文献中近乎空白（OpenAlex 检索 "two translational one rotational cable-driven mechanism" 仅 7 篇且无真正 2T1R 绳驱机构，最近为 2023 年 1T3R），CoSPM 系列为 3R 纯姿态+共轴输入，与四绳径向布置+对侧同向差动+中心球铰约束的拓扑不同。成立前提：① 与 CoSPM（2019–2026）、Guckert & Naish 2011、2009/2015 绳驱球关节做逐项构型对比表；② 用螺旋理论/自由度计数+绳张力可行性分析从理论上证明 2T1R 输出与四绳输入的对应关系；③ 补查 CNKI/万方"绳驱 2T1R / 四绳 球面"。注意："四执行器张紧 3 自由度"本身是绳驱机构的经典最小冗余构型（完全约束 CRPM 需 m≥n+1，Ming & Higuchi 1994；平面四绳 3 自由度正张力控制见 Oh & Agrawal, IEEE TRO 2005, 21:457-465），不可作为独立创新点，应作为本构型的理论支撑（螺旋理论分析可参考 Mustafa & Agrawal, IEEE TRO 2012, 28:22-31 的 reciprocal screw 方法）；另需明确区分关节空间 3R（2 倾斜 + 1 绕杆扭转，与 CoSPM 同为 3R）与任务空间 2T1R（杆尖 X/Y 平移 + 滚转）的描述，避免与 CoSPM 在自由度类型上混淆。
4. **无外置传感器 Load 张紧闭环**作为方法贡献时，需与 Sensors 2019 明确区分：其用 ANN 且训练依赖力传感器；本项目用舵机内置 Load 寄存器 + 静稳门控（速度幅值≤100、漂移≤4 counts、连续 100 ms）+ 滞回阈值，无训练、无标定。另应补 Load↔绳力标定实验，支撑 §5 的代理量假设。（这个其实很牵强，只能说具体的控制方法中我们的机构可以使用纯粹的软件方法而非硬件结构来实现了整体绳驱的张紧）
