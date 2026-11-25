# ESP32-S3 四绳机构项目重写要点

更新日期：2026-11-24（统一绳长与设备计数方向）  
现有项目：`C:\Users\admin\Documents\PlatformIO\Projects\RCM-endoholder`

## 1. 项目目标与已确认需求

通过串口输入目标位置，由 ESP32-S3 控制四个总线舵机带动四绳平台运动，并反馈位置、负载和动作结果；TB6612 驱动两相四线步进电机，控制独立摩擦轮进给。

- **两类执行机构独立：** 四舵机控制平台 x/y；步进控制独立进给轴。进给轴不是球面运动学中由 x/y 算出的 z。
- **纯 C++ 固件：** PlatformIO + Arduino + FreeRTOS，参数放头文件；已有 Python 运动学改写为 C++，不依赖 YAML。
- **编号与方向：** 圆周位号及总线 ID 为 1、2、3、4，对边为 1/3、2/4；当前四路计数增加收绳、计数减少放绳。`SERVO_CABLE_LENGTH_SIGN={-1,-1,-1,-1}` 表示绳长增加时设备计数的变化符号，所有收放绳及坐标换算共用此配置。
- **直接启动：** 上电可查询、单路点动 JOG、对边收绳 PAIR、建立 ZERO 参考和独立进给 FEED。只有绝对 x/y MOVE 需要 ZERO 建立参考。
- **张力先观测：** 张力相关先不管
- **进给固定速度：** 500 steps/s，不等待原点、不检查软件行程；保留 STOP 操作。步数为开环计数，尚不换算实际进给毫米数。
- **请求式反馈：** DIAG 一次查询完整状态、坐标、舵机、总线、步进和参考信息，动作事件即时入队回复；主机周期查询即可连续观察。

## 2. 硬件接线与参数

| 项目 | 配置 |
|---|---|
| 主控/环境 | ESP32-S3 N8R8；`esp32s3_n8r8`；`espressif32@6.9.0`、Arduino 2.0.17、FTServo 2.0.0 |
| 主机通信 | 原生硬件 USB CDC，115200；历史端口 COM16，以实际枚举为准 |
| 舵机 UART | Serial1，RX=GPIO41，TX=GPIO42，1 Mbps，8N1 |
| 舵机模式 | 位置模式；设备写入值单圈 0..4095，运动学计算与到位判定用解卷后的多圈绝对计数 |
| 舵机初始速度/加速度 | 寄存器值 1 / 0，沿用现有配置，不是 mm/s；acc=0 的语义（EEPROM 默认/无加速度）以 P3.5 实机验证为准 |
| TB6612 AIN1 / AIN2 | GPIO12 / GPIO11 |
| TB6612 BIN1 / BIN2 | GPIO13 / GPIO14 |
| TB6612 STBY | 外部保持 HIGH； |
| TB6612 PWMA / PWMB  | 暂不使用上电gpio需要拉高GPIO10 / GPIO21 |
| 步进绕组 | AOUT1/AOUT2 接同一绕组，BOUT1/BOUT2 接另一绕组 |
| 步进周期 | 2000 us/全步，即 500 steps/s；不做 PWM 调速 |
| 有效绳轮 | 半径 9 mm，4096 counts/rev |
| 模型尺寸 | 基座圆 R=68.90 mm，平台圆 r=8.77 mm，基座平面高度 h=95.75 mm，球面半径 L=144.00 mm |

舵机经现有半双工接口板连接，沿用已确认的供电与共地接法；接口板型号、舵机具体型号及额定供电数值尚未记录。h 是基座平面相对模型原点的高度，零姿态平台中心高度为 L。

步进正向相序按 `(AIN1,AIN2,BIN1,BIN2)` 循环：`1010 → 0110 → 0101 → 1001`，反向逆序；停止输出 `0000` 释放绕组。

## 3. 双核任务架构与同步控制

| 执行单元 | 职责 | 参考周期/优先级 |
|---|---|---|
| Core 0：UsbProtocol | USB 唯一写入者；解析命令、路由、状态回复、独立进给命令服务 | 1 ms，优先级 2 |
| Core 1：ServoMotion | UART1/FTServo 唯一拥有者；运动学、四路目标写入、反馈采集 | 20 ms，优先级 4 |
| 硬件定时器 ISR | 推进 TB6612 相序、更新步数，结束时释放绕组 | 2000 us；不调用 USB 或舵机总线 |


## 4. 绳长与舵机计数换算

模型绳索顺序为 `+x、+y、-x、-y`，对应 ID 1、2、3、4。目标 x/y 经已有逆运动学得到四绳目标长度；球面高度为 `z=sqrt(L²-x²-y²)`。

```text
k = 4096 / (2*pi*9) = 72.433183 counts/mm
1 count ≈ 0.013806 mm

lengthSign = SERVO_CABLE_LENGTH_SIGN[i]  // 当前四路均为 -1；绳长增大为正
目标计数 = round(参考计数 + lengthSign*k*(目标绳长-参考绳长))
反馈绳长 = 参考绳长 + lengthSign*(当前计数-参考计数)/k
点动目标 = 当前计数 - lengthSign*delta  // delta正=收绳
起步放绳目标 = 当前计数 + lengthSign*30  // 当前为计数减30
张紧小步目标 = 张紧基准计数 - lengthSign*累计收绳计数  // 当前每步加20
```

`lengthSign=+1` 表示放绳时计数增加，`-1` 表示放绳时计数减少。JOG/PAIR 的 delta 正数收绳、负数放绳；换算函数统一位于 `include/device_math.h`，业务代码不再各自处理方向正负号。ZERO 记录当前四路设备计数，并用夹具姿态计算参考绳长；默认 `(x,y)=(0,0)` 时四绳均为 `77.0952618518 mm`。方向配置改变后应重新建立ZERO参考。

目标直接写设备多圈绝对计数（范围±30719），不取mod 4096、不做软件解卷；符号-幅值编码由舵机库处理。设备坐标跨0时正负号表示位置，不能直接解释为收放方向。MOVE检查几何范围（半径约60.95445 mm，不等于实测机械行程）及多圈目标范围；JOG/PAIR还检查相对ZERO或初始化快照的软限位。断电/重启后必须重新ZERO。点动/对边收紧步长 |delta| ≤ 2048 counts（半圈），超出回 ERR,<CMD>,DELTA_TOO_LARGE，需拆成多次小步。未ZERO、反馈过期或四绳长度不相容时，不输出有效平台坐标，但仍允许点动和独立进给。DEBUG保留原始设备坐标，不自动转换收放绳方向；FEED使用独立步进轴方向。

## 5. 初始化方法

采用“夹具定位 → 松转矩手动调整 → 对边收紧 → 单路微调 → 记录参考”，不增加额外复核模态。

| 步骤 | 操作 |
|---|---|
| 1. 安装夹具 | 将平台固定在已知参考姿态，默认 x=0、y=0，并约束转动 |
| 2. 松开电机 | 关闭四路转矩后手动转动电机、整理绳索 |
| 3. 对边收紧 | 按需换新序号重复小步操作 |
| 4. 单路微调 | 放松1号一个计数；正数收绳、负数放绳 |
| 5. 记录参考 | 先确认夹具仍处于参考姿态（理绳可能碰动），再读取四路实际计数建立 RAM 参考 |

希望进入一个单独的init状态

## 6. 完整参考地址

### 运动学与机械资料

| 资料 | 完整地址 |
|---|---|
| 模型说明 | [建模方案.md](<D:/lab project/lab-ren/endo-holder/kinematics/ideal_cable_model/建模方案.md>) |
| 公式推导 | [完整推导.md](<D:/lab project/lab-ren/endo-holder/kinematics/ideal_cable_model/完整推导.md>) |
| 原始算法 | [model.py](<D:/lab project/lab-ren/endo-holder/kinematics/ideal_cable_model/model.py>) |
| 数学测试/金样 | [test_model.py](<D:/lab project/lab-ren/endo-holder/kinematics/ideal_cable_model/test_model.py>)、[验证结果.json](<D:/lab project/lab-ren/endo-holder/kinematics/ideal_cable_model/验证结果.json>) |
| 演示 | [运动学演示.pdf](<D:/lab project/lab-ren/endo-holder/kinematics/运动学演示.pdf>)、[运动学演示.pptx](<D:/lab project/lab-ren/endo-holder/kinematics/运动学演示.pptx>) |
| CAD | [示意图纸.SLDPRT](<D:/lab project/lab-ren/endo-holder/kinematics/示意图纸.SLDPRT>) |

### 舵机驱动参考

库：[FTServo_Arduino](https://github.com/ftservo/FTServo_Arduino)，本地版本2.0.0。

| 用途 | 完整地址 |
|---|---|
| 全部SMS_STS示例 | [示例目录](C:/Users/admin/Documents/PlatformIO/Projects/RCM-endoholder/.pio/libdeps/esp32s3_n8r8/FTServo/examples/SMS_STS) |
| 通信检查 | [Ping.ino](C:/Users/admin/Documents/PlatformIO/Projects/RCM-endoholder/.pio/libdeps/esp32s3_n8r8/FTServo/examples/SMS_STS/Ping/Ping.ino) |
| 位置/速度/负载反馈 | [FeedBack.ino](C:/Users/admin/Documents/PlatformIO/Projects/RCM-endoholder/.pio/libdeps/esp32s3_n8r8/FTServo/examples/SMS_STS/FeedBack/FeedBack.ino) |
| 四舵机同步位置控制 | [SyncWritePos.ino](C:/Users/admin/Documents/PlatformIO/Projects/RCM-endoholder/.pio/libdeps/esp32s3_n8r8/FTServo/examples/SMS_STS/SyncWritePos/SyncWritePos.ino) |
| 同步读取 | [SyncRead.ino](C:/Users/admin/Documents/PlatformIO/Projects/RCM-endoholder/.pio/libdeps/esp32s3_n8r8/FTServo/examples/SMS_STS/SyncRead/SyncRead.ino) |

### 步进电机相关参考
TB6612芯片手册：C:\Users\admin\Documents\PlatformIO\Projects\RCM-endoholder\lib\C88224_有刷直流电机驱动芯片_TB6612FNG(O,C,8,EL_规格书_WJ137724.PDF
### 接线参考
C:\Users\admin\Documents\PlatformIO\Projects\RCM-endoholder\docs\gpio.png


## 7. 期望控制模式
开机进入待机模式，通过串口命令在四个状态间切换（STANDBY 也是可命令返回的状态，是上电默认态）：
1. STANDBY 待机：上电默认；JOG/PAIR/ZERO/FEED/DIAG 可用；ZERO 仅记录参考，不改变模式和转矩
2. INIT 初始化：调节舵机零点，步进电机不动
3. START 实时：MOVE 移动四绳平台；进给轴摩擦步进电机由 FEED 独立控制（MOVE 不联动进给、两者可并行）；DIAG 查询完整反馈
4. DEBUG 直接透传：USB 串口直达舵机串口，可直接通过串口调节舵机，步进电机不动
