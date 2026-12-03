# 改高度后边界四路松绳排查

## 设备证据

2026-12-04 通过 COM16、115200 baud 使用既有 HELLO、PARAM_GET、CAL_GET、STATUS 查询，参数导出 END 完整收到。实际 revision=3，`model_L=89`，并非源码默认的 117；`alpha_max=4`、Load 三档为 200/220/300，也仍是旧值。R=68.9、r=16、h=95.75、卷轮半径=9，四路 length_sign=-1。

设备当时处于 DEVICE 故障锁存态，reset_allowed=1、session=0、zero_valid=0、cal_valid=0。四路反馈 fresh_mask=15、status=0、speed=0，电压约 12.2～12.3 V，温度 38～39°C。此快照不是边界运动过程记录，不能把此时四路 Load=0 单独视作几何错误的实机复现。DEVICE 的历史触发原因也不能从已经恢复正常的当前反馈反推；它与 BUS_CONFIG 不同。

原始只读记录：`.pio/boundary-readonly.txt`，摘要：`.pio/boundary-readonly-summary.json`。

## 逆解独立核对与影响量

在其余尺寸正确、机构实际 L=117 的前提下，分别按 L=89 和 L=117 计算相对零位的几何绳长变化，取目标 (x,y,yaw)=(30 mm,0,0°)：

| 路 | L=89 的绳长变化/mm | L=117 的绳长变化/mm | 旧模型相对新模型多放的长度/mm |
| --- | ---: | ---: | ---: |
| 1（+x） | -23.84570 | -30.09415 | +6.24845 |
| 2（+y） | +8.65026 | +6.22937 | +2.42089 |
| 3（-x） | +30.76414 | +29.13729 | +1.62685 |
| 4（-y） | +8.65026 | +6.22937 | +2.42089 |

负绳长变化表示收绳，正值表示放绳。第一路旧模型收得不足，其余三路放得过多；四路误差全部朝偏松方向。这里只比较模型的几何增量，不包含不同姿态下的真实受力、回差或补偿变化。原点处两种模型的相对增量都为 0，所以“零位可以标定、到边界更容易松”与这个参数错配吻合。

新增独立检查使用双精度 Rodrigues 旋转构造运动圆上的四个挂绳点，直接计算与固定出绳点的欧氏距离，与 C++ 逆解比较。半径 0～30 mm、72 个方向，共 2232 个位置全部通过，每路误差小于 0.0001 mm。不是只用同一公式正逆解互相验证。另核对真实目标计数合成：在同一 40 counts 基准补偿下，从原点走到 (30,0,0)，M1 应收绳，M2/M3/M4 应放绳，符号及幅值均通过。

`pio test -e native -f test_kinematics`：16 项通过；`pio test -e native_rt -f test_rt_trajectory`：12 项通过。未发现上述几何假设下的逆解代数或计数符号错误，未改动生产运动学代码。

## 已应用的修正

依据此前用户确认的五项参数，在确认设备停止且当前反馈正常后，通过原有 RESET 清除可复位锁存故障，再使用实际 revision=3 原子提交：

```text
PARAM_SET,4100000106,3,model_L=117,alpha_max=6,load_high=500,hard_load=550,instant_load=600
```

PARAM_GET 回读全部五项正确，revision=4；PARAM_SAVE 返回 `ACK,4100000108,PARAM_SAVE,APPLIED,rev=4`。原始操作记录：`.pio/boundary-params-applied.txt`，摘要：`.pio/boundary-params-applied.json`。更新前后四路编码器增量均为 0，最终 HOLD、fault=NONE、session=0，步进停止，ZERO 与标定均无效。

本次未执行 ZERO、START、TARGET、力矩切换或进给，也未烧录固件；通信协议及原说明不变。设备保存成功以 PARAM_SAVE 应答为据，本次没有通过断电重启再次验证持久化。

## 接下来使用

重新连接 GUI 回读参数，将机构摆正到物理零位，执行 ZERO，再 START 标定，随后验证边界。Flash 保存的参数优先于源码默认值，单纯烧录固件不会覆盖它们。

本轮修正后的边界运动尚未实测。如果新参数下仍松绳，先记录原点到边界再停稳的 STATE/CABLE/CAL 与参数，核对实际 R/r/h、卷轮有效半径及反馈。当前构建 RT_LENGTH_RATIO=0，补偿不会随几何绳长自动缩放；默认 learn_while_moving=0，运行补偿须在 RUN、目标到达且停稳时才更新，HOLD/FAULT 不调整。此前已有的这些限制保持原状，不能把提高 alpha_max 当作运动中自动消除松绳的保证。
