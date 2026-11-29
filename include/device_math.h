#pragma once
// device_math.h — 设备域数值换算（纯算术，无板级依赖，可进 native 单测）。
//
// 多圈绝对位置模式（SMS/STS 内存表地址 9/11 角度限制同为 0 时启用）：
//   Goal_Position / Present_Position 均为「符号-幅值」编码：
//     bit15 = 方向（1 = 负），bit0..14 = 幅值 0..30719（±7.5 圈）。
//   目标位置直接写多圈绝对值，舵机内部维护圈数；掉电圈数不保存，上电后
//   读数只反映当前单圈绝对位置（0..4095）；计数坐标不再匹配预设时须重新 ZERO。
//
// 纯函数：反馈解码、绳长/设备计数方向换算、写入范围钳制与速度单位换算。
#include <stdint.h>
#include <cmath>
#include "project_config.h"

namespace dmath {

// 16 位原始读数 → 有符号多圈计数（单圈 0..4095 时结果相同）
inline int32_t decodeSignMag(int16_t raw) {
    const int32_t mag = (int32_t)(raw & 0x7FFF);
    return (raw & 0x8000) ? -mag : mag;
}

// 多圈模式允许的目标范围钳制（±30719）
inline int32_t clampMultiTurn(int32_t v) {
    if (v > SERVO_MULTI_MAX_COUNTS) return SERVO_MULTI_MAX_COUNTS;
    if (v < -SERVO_MULTI_MAX_COUNTS) return -SERVO_MULTI_MAX_COUNTS;
    return v;
}

// 统一约定：cableDelta 正=放绳、负=收绳；lengthSign 是放绳时设备计数的符号。
// 返回设备多圈绝对目标；范围检查/钳制由调用方按动作规则处理。
inline int32_t positionAfterCableDelta(int32_t position, int32_t cableDelta, int8_t lengthSign) {
    return position + lengthSign * cableDelta;
}

inline int32_t positionFromCableLength(float length, float referenceLength,
                                       int32_t referencePosition, int8_t lengthSign) {
    return (int32_t)std::lround(referencePosition +
        lengthSign * K_COUNTS_PER_MM * (length - referenceLength));
}

inline float cableLengthFromPosition(int32_t position, int32_t referencePosition,
                                     float referenceLength, int8_t lengthSign) {
    return referenceLength + lengthSign * (position - referencePosition) / K_COUNTS_PER_MM;
}

// 含弹性补偿的绳长换算：编码器换算值 + c·(load − loadRef)。
// 绳在拉力下伸长、机架与绳轮受力形变时，真实跨距比编码器读数长，两者之差与 Load
// 单调相关且无法由几何计算得到；一阶补偿即可把正解的自洽性拉回来。
// compliance 为每路柔度（mm / load count），0 表示关闭；补偿量限幅避免标定错误。
inline float cableLengthFromPosition(int32_t position, int32_t referencePosition,
                                     float referenceLength, int8_t lengthSign,
                                     int32_t load, int32_t referenceLoad, float compliance) {
    float len = cableLengthFromPosition(position, referencePosition, referenceLength, lengthSign);
    if (compliance == 0.0f) return len;
    float corr = compliance * (float)(load - referenceLoad);
    if (corr > SERVO_COMPLIANCE_MAX_MM) corr = SERVO_COMPLIANCE_MAX_MM;
    if (corr < -SERVO_COMPLIANCE_MAX_MM) corr = -SERVO_COMPLIANCE_MAX_MM;
    return len + corr;
}

// counts/s → 速度寄存器幅值（BIT15 保留为方向位）。
// 当前相位 BIT3=1，0 表示最高速；小速度必须钳制到 1，避免舍入触发最高速。
inline uint16_t speedRegFromCountsPerSecond(float countsPerS) {
    const float reg = countsPerS / SERVO_COUNTS_PER_SPEED_UNIT;
    if (reg <= 1.0f) return 1;
    if (reg >= 32767.0f) return 32767;
    return (uint16_t)(reg + 0.5f);
}

}  // namespace dmath
