#pragma once
// kinematics.h — 四绳球面机构运动学（model.py CableSphereModel 的 C++ float 移植）
// 纯计算模块：无 Arduino/ESP32 依赖，可进 native 单测（纪律：禁止引入任何板级头文件）。
// 错误语义：Python 抛 ValueError 的位置 → 返回 bool(false)，输出参数保持调用前值不变。
// 绳序：+x,+y,-x,-y = 索引 0,1,2,3 = 总线 ID 1,2,3,4。

#include <cmath>

namespace kin {

struct Vec3 {
    float x;
    float y;
    float z;
};

class Model {
public:
    // 默认参数与 Python CableSphereModel 一致
    Model(float R = 68.90f, float r = 8.77f, float h = 95.75f, float L = 144.00f)
        : R_(R), r_(r), h_(h), L_(L) {}

    // Python __post_init__ 校验：0 < r < R < L 且 0 < h < L
    bool valid() const {
        return (R_ > r_) && (r_ > 0.0f) && (L_ > R_) && (h_ > 0.0f) && (h_ < L_);
    }

    // k = R - r*h/L（模型内几何常数；计数换算常数见 project_config.h K_COUNTS_PER_MM）
    float k() const { return R_ - r_ * h_ / L_; }

    // 几何极限：圆环投影、坐标系轴、基座上方间隙三者取最小
    float thetaMax() const {
        const float radius = std::hypot(L_, r_);
        const float delta  = std::atan2(r_, L_);
        const float projection = std::asin(R_ / radius) - delta;
        const float cone       = std::atan2(R_, h_);
        const float above      = std::acos(h_ / radius) - delta;
        float m = projection;
        if (cone < m)  m = cone;
        if (above < m) m = above;
        return m;
    }

    float rhoMax() const { return L_ * std::sin(thetaMax()); }

    // 球心坐标；越界/非有限 → false
    bool center(float x, float y, Vec3& out) const {
        if (!(std::isfinite(x) && std::isfinite(y))) return false;
        if (std::hypot(x, y) > rhoMax() + 1e-9f) return false;
        out.x = x;
        out.y = y;
        out.z = std::sqrt(L_ * L_ - x * x - y * y);
        return true;
    }

    // 逆运动学：目标 (x,y) → 四绳长度；越界/退化 → false
    bool inverse(float x, float y, float len[4]) const {
        Vec3 c;
        if (!center(x, y, c)) return false;
        const float base  = L_ * L_ + h_ * h_ + (R_ - r_) * (R_ - r_) - 2.0f * h_ * c.z;
        const float gamma = 2.0f * R_ * r_ / (L_ * (L_ + c.z));
        const float k     = this->k();
        const float sq0   = base + gamma * x * x - 2.0f * k * x;
        const float sq1   = base + gamma * y * y - 2.0f * k * y;
        const float sq2   = base + gamma * x * x + 2.0f * k * x;
        const float sq3   = base + gamma * y * y + 2.0f * k * y;
        if (sq0 <= 0.0f || sq1 <= 0.0f || sq2 <= 0.0f || sq3 <= 0.0f) return false;
        len[0] = std::sqrt(sq0);
        len[1] = std::sqrt(sq1);
        len[2] = std::sqrt(sq2);
        len[3] = std::sqrt(sq3);
        return true;
    }

    // 正运动学：四绳长 → (x,y,z)；不相容/非正/非有限 → false
    bool forward(const float len[4], float tolerance_mm, Vec3& out) const {
        if (!(std::isfinite(len[0]) && len[0] > 0.0f &&
              std::isfinite(len[1]) && len[1] > 0.0f &&
              std::isfinite(len[2]) && len[2] > 0.0f &&
              std::isfinite(len[3]) && len[3] > 0.0f)) return false;
        if (!(std::isfinite(tolerance_mm) && tolerance_mm > 0.0f)) return false;
        const float s0 = len[0] * len[0], s1 = len[1] * len[1];
        const float s2 = len[2] * len[2], s3 = len[3] * len[3];
        const float k = this->k();
        const float x = (s2 - s0) / (4.0f * k);
        const float y = (s3 - s1) / (4.0f * k);
        const float S = L_ * L_ + h_ * h_ + R_ * R_ + r_ * r_ - R_ * r_;
        const float z = (S - (s0 + s1 + s2 + s3) / 4.0f) / (2.0f * h_ + R_ * r_ / L_);
        Vec3 expected;
        if (z <= 0.0f) return false;
        if (!center(x, y, expected)) return false;
        if (std::fabs(z - expected.z) > tolerance_mm) return false;
        float fitted[4];
        if (!inverse(x, y, fitted)) return false;
        for (int i = 0; i < 4; ++i) {
            if (std::fabs(len[i] - fitted[i]) > tolerance_mm) return false;
        }
        out.x = x;
        out.y = y;
        out.z = z;
        return true;
    }

private:
    float R_, r_, h_, L_;
};

} // namespace kin
