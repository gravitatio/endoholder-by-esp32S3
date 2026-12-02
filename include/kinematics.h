#pragma once
// kinematics.h — 四绳球面机构运动学（model.py CableSphereModel 的 C++ float 移植）
// 纯计算模块：无 Arduino/ESP32 依赖，可进 native 单测（纪律：禁止引入任何板级头文件）。
// 错误语义：Python 抛 ValueError 的位置 → 返回 bool(false)，输出参数保持调用前值不变。
// 绳序：+x,+y,-x,-y = 索引 0,1,2,3 = 总线 ID 1,2,3,4。

#include <cmath>
#include <limits>

namespace kin {

struct Vec3 {
    float x;
    float y;
    float z;
};

class Model {
public:
    // Realtime builds must always use the explicit configured geometry.
#ifdef RCM_REALTIME
    Model() = delete;
    Model(float R, float r, float h, float L)
#else
    // Legacy callers retain the original Python default geometry.
    Model(float R = 68.90f, float r = 8.77f, float h = 95.75f, float L = 144.00f)
#endif
        : R_(R), r_(r), h_(h), L_(L) {}

    // 支持运动圆在固定出绳平面上方或下方；拒绝共面零位与正解退化。
    bool valid() const {
        return std::isfinite(R_) && std::isfinite(r_) && std::isfinite(h_) && std::isfinite(L_) &&
            (R_ > r_) && (r_ > 0.0f) && (L_ > R_) && (h_ > 0.0f) && (h_ != L_) &&
            std::isfinite(k()) && std::fabs(k()) > 1e-6f;
    }

    // k = R - r*h/L（模型内几何常数；计数换算常数见 project_config.h K_COUNTS_PER_MM）
    float k() const { return R_ - r_ * h_ / L_; }

    // 几何极限：投影、轴线锥角、保持整个运动圆位于出绳平面的初始一侧。
    float thetaMax() const {
        if (!valid()) return std::numeric_limits<float>::quiet_NaN();
        const float radius = std::hypot(L_, r_);
        const float delta  = std::atan2(r_, L_);
        const float projection = std::asin(R_ / radius) - delta;
        const float cone       = std::atan2(R_, h_);
        float plane = 1.57079632679489661923f;
        if (L_ > h_) {
            // Lowest point: L*cos(theta)-r*sin(theta) >= h.
            plane = std::acos(h_ / radius) - delta;
        } else if (h_ < radius) {
            // Highest point: L*cos(theta)+r*sin(theta) <= h.
            // Keep only the interval connected to zero, before first crossing.
            plane = delta - std::acos(h_ / radius);
        } // h >= hypot(L,r): the whole circle stays below the plane for all tilts.
        float m = projection;
        if (cone < m)  m = cone;
        if (plane < m) m = plane;
        return m;
    }

    float rhoMax() const { return L_ * std::sin(thetaMax()); }

    // 球心坐标；越界/非有限 → false
    bool center(float x, float y, Vec3& out) const {
        if (!valid() || !(std::isfinite(x) && std::isfinite(y))) return false;
        if (std::hypot(x, y) > rhoMax() + 1e-9f) return false;
        out.x = x;
        out.y = y;
        out.z = std::sqrt(L_ * L_ - x * x - y * y);
        return true;
    }

    // 逆运动学：目标 (x,y) → 四绳长度；越界/退化 → false
    bool inverse(float x, float y, float len[4]) const {
        if (!len) return false;
        Vec3 c;
        if (!center(x, y, c)) return false;
        // Equivalent to L²+h²-2hz, without cancellation near x=y=0.
        // L-z=(x²+y²)/(L+z) also preserves tiny changes when float z rounds to L.
        const float base = (L_ - h_) * (L_ - h_) + (R_ - r_) * (R_ - r_) +
            2.0f * h_ * (x * x + y * y) / (L_ + c.z);
        const float gamma = 2.0f * R_ * r_ / (L_ * (L_ + c.z));
        const float k     = this->k();
        const float sq0   = base + gamma * x * x - 2.0f * k * x;
        const float sq1   = base + gamma * y * y - 2.0f * k * y;
        const float sq2   = base + gamma * x * x + 2.0f * k * x;
        const float sq3   = base + gamma * y * y + 2.0f * k * y;
        if (!std::isfinite(sq0) || !std::isfinite(sq1) || !std::isfinite(sq2) || !std::isfinite(sq3) ||
            sq0 <= 0.0f || sq1 <= 0.0f || sq2 <= 0.0f || sq3 <= 0.0f) return false;
        len[0] = std::sqrt(sq0);
        len[1] = std::sqrt(sq1);
        len[2] = std::sqrt(sq2);
        len[3] = std::sqrt(sq3);
        return true;
    }

    // Analytic derivative of the unchanged XY lengths: d(length_i)/d(x,y).
    bool jacobian(float x, float y, float out[4][2]) const {
        if (!out || !valid()) return false;
        Vec3 c;
        float lengths[4];
        if (!center(x, y, c) || !inverse(x, y, lengths)) return false;
        const float gamma = 2.0f * R_ * r_ / (L_ * (L_ + c.z));
        const float ex[4] = {1, 0, -1, 0};
        const float ey[4] = {0, 1, 0, -1};
        float values[4][2];
        for (int i = 0; i < 4; ++i) {
            const float m = ex[i] * x + ey[i] * y;
            const float radial = 2.0f * h_ / c.z + gamma * m * m / (c.z * (L_ + c.z));
            const float along = 2.0f * gamma * m - 2.0f * k();
            values[i][0] = (radial * x + along * ex[i]) / (2.0f * lengths[i]);
            values[i][1] = (radial * y + along * ey[i]) / (2.0f * lengths[i]);
            if (!std::isfinite(values[i][0]) || !std::isfinite(values[i][1])) return false;
        }
        for (int i = 0; i < 4; ++i)
            for (int j = 0; j < 2; ++j) out[i][j] = values[i][j];
        return true;
    }

    // 正解求解：四路绳长 → (x,y,z)，不做模型自洽校验。非正/非有限 → false
    bool solve(const float len[4], Vec3& out) const {
        if (!valid() || !len) return false;
        if (!(std::isfinite(len[0]) && len[0] > 0.0f &&
              std::isfinite(len[1]) && len[1] > 0.0f &&
              std::isfinite(len[2]) && len[2] > 0.0f &&
              std::isfinite(len[3]) && len[3] > 0.0f)) return false;
        const float s0 = len[0] * len[0], s1 = len[1] * len[1];
        const float s2 = len[2] * len[2], s3 = len[3] * len[3];
        const float k = this->k();
        const float x = (s2 - s0) / (4.0f * k);
        const float y = (s3 - s1) / (4.0f * k);
        const float S = L_ * L_ + h_ * h_ + R_ * R_ + r_ * r_ - R_ * r_;
        const float z = (S - (s0 + s1 + s2 + s3) / 4.0f) / (2.0f * h_ + R_ * r_ / L_);
        if (z <= 0.0f) return false;
        out.x = x;
        out.y = y;
        out.z = z;
        return true;
    }

    // 严格正解：要求绳长与理想模型自洽（容差 tolerance_mm）。
    // 不相容/非正/非有限 → false；输出参数保持调用前值不变。
    bool forward(const float len[4], float tolerance_mm, Vec3& out) const {
        if (!(std::isfinite(tolerance_mm) && tolerance_mm > 0.0f)) return false;
        Vec3 v;
        if (!solve(len, v)) return false;
        Vec3 expected;
        if (!center(v.x, v.y, expected)) return false;
        if (std::fabs(v.z - expected.z) > tolerance_mm) return false;
        float fitted[4];
        if (!inverse(v.x, v.y, fitted)) return false;
        for (int i = 0; i < 4; ++i) {
            if (std::fabs(len[i] - fitted[i]) > tolerance_mm) return false;
        }
        out = v;
        return true;
    }

    // 含共模容差的正解：允许四路绳长整体同向偏移。
    // 绳在拉力下伸长、机架与绳轮受力形变都会让"编码器换算绳长"比真实跨距短，
    // 这类偏差无法由几何计算得到，但它是四路同向的；真正需要拒绝的是各轴之间的不一致
    // （某一路断线、丢包、方向配置错误）。做法是先求解，再逐轮扣掉残差的共模分量
    // 并重新求解（共模偏移会让 x、y 产生二阶偏差），收敛后报告的是扣除弹性后的真实位姿。
    bool forwardTolerant(const float len[4], float axisTolMm, float commonTolMm, Vec3& out) const {
        if (!(std::isfinite(axisTolMm) && axisTolMm > 0.0f)) return false;
        if (!(std::isfinite(commonTolMm) && commonTolMm >= 0.0f)) return false;
        float corr[4] = {len[0], len[1], len[2], len[3]};
        Vec3 v;
        if (!solve(corr, v)) return false;
        for (int iter = 0; iter < 3; ++iter) {
            float fitted[4];
            if (!inverse(v.x, v.y, fitted)) return false; // 同时完成 |x,y| ≤ rhoMax 校验
            float mean = 0.0f;
            for (int i = 0; i < 4; ++i) mean += corr[i] - fitted[i];
            mean /= 4.0f;
            if (std::fabs(mean) > commonTolMm) return false;
            for (int i = 0; i < 4; ++i) {
                if (std::fabs(corr[i] - fitted[i] - mean) > axisTolMm) return false;
            }
            if (std::fabs(mean) <= 1e-3f) { // 共模已扣净，剩下的只是数值噪声
                out = v;
                return true;
            }
            for (int i = 0; i < 4; ++i) corr[i] -= mean;
            if (!solve(corr, v)) return false;
        }
        out = v;
        return true;
    }

private:
    float R_, r_, h_, L_;
};

} // namespace kin
