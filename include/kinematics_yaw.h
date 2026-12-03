#pragma once

// Signed effective lengths, in cable order +x,+y,-x,-y. These are not
// physical straight-line spans: large unwrapped yaw may make them negative.
#include <cmath>
#include <limits>
#include "kinematics.h"
#include "project_config.h"

namespace yawkin {

struct Pose {
    float x = 0.0f;
    float y = 0.0f;
    float yaw = 0.0f; // continuous internal angle in degrees
    Pose() = default;
    Pose(float xValue, float yValue, float yawValue)
        : x(xValue), y(yValue), yaw(yawValue) {}
};

class Model {
public:
    explicit Model(const kin::Model& geometry, float radius = YAW_RADIUS_MM)
        : geometry_(geometry), radius_(radius) {}

    bool inverse(const Pose& pose, float out[4]) const {
        if (!out || !valid() || !finite(pose)) return false;
        float lengths[4];
        if (!geometry_.inverse(pose.x, pose.y, lengths)) return false;
        const float displacement = radius_ * (pose.yaw * kRadiansPerDegree);
        for (int i = 0; i < 4; ++i) {
            lengths[i] += sign(i) * displacement;
            if (!std::isfinite(lengths[i])) return false;
        }
        for (int i = 0; i < 4; ++i) out[i] = lengths[i];
        return true;
    }

    // d(effective cable length)/d(x_mm, y_mm, yaw_deg).
    bool jacobian(const Pose& pose, float out[4][3]) const {
        float xy[4][2];
        if (!out || !valid() || !finite(pose) || !geometry_.jacobian(pose.x, pose.y, xy))
            return false;
        for (int i = 0; i < 4; ++i) {
            out[i][0] = xy[i][0];
            out[i][1] = xy[i][1];
            out[i][2] = sign(i) * radius_ * kRadiansPerDegree;
        }
        return true;
    }

    // Least squares in three physical DOF, with the linear yaw displacement
    // eliminated exactly at each XY candidate. No fitted common-mode offset.
    // All iterations are bounded; geometry, conditioning, convergence and final
    // per-cable residual must pass before the caller's output is changed.
    bool forward(const float observed[4], const Pose& seed, float residualTolMm, Pose& out) const {
        if (!observed || !valid() || !finite(seed) ||
            !std::isfinite(residualTolMm) || residualTolMm <= 0) return false;
        for (int i = 0; i < 4; ++i) if (!std::isfinite(observed[i])) return false;
        float x = seed.x, y = seed.y;
        Fit fit;
        if (!evaluate(observed, x, y, fit)) return false;
        bool converged = false;
        for (int iteration = 0; iteration < 32; ++iteration) {
            float original[4][2];
            if (!geometry_.jacobian(x, y, original)) return false;
            double yawX = 0, yawY = 0;
            for (int i = 0; i < 4; ++i) {
                yawX += sign(i) * original[i][0] / 4.0;
                yawY += sign(i) * original[i][1] / 4.0;
            }
            double a = 0, b = 0, c = 0, gx = 0, gy = 0;
            for (int i = 0; i < 4; ++i) {
                const double jx = original[i][0] - sign(i) * yawX;
                const double jy = original[i][1] - sign(i) * yawY;
                a += jx * jx; b += jx * jy; c += jy * jy;
                gx += jx * fit.residual[i]; gy += jy * fit.residual[i];
            }
            const double determinant = a * c - b * b;
            // Column-normalized rank check on the yaw-eliminated Jacobian.
            if (!(a > 1e-8 && c > 1e-8 && determinant > 1e-6 * a * c)) return false;
            double dx = (b * gy - c * gx) / determinant;
            double dy = (b * gx - a * gy) / determinant;
            const double step = std::hypot(dx, dy);
            if (!std::isfinite(step)) return false;
            // Float XY geometry has a few 1e-5 mm of evaluation noise.
            if (step <= 5e-5) { converged = true; break; }
            if (step > 20.0) { dx *= 20.0 / step; dy *= 20.0 / step; }
            bool improved = false;
            double scale = 1.0;
            for (int trial = 0; trial < 16; ++trial, scale *= 0.5) {
                const float nextX = static_cast<float>(x + scale * dx);
                const float nextY = static_cast<float>(y + scale * dy);
                Fit candidate;
                if (evaluate(observed, nextX, nextY, candidate) && candidate.cost < fit.cost) {
                    x = nextX; y = nextY; fit = candidate; improved = true; break;
                }
            }
            // At nonzero residual, float length roundoff can hide a few
            // microns of XY improvement (e.g. 1.57 um at 1.02 mm residual).
            // Bound stagnation at 5 um, below half a count on the 9 mm winch;
            // Apply the same bound at the iteration limit: roundoff can also
            // produce tiny accepted improvements without reaching 5e-5 mm.
            // Still enforce the unchanged per-cable residual limit below.
            if (!improved || iteration == 31) {
                if (step <= 5e-3) { converged = true; break; }
                return false;
            }
        }
        if (!converged) return false;
        const Pose result(x, y, static_cast<float>(fit.displacement / radius_ / kRadiansPerDegree));
        if (!finite(result) || residualMax(observed, result) > residualTolMm) return false;
        out = result;
        return true;
    }

    float residualMax(const float observed[4], const Pose& pose) const {
        float predicted[4];
        if (!observed || !inverse(pose, predicted)) return std::numeric_limits<float>::infinity();
        float maximum = 0;
        for (int i = 0; i < 4; ++i) {
            if (!std::isfinite(observed[i])) return std::numeric_limits<float>::infinity();
            const float residual = std::fabs(observed[i] - predicted[i]);
            if (residual > maximum) maximum = residual;
        }
        return maximum;
    }

private:
    struct Fit {
        double residual[4];
        double displacement;
        double cost;
    };
    bool evaluate(const float observed[4], float x, float y, Fit& fit) const {
        float lengths[4];
        if (!geometry_.inverse(x, y, lengths)) return false;
        fit.displacement = 0;
        for (int i = 0; i < 4; ++i)
            fit.displacement += sign(i) * (static_cast<double>(observed[i]) - lengths[i]) / 4.0;
        fit.cost = 0;
        for (int i = 0; i < 4; ++i) {
            fit.residual[i] = lengths[i] + sign(i) * fit.displacement - observed[i];
            fit.cost += fit.residual[i] * fit.residual[i];
        }
        return std::isfinite(fit.cost);
    }
    static constexpr float kRadiansPerDegree = 0.01745329251994329577f;
    static float sign(int i) { return static_cast<float>(YAW_CABLE_SIGN[i]); }
    static bool finite(const Pose& pose) {
        return std::isfinite(pose.x) && std::isfinite(pose.y) && std::isfinite(pose.yaw);
    }
    bool valid() const {
        if (!geometry_.valid() || !std::isfinite(geometry_.rhoMax()) ||
            !std::isfinite(geometry_.k()) || !std::isfinite(radius_) || radius_ <= 0)
            return false;
        for (int i = 0; i < 4; ++i)
            if (YAW_CABLE_SIGN[i] != -1 && YAW_CABLE_SIGN[i] != 1) return false;
        return true;
    }
    kin::Model geometry_;
    float radius_;
};

} // namespace yawkin
