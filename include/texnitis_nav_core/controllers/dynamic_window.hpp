/// @file
/// @brief Dynamic Window Pure Pursuit の速度空間演算（ROS 非依存・純関数）。
///
/// Ohnishi & Takahashi, "DWPP: Dynamic Window Pure Pursuit Considering
/// Velocity and Acceleration Constraints" (arXiv:2601.15006) の §3 を実装。
/// (v, ω) 平面上で、1 制御周期に到達可能な矩形（dynamic window）のうち
/// 直線 ω = κ v に最も近い点を指令速度として選ぶ。

#pragma once

#include "texnitis_nav_core/types.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

namespace texnitis::nav_core {

struct DynamicWindow {
    double min_linear{0.0};
    double max_linear{0.0};
    double min_angular{0.0};
    double max_angular{0.0};
};

/// 1 軸分の到達可能区間。現在速度の符号で「加速/減速」の向きを決める（式 14-17）。
/// 速度 ≈ 0 では両方向とも accel を使う（Nav2 実装と同じ: 停止からの立ち上がりは加速）。
[[nodiscard]] inline std::pair<double, double> reachableInterval (double current,
                                                                  double min_limit,
                                                                  double max_limit,
                                                                  double accel,
                                                                  double decel,
                                                                  double dt) noexcept {
    constexpr double kZero = 1e-3;
    double lo = 0.0;
    double hi = 0.0;
    if (current > kZero) {
        hi = current + accel * dt;
        lo = current - decel * dt;
    } else if (current < -kZero) {
        hi = current + decel * dt;
        lo = current - accel * dt;
    } else {
        hi = current + accel * dt;
        lo = current - accel * dt;
    }
    return {std::max (lo, min_limit), std::min (hi, max_limit)};
}

/// @brief 現在速度と制約から dynamic window を作る（§3.1）。前進専用: v ∈ [0, v_max]。
[[nodiscard]] inline DynamicWindow computeDynamicWindow (const Twist2D &current,
                                                        double max_linear_velocity,
                                                        double max_angular_velocity,
                                                        double linear_accel,
                                                        double linear_decel,
                                                        double angular_accel,
                                                        double angular_decel,
                                                        double dt) noexcept {
    DynamicWindow window;
    std::tie (window.min_linear, window.max_linear) = reachableInterval (
        current.vx, 0.0, max_linear_velocity, linear_accel, linear_decel, dt);
    std::tie (window.min_angular, window.max_angular) = reachableInterval (
        current.wz, -max_angular_velocity, max_angular_velocity, angular_accel, angular_decel, dt);
    return window;
}

/// @brief 並進速度の許容範囲 [0, v_reg] と交差させる（§3.2）。
///
/// 空集合（window 全体が v_reg より速い＝1 周期では減速しきれない）になったら
/// window の下限へ潰す。つまり regulation は加速度制約の下での soft cap で、
/// 指令が一時的に v_reg を超えることはある（意図通り、Nav2 実装と同じ）。
[[nodiscard]] inline DynamicWindow applyRegulation (DynamicWindow window,
                                                   double regulated_linear_velocity) noexcept {
    const double v_reg = std::max (0.0, regulated_linear_velocity);
    window.min_linear = std::max (window.min_linear, 0.0);
    window.max_linear = std::min (window.max_linear, v_reg);
    if (window.min_linear > window.max_linear) {
        // window 全体が v_reg より速い → 減速できる最小値へ潰す
        window.max_linear = window.min_linear;
    }
    return window;
}

/// @brief window 内で直線 ω = κ v に最も近い点を選ぶ（§3.3）。
///
/// 直線が window と交差する場合は交点のうち v が最大のもの。交差しない
/// 場合は矩形の凸性から 4 頂点のいずれかが最近点なので、その中で距離最小
///（同距離なら v 最大）を返す。
[[nodiscard]] inline Twist2D selectVelocityOnCurvatureLine (const DynamicWindow &window,
                                                           double curvature) noexcept {
    Twist2D command;
    const auto inside = [&window] (double v, double w) noexcept {
        constexpr double kTolerance = 1e-9;
        return v >= window.min_linear - kTolerance && v <= window.max_linear + kTolerance &&
               w >= window.min_angular - kTolerance && w <= window.max_angular + kTolerance;
    };

    if (std::fabs (curvature) < 1e-6) {
        command.vx = window.max_linear;
        command.wz = clamp (0.0, window.min_angular, window.max_angular);
        return command;
    }

    // 直線と矩形 4 辺の交点候補
    const std::array<std::pair<double, double>, 4> intersections{{
        {window.min_linear, curvature * window.min_linear},
        {window.max_linear, curvature * window.max_linear},
        {window.min_angular / curvature, window.min_angular},
        {window.max_angular / curvature, window.max_angular},
    }};
    bool   found  = false;
    double best_v = -std::numeric_limits<double>::infinity ();
    double best_w = 0.0;
    for (const auto &[v, w] : intersections) {
        if (inside (v, w) && v > best_v) {
            found  = true;
            best_v = v;
            best_w = w;
        }
    }
    if (found) {
        command.vx = best_v;
        command.wz = clamp (best_w, window.min_angular, window.max_angular);
        return command;
    }

    // 交差なし: 4 頂点のうち直線に最も近いもの
    const std::array<std::pair<double, double>, 4> corners{{
        {window.min_linear, window.min_angular},
        {window.min_linear, window.max_angular},
        {window.max_linear, window.min_angular},
        {window.max_linear, window.max_angular},
    }};
    const double normalizer   = std::sqrt (curvature * curvature + 1.0);
    double       best_dist    = std::numeric_limits<double>::infinity ();
    best_v                    = -std::numeric_limits<double>::infinity ();
    for (const auto &[v, w] : corners) {
        const double dist = std::fabs (curvature * v - w) / normalizer;
        const bool closer = dist < best_dist - 1e-9;
        const bool tie_faster = std::fabs (dist - best_dist) <= 1e-9 && v > best_v;
        if (closer || tie_faster) {
            best_dist = dist;
            best_v    = v;
            best_w    = w;
        }
    }
    command.vx = best_v;
    command.wz = best_w;
    return command;
}

}  // namespace texnitis::nav_core
