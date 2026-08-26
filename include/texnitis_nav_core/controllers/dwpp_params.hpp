/// @file
/// @brief DwppController (Dynamic Window Pure Pursuit) のパラメータ。

#pragma once

#include "texnitis_nav_core/goal_checker.hpp"

namespace texnitis::nav_core {

struct DwppParams {
    // --- 速度・加速度制約（dynamic window を作る）---
    double max_linear_velocity{0.50};        ///< [m/s] 前進のみ（後退はしない）
    double max_angular_velocity{1.00};       ///< [rad/s] |wz| 上限
    double max_linear_acceleration{0.50};    ///< [m/s^2]
    double max_linear_deceleration{0.50};    ///< [m/s^2] 正の値で指定
    double max_angular_acceleration{1.50};   ///< [rad/s^2]
    double max_angular_deceleration{1.50};   ///< [rad/s^2] 正の値で指定

    // --- lookahead（APP と同じ速度比例）---
    double lookahead_time{0.80};
    double min_lookahead_distance{0.30};
    double max_lookahead_distance{1.00};

    // --- RPP 由来の並進速度 regulation ---
    /// 曲率半径がこれを下回ると v_reg = v_max * R / min_turning_radius。0 で無効。
    double min_turning_radius{0.50};
    /// ゴール残距離がこれを下回ると v_reg = v_max * d_goal / approach_distance。
    double approach_distance{0.50};
    /// 上記で減速したときの下限速度 [m/s]（0 だと最後に止まりきれず進まなくなる）。
    double approach_min_velocity{0.05};
    /// regulation 後の並進下限 [m/s]。
    double min_regulated_velocity{0.05};

    /// XY 到達後の回頭 P ゲイン [1/s]: wz_des = gain * yaw_err（window でさらに制限）。
    double yaw_alignment_gain{2.0};

    /// 制御周期 [s]。dynamic window の幅 = 加速度 * control_dt。
    double control_dt{0.05};

    GoalCheckerParams goal_checker{};
};

}  // namespace texnitis::nav_core
