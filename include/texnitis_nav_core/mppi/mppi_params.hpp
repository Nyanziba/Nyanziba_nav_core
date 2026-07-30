/// @file
/// @brief MPPI コントローラのパラメータ。

#pragma once

#include <cstdint>

#include <Eigen/Dense>

#include "texnitis_nav_core/goal_checker.hpp"

namespace texnitis::nav_core::mppi {

struct MppiParams {
    int horizon{25};
    int num_samples{256};
    double lambda{0.10};
    Eigen::Vector3d sigma{Eigen::Vector3d(0.30, 0.30, 0.40)};
    Eigen::Vector3d u_max{Eigen::Vector3d(1.50, 1.50, 1.50)};
    double dt{0.05};
    double w_track{1.0};
    double w_control{0.05};
    double w_yaw{0.30};
    double v_max{0.50};
    double omega_max{1.50};
    double wheel_base{0.30};
    uint64_t seed{42u};
    GoalCheckerParams goal_checker{};
};

}  // namespace texnitis::nav_core::mppi
