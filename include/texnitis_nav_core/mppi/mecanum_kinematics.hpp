/// @file
/// @brief メカナム駆動の運動学・離散時間積分。Eigen のみ依存。

#pragma once

#include <Eigen/Dense>

namespace texnitis::nav_core::mppi {

using State = Eigen::Matrix<double, 6, 1>;
using Control = Eigen::Vector3d;

class MecanumKinematics {
   public:
    MecanumKinematics(double v_max,
                      double omega_max,
                      double dt,
                      double wheel_base = 0.30) noexcept;

    [[nodiscard]] State updateState(const State &state, const Control &control) const noexcept;
    [[nodiscard]] Eigen::Vector4d getWheelSpeeds(
        double vx, double vy, double omega) const noexcept;

    [[nodiscard]] double maxVelocity() const noexcept { return v_max_; }
    [[nodiscard]] double maxAngularVelocity() const noexcept { return omega_max_; }
    [[nodiscard]] double dt() const noexcept { return dt_; }
    [[nodiscard]] double wheelBase() const noexcept { return wheel_base_; }

   private:
    double v_max_;
    double omega_max_;
    double dt_;
    double wheel_base_;
};

}  // namespace texnitis::nav_core::mppi
