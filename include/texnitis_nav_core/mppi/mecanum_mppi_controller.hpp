/// @file
/// @brief Eigen のみで動くサンプリングベース MPPI コントローラ。

#pragma once

#include <atomic>
#include <random>
#include <vector>

#include <Eigen/Dense>

#include "texnitis_nav_core/controller_base.hpp"
#include "texnitis_nav_core/goal_checker.hpp"
#include "texnitis_nav_core/mppi/mecanum_kinematics.hpp"
#include "texnitis_nav_core/mppi/mppi_params.hpp"

namespace texnitis::nav_core::mppi {

class MecanumMppiController final : public ControllerBase {
   public:
    MecanumMppiController() = default;
    explicit MecanumMppiController(const MppiParams &params);

    void setParams(const MppiParams &params);
    [[nodiscard]] const MppiParams &params() const noexcept { return params_; }
    void setPlan(const Path2D &path) override;
    [[nodiscard]] ControllerResult computeCommand(
        const Pose2D &current_pose, Twist2D &cmd_out) override;
    [[nodiscard]] bool isGoalReached(
        double dist_tolerance, double angle_tolerance) const override;
    void cancel() noexcept override {
        cancel_flag_.store(true, std::memory_order_relaxed);
    }
    void reset() override;

   private:
    [[nodiscard]] double rolloutCost(
        const std::vector<State> &trajectory,
        const std::vector<Control> &controls,
        size_t nearest_path_idx) const noexcept;
    [[nodiscard]] size_t nearestIndex(double x, double y) const noexcept;

    MppiParams params_{};
    GoalChecker goal_checker_{};
    Path2D path_;
    MecanumKinematics kinematics_{0.5, 1.5, 0.05};
    std::vector<Control> u_nominal_;
    std::mt19937_64 rng_{42};
    Eigen::Vector3d body_velocity_{Eigen::Vector3d::Zero()};
    std::atomic<bool> cancel_flag_{false};
    mutable bool last_goal_reached_{false};
};

}  // namespace texnitis::nav_core::mppi
