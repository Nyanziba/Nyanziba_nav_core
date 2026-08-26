/// @file
/// @brief Dynamic Window Pure Pursuit (DWPP) コントローラ。
///
/// Pure pursuit の曲率 κ = 2 sin φ / l に対し、指令 (v, ω) を「1 制御周期で
/// 到達可能な dynamic window の中で直線 ω = κ v に最も近い点」として選ぶ。
/// これにより速度・加速度制約を明示的に満たしつつ、急カーブでは自動的に
/// 減速する（Nav2 Lyrical の RegulatedPurePursuit `use_dynamic_window` 相当）。
///
/// 差動駆動系の (vx, wz) 指令であり vy は常に 0。オムニ機体でも横移動は使わない。

#pragma once

#include "texnitis_nav_core/controller_base.hpp"
#include "texnitis_nav_core/controllers/dwpp_params.hpp"
#include "texnitis_nav_core/goal_checker.hpp"

#include <atomic>
#include <cstddef>

namespace texnitis::nav_core {

class DwppController final : public ControllerBase {
   public:
    DwppController () = default;
    explicit DwppController (const DwppParams &params)
        : params_ (params), goal_checker_ (params.goal_checker) {}

    void setParams (const DwppParams &params) {
        params_ = params;
        goal_checker_.setParams (params.goal_checker);
    }
    [[nodiscard]] const DwppParams &params () const noexcept { return params_; }

    void setPlan (const Path2D &path) override;

    [[nodiscard]] ControllerResult computeCommand (const Pose2D &current_pose,
                                                   Twist2D      &cmd_out) override;

    [[nodiscard]] bool isGoalReached (double dist_tolerance,
                                      double angle_tolerance) const override;

    void cancel () noexcept override { cancel_flag_.store (true, std::memory_order_relaxed); }

    void reset () override {
        cancel_flag_.store (false, std::memory_order_relaxed);
        goal_checker_.reset ();
        path_.poses.clear ();
        last_command_ = Twist2D{};
        last_goal_reached_ = false;
    }

    /// 曲率・ゴール近接による並進上限（RPP 式 9, 11, 13）。テスト用に公開。
    [[nodiscard]] double regulatedLinearVelocity (double curvature,
                                                  double remaining_distance) const noexcept;

   private:
    [[nodiscard]] size_t findClosestIndex (const Pose2D &current) const;
    [[nodiscard]] size_t findLookaheadIndex (size_t closest_idx, double lookahead_dist) const;
    [[nodiscard]] double remainingPathDistance (size_t from_idx) const;

    DwppParams  params_{};
    GoalChecker goal_checker_{};
    Path2D      path_;

    Twist2D last_command_{};

    std::atomic<bool> cancel_flag_{false};
    mutable bool      last_goal_reached_{false};
};

}  // namespace texnitis::nav_core
