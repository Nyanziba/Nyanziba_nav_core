// DwppController: pure pursuit 曲率 + dynamic window による速度選択。
// Ohnishi & Takahashi, arXiv:2601.15006 §3 に従う。

#include "texnitis_nav_core/controllers/dwpp_controller.hpp"

#include "texnitis_nav_core/controllers/dynamic_window.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace texnitis::nav_core {

void DwppController::setPlan (const Path2D &path) {
    path_ = path;
    goal_checker_.reset ();
    last_command_      = Twist2D{};
    last_goal_reached_ = false;
    cancel_flag_.store (false, std::memory_order_relaxed);
}

size_t DwppController::findClosestIndex (const Pose2D &current) const {
    size_t best_idx  = 0;
    double best_dist = std::numeric_limits<double>::infinity ();
    for (size_t i = 0; i < path_.poses.size (); ++i) {
        const double d = std::hypot (path_.poses[i].x - current.x, path_.poses[i].y - current.y);
        if (d < best_dist) {
            best_dist = d;
            best_idx  = i;
        }
    }
    return best_idx;
}

size_t DwppController::findLookaheadIndex (size_t closest_idx, double lookahead_dist) const {
    double accumulated = 0.0;
    size_t target_idx  = closest_idx;
    for (size_t i = closest_idx; i + 1 < path_.poses.size (); ++i) {
        accumulated += std::hypot (path_.poses[i + 1].x - path_.poses[i].x,
                                   path_.poses[i + 1].y - path_.poses[i].y);
        target_idx = i + 1;
        if (accumulated >= lookahead_dist) {
            break;
        }
    }
    return target_idx;
}

double DwppController::remainingPathDistance (size_t from_idx) const {
    double distance = 0.0;
    for (size_t i = from_idx; i + 1 < path_.poses.size (); ++i) {
        distance += std::hypot (path_.poses[i + 1].x - path_.poses[i].x,
                                path_.poses[i + 1].y - path_.poses[i].y);
    }
    return distance;
}

double DwppController::regulatedLinearVelocity (double curvature,
                                                double remaining_distance) const noexcept {
    double regulated = params_.max_linear_velocity;

    // 曲率ヒューリスティック（式 9）: R < R_min で線形に落とす
    if (params_.min_turning_radius > 0.0 && std::fabs (curvature) > 1e-9) {
        const double radius = 1.0 / std::fabs (curvature);
        if (radius < params_.min_turning_radius) {
            regulated *= radius / params_.min_turning_radius;
        }
    }
    regulated = std::max (regulated, params_.min_regulated_velocity);

    // ゴール近接ヒューリスティック（式 11, 13）
    if (params_.approach_distance > 0.0 && remaining_distance < params_.approach_distance) {
        const double approach = params_.max_linear_velocity * remaining_distance / params_.approach_distance;
        regulated = std::min (regulated, std::max (approach, params_.approach_min_velocity));
    }
    return std::min (regulated, params_.max_linear_velocity);
}

ControllerResult DwppController::computeCommand (const Pose2D &current, Twist2D &cmd_out) {
    cmd_out = Twist2D{};
    if (cancel_flag_.load (std::memory_order_relaxed)) {
        return ControllerResult::Cancelled;
    }
    if (path_.poses.empty ()) {
        return ControllerResult::EmptyPath;
    }

    const Pose2D goal = path_.poses.back ();
    if (goal_checker_.isReached (current, goal)) {
        last_goal_reached_ = true;
        last_command_      = Twist2D{};
        return ControllerResult::GoalReached;
    }

    const DynamicWindow window = computeDynamicWindow (
        last_command_, params_.max_linear_velocity, params_.max_angular_velocity,
        params_.max_linear_acceleration, params_.max_linear_deceleration,
        params_.max_angular_acceleration, params_.max_angular_deceleration, params_.control_dt);

    if (goal_checker_.isXYReached (current, goal)) {
        // 到達後はその場回転でゴール yaw に合わせる。v は window 内で 0 に最も近い値。
        // P 制御（yaw_err / dt だと毎周期 window 上限を叩き続けて振動する）。
        const double yaw_err = shortestAngularDiff (current.yaw, goal.yaw);
        const double wz_des  = clamp (params_.yaw_alignment_gain * yaw_err,
                                      -params_.max_angular_velocity, params_.max_angular_velocity);
        cmd_out.vx = clamp (0.0, window.min_linear, window.max_linear);
        cmd_out.wz = clamp (wz_des, window.min_angular, window.max_angular);
        last_command_      = cmd_out;
        last_goal_reached_ = false;
        return ControllerResult::Success;
    }

    // Lookahead 点（APP 式 8）と曲率（式 5）
    const double lookahead_dist = clamp (last_command_.vx * params_.lookahead_time,
                                         params_.min_lookahead_distance,
                                         params_.max_lookahead_distance);
    const size_t  closest_idx = findClosestIndex (current);
    const size_t  target_idx  = findLookaheadIndex (closest_idx, lookahead_dist);
    const Pose2D &target      = path_.poses[target_idx];
    const double  dx          = target.x - current.x;
    const double  dy          = target.y - current.y;
    const double  distance    = std::hypot (dx, dy);
    if (distance < 1e-6) {
        cmd_out = selectVelocityOnCurvatureLine (applyRegulation (window, 0.0), 0.0);
        last_command_ = cmd_out;
        return ControllerResult::Success;
    }
    const double heading_to_target = shortestAngularDiff (current.yaw, std::atan2 (dy, dx));
    const double curvature         = 2.0 * std::sin (heading_to_target) / distance;

    // ponytail: 残距離は「最近傍点までの直線 + そこから終端までの折れ線」。
    // 最近傍は弧長ではなくユークリッド最近傍なので自己交差する経路では誤差が出る。
    const double remaining = std::hypot (path_.poses[closest_idx].x - current.x,
                                         path_.poses[closest_idx].y - current.y) +
                             remainingPathDistance (closest_idx);
    const double regulated = regulatedLinearVelocity (curvature, remaining);

    cmd_out            = selectVelocityOnCurvatureLine (applyRegulation (window, regulated), curvature);
    cmd_out.vy         = 0.0;
    last_command_      = cmd_out;
    last_goal_reached_ = false;
    return ControllerResult::Success;
}

bool DwppController::isGoalReached (double dist_tolerance, double angle_tolerance) const {
    (void) dist_tolerance;
    (void) angle_tolerance;
    return last_goal_reached_;
}

}  // namespace texnitis::nav_core
