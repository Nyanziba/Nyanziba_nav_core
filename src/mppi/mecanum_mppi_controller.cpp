#include "texnitis_nav_core/mppi/mecanum_mppi_controller.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace texnitis::nav_core::mppi {
namespace {

State poseToState(const Pose2D &pose, const Eigen::Vector3d &body_vel) noexcept {
    State state = State::Zero();
    state(0) = pose.x;
    state(1) = pose.y;
    state(2) = pose.yaw;
    state(3) = body_vel(0);
    state(4) = body_vel(1);
    state(5) = body_vel(2);
    return state;
}

}  // namespace

MecanumMppiController::MecanumMppiController(const MppiParams &params) {
    setParams(params);
}

void MecanumMppiController::setParams(const MppiParams &params) {
    params_ = params;
    kinematics_ = MecanumKinematics(
        params.v_max, params.omega_max, params.dt, params.wheel_base);
    goal_checker_.setParams(params.goal_checker);
    rng_.seed(params.seed != 0 ? params.seed : 42u);
    u_nominal_.assign(
        static_cast<size_t>(std::max(1, params.horizon)), Control::Zero());
    body_velocity_.setZero();
}

void MecanumMppiController::setPlan(const Path2D &path) {
    path_ = path;
    goal_checker_.reset();
    rng_.seed(params_.seed != 0 ? params_.seed : 42u);
    std::fill(u_nominal_.begin(), u_nominal_.end(), Control::Zero());
    body_velocity_.setZero();
    cancel_flag_.store(false, std::memory_order_relaxed);
    last_goal_reached_ = false;
}

void MecanumMppiController::reset() {
    cancel_flag_.store(false, std::memory_order_relaxed);
    goal_checker_.reset();
    path_.poses.clear();
    rng_.seed(params_.seed != 0 ? params_.seed : 42u);
    std::fill(u_nominal_.begin(), u_nominal_.end(), Control::Zero());
    body_velocity_.setZero();
    last_goal_reached_ = false;
}

size_t MecanumMppiController::nearestIndex(double x, double y) const noexcept {
    size_t best_idx = 0;
    double best_dist = std::numeric_limits<double>::infinity();
    for (size_t i = 0; i < path_.poses.size(); ++i) {
        const double dx = path_.poses[i].x - x;
        const double dy = path_.poses[i].y - y;
        const double distance = dx * dx + dy * dy;
        if (distance < best_dist) {
            best_dist = distance;
            best_idx = i;
        }
    }
    return best_idx;
}

double MecanumMppiController::rolloutCost(
    const std::vector<State> &trajectory,
    const std::vector<Control> &controls,
    size_t nearest_path_idx) const noexcept {
    if (path_.poses.empty() || trajectory.empty()) {
        return std::numeric_limits<double>::infinity();
    }

    const Pose2D &goal = path_.poses.back();
    double cost = 0.0;
    size_t path_idx = nearest_path_idx;
    for (size_t step = 0; step < trajectory.size(); ++step) {
        const State &state = trajectory[step];
        double best_distance =
            std::pow(path_.poses[path_idx].x - state(0), 2) +
            std::pow(path_.poses[path_idx].y - state(1), 2);
        for (size_t j = path_idx + 1;
             j < path_.poses.size() && j < path_idx + 5; ++j) {
            const double dx = path_.poses[j].x - state(0);
            const double dy = path_.poses[j].y - state(1);
            const double distance = dx * dx + dy * dy;
            if (distance < best_distance) {
                best_distance = distance;
                path_idx = j;
            }
        }
        cost += params_.w_track * best_distance;
        const double yaw_error = shortestAngularDiff(state(2), goal.yaw);
        cost += params_.w_yaw * yaw_error * yaw_error;

        if (step < controls.size()) {
            cost += params_.w_control * controls[step].squaredNorm();
        }
    }

    const Pose2D end_pose{
        trajectory.back()(0), trajectory.back()(1), trajectory.back()(2)};
    const double goal_distance = distanceXY(end_pose, goal);
    cost += params_.w_track * 5.0 * goal_distance * goal_distance;
    return cost;
}

ControllerResult MecanumMppiController::computeCommand(
    const Pose2D &current, Twist2D &cmd_out) {
    cmd_out = Twist2D{};
    if (cancel_flag_.load(std::memory_order_relaxed)) {
        return ControllerResult::Cancelled;
    }
    if (path_.poses.empty()) {
        return ControllerResult::EmptyPath;
    }
    if (params_.horizon <= 0 || params_.num_samples <= 0) {
        return ControllerResult::NotInitialized;
    }

    const Pose2D goal = path_.poses.back();
    if (goal_checker_.isReached(current, goal)) {
        last_goal_reached_ = true;
        body_velocity_.setZero();
        return ControllerResult::GoalReached;
    }

    const State initial_state = poseToState(current, body_velocity_);
    const size_t nearest_idx = nearestIndex(current.x, current.y);
    const int horizon = params_.horizon;
    const int num_samples = params_.num_samples;

    std::vector<std::vector<Control>> all_controls(
        num_samples, std::vector<Control>(horizon));
    std::vector<double> costs(num_samples);
    std::normal_distribution<double> noise_x(0.0, params_.sigma(0));
    std::normal_distribution<double> noise_y(0.0, params_.sigma(1));
    std::normal_distribution<double> noise_w(0.0, params_.sigma(2));

    for (int sample = 0; sample < num_samples; ++sample) {
        std::vector<State> trajectory;
        trajectory.reserve(horizon + 1);
        trajectory.push_back(initial_state);
        for (int step = 0; step < horizon; ++step) {
            Control control =
                u_nominal_[step] +
                Control(noise_x(rng_), noise_y(rng_), noise_w(rng_));
            for (int axis = 0; axis < 3; ++axis) {
                control(axis) = std::clamp(
                    control(axis), -params_.u_max(axis), params_.u_max(axis));
            }
            all_controls[sample][step] = control;
            trajectory.push_back(
                kinematics_.updateState(trajectory.back(), control));
        }
        costs[sample] =
            rolloutCost(trajectory, all_controls[sample], nearest_idx);
    }

    const double min_cost = *std::min_element(costs.begin(), costs.end());
    if (!std::isfinite(min_cost)) {
        return ControllerResult::ComputationFailed;
    }

    double weight_sum = 0.0;
    std::vector<double> weights(num_samples);
    for (int sample = 0; sample < num_samples; ++sample) {
        weights[sample] = std::exp(
            -(costs[sample] - min_cost) / std::max(1e-9, params_.lambda));
        weight_sum += weights[sample];
    }
    if (weight_sum <= 0.0 || !std::isfinite(weight_sum)) {
        return ControllerResult::ComputationFailed;
    }

    for (int step = 0; step < horizon; ++step) {
        Control accumulated = Control::Zero();
        for (int sample = 0; sample < num_samples; ++sample) {
            accumulated += weights[sample] * all_controls[sample][step];
        }
        u_nominal_[step] = accumulated / weight_sum;
    }

    body_velocity_ += u_nominal_[0] * params_.dt;
    const double speed = std::hypot(body_velocity_(0), body_velocity_(1));
    if (speed > params_.v_max) {
        body_velocity_(0) *= params_.v_max / speed;
        body_velocity_(1) *= params_.v_max / speed;
    }
    if (std::abs(body_velocity_(2)) > params_.omega_max) {
        body_velocity_(2) =
            std::copysign(params_.omega_max, body_velocity_(2));
    }

    for (int step = 0; step + 1 < horizon; ++step) {
        u_nominal_[step] = u_nominal_[step + 1];
    }
    u_nominal_[horizon - 1] = Control::Zero();

    cmd_out.vx = body_velocity_(0);
    cmd_out.vy = body_velocity_(1);
    cmd_out.wz = body_velocity_(2);
    last_goal_reached_ = false;
    return ControllerResult::Success;
}

bool MecanumMppiController::isGoalReached(
    double dist_tolerance, double angle_tolerance) const {
    (void)dist_tolerance;
    (void)angle_tolerance;
    return last_goal_reached_;
}

}  // namespace texnitis::nav_core::mppi
