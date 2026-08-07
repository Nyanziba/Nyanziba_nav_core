#include "texnitis_nav_core/mppi/casadi_mppi_controller.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace texnitis::nav_core::mppi {

CasadiMppiController::CasadiMppiController(const CasadiMppiParams &params)
    : params_(params),
      kinematics_(params.v_max, params.omega_max, params.dt, params.wheel_base),
      control_sequence_(static_cast<size_t>(std::max(1, params.horizon)), Control::Zero()),
      rng_(params.seed == 0 ? 42 : params.seed) {
    initializeCasadi();
}

void CasadiMppiController::setTuningParams(const CasadiMppiParams &params) {
    // 構造に影響しないフィールドだけを個別にコピーする。params_ 全体を
    // 代入してしまうと horizon / dt / wheel_base / seed が control_sequence_ や
    // CasADi 関数と食い違い、未定義動作になる。
    params_.lambda = params.lambda;
    params_.sigma = params.sigma;
    params_.u_max = params.u_max;
    params_.v_max = params.v_max;
    params_.omega_max = params.omega_max;
    // target_velocity は buildTargetTrajectory() 経由でのみ使われるため、
    // 反映されるのは次に setPlan() が呼ばれた時点 (次のゴール) からとなる。
    params_.target_velocity = params.target_velocity;
    params_.goal_xy_tolerance = params.goal_xy_tolerance;
    params_.goal_yaw_tolerance = params.goal_yaw_tolerance;
    params_.occupied_threshold = params.occupied_threshold;
    params_.unknown_is_obstacle = params.unknown_is_obstacle;
}

void CasadiMppiController::initializeCasadi() {
    using casadi::SX;
    const SX state = SX::sym("state", 6);
    const SX control = SX::sym("control", 3);
    const SX target = SX::sym("target", 6);
    const SX distance = SX::sym("distance");
    const SX theta = state(2);
    const SX vx_next = state(3) + control(0) * params_.dt;
    const SX vy_next = state(4) + control(1) * params_.dt;
    const SX wz_next = state(5) + control(2) * params_.dt;
    const SX next = SX::vertcat({
        state(0) + (vx_next * cos(theta) - vy_next * sin(theta)) * params_.dt,
        state(1) + (vx_next * sin(theta) + vy_next * cos(theta)) * params_.dt,
        state(2) + wz_next * params_.dt,
        vx_next,
        vy_next,
        wz_next,
    });
    dynamics_function_ = casadi::Function("r2_mppi_dynamics", {state, control}, {next});

    const SX dx = state(0) - target(0);
    const SX dy = state(1) - target(1);
    const SX dyaw = atan2(sin(state(2) - target(2)), cos(state(2) - target(2)));
    const SX dvx = state(3) - target(3);
    const SX dvy = state(4) - target(4);
    const SX dwz = state(5) - target(5);
    const SX speed = sqrt(state(3) * state(3) + state(4) * state(4));
    const SX target_speed = fmax(0.0, distance * 0.5);
    const SX approach_cost =
        SX::if_else(distance < 1.0, 100.0 * pow(speed - target_speed, 2), 0.0);
    const SX cost =
        120.0 * (dx * dx + dy * dy) +
        15.0 * dyaw * dyaw +
        4.0 * (dvx * dvx + dvy * dvy) +
        2.0 * dwz * dwz +
        0.05 * SX::dot(control, control) +
        0.5 * state(4) * state(4) +
        5.0 * state(5) * state(5) +
        approach_cost;
    cost_function_ =
        casadi::Function("r2_mppi_cost", {state, control, target, distance}, {cost});
}

void CasadiMppiController::setPlan(const Path2D &path) {
    buildTargetTrajectory(path);
    current_index_ = 0;
    goal_reached_ = false;
    cancelled_.store(false, std::memory_order_relaxed);
    std::fill(control_sequence_.begin(), control_sequence_.end(), Control::Zero());
}

void CasadiMppiController::buildTargetTrajectory(const Path2D &path) {
    target_trajectory_.clear();
    target_trajectory_.reserve(path.poses.size());
    for (size_t index = 0; index < path.poses.size(); ++index) {
        State target = State::Zero();
        target(0) = path.poses[index].x;
        target(1) = path.poses[index].y;
        if (index + 1 < path.poses.size()) {
            const double dx = path.poses[index + 1].x - path.poses[index].x;
            const double dy = path.poses[index + 1].y - path.poses[index].y;
            target(2) = std::atan2(dy, dx);
            target(3) = params_.target_velocity;
        } else {
            target(2) = path.poses[index].yaw;
        }
        target_trajectory_.push_back(target);
    }
}

void CasadiMppiController::setObstacleMap(const GridMapView &map) {
    map_width_ = map.width;
    map_height_ = map.height;
    map_resolution_ = map.resolution;
    map_origin_x_ = map.origin_x;
    map_origin_y_ = map.origin_y;
    const size_t size = static_cast<size_t>(std::max(0, map.width * map.height));
    map_data_.assign(map.data, map.data + size);
}

void CasadiMppiController::reset() {
    target_trajectory_.clear();
    predicted_trajectory_.clear();
    current_index_ = 0;
    goal_reached_ = false;
    cancelled_.store(false, std::memory_order_relaxed);
    std::fill(control_sequence_.begin(), control_sequence_.end(), Control::Zero());
}

void CasadiMppiController::cancel() noexcept {
    cancelled_.store(true, std::memory_order_relaxed);
}

State CasadiMppiController::updateState(const State &state, const Control &control) const {
    const casadi::DM state_dm(std::vector<double>(state.data(), state.data() + state.size()));
    const casadi::DM control_dm(
        std::vector<double>(control.data(), control.data() + control.size()));
    const auto result = dynamics_function_(std::vector<casadi::DM>{state_dm, control_dm});
    State next;
    const auto values = result.front().get_elements();
    for (Eigen::Index index = 0; index < next.size(); ++index) {
        next(index) = values[static_cast<size_t>(index)];
    }
    const double speed = std::hypot(next(3), next(4));
    if (speed > params_.v_max) {
        next(3) *= params_.v_max / speed;
        next(4) *= params_.v_max / speed;
    }
    next(5) = clamp(next(5), -params_.omega_max, params_.omega_max);
    next(2) = normalizeAngle(next(2));
    return next;
}

double CasadiMppiController::symbolicCost(const State &state,
                                         const Control &control,
                                         const State &target,
                                         double distance_to_goal) const {
    const casadi::DM state_dm(std::vector<double>(state.data(), state.data() + state.size()));
    const casadi::DM control_dm(
        std::vector<double>(control.data(), control.data() + control.size()));
    const casadi::DM target_dm(
        std::vector<double>(target.data(), target.data() + target.size()));
    const auto result = cost_function_(
        std::vector<casadi::DM>{state_dm, control_dm, target_dm, distance_to_goal});
    return static_cast<double>(result.front()) + obstacleCost(state);
}

double CasadiMppiController::obstacleCost(const State &state) const {
    if (map_data_.empty() || map_width_ <= 0 || map_height_ <= 0) {
        return 0.0;
    }
    const int grid_x = static_cast<int>(
        std::floor((state(0) - map_origin_x_) / map_resolution_));
    const int grid_y = static_cast<int>(
        std::floor((state(1) - map_origin_y_) / map_resolution_));
    if (grid_x < 0 || grid_x >= map_width_ || grid_y < 0 || grid_y >= map_height_) {
        return 5000.0;
    }
    const auto occupied = [this](int x, int y) {
        if (x < 0 || x >= map_width_ || y < 0 || y >= map_height_) {
            return true;
        }
        const int8_t value = map_data_[static_cast<size_t>(y * map_width_ + x)];
        return value < 0 ? params_.unknown_is_obstacle : value >= params_.occupied_threshold;
    };
    if (occupied(grid_x, grid_y)) {
        return 5000.0;
    }
    double nearest = std::numeric_limits<double>::infinity();
    constexpr int radius = 6;
    for (int dy = -radius; dy <= radius; ++dy) {
        for (int dx = -radius; dx <= radius; ++dx) {
            if (occupied(grid_x + dx, grid_y + dy)) {
                nearest = std::min(nearest, std::hypot(dx, dy) * map_resolution_);
            }
        }
    }
    return std::isfinite(nearest) ? 180.0 * std::exp(-4.0 * nearest) : 0.0;
}

int CasadiMppiController::nearestForwardIndex(const State &state, int current_index) const {
    if (target_trajectory_.empty()) {
        return 0;
    }
    const int final_index = static_cast<int>(target_trajectory_.size()) - 1;
    const int begin = std::clamp(current_index - 3, 0, final_index);
    const int end = std::min(final_index, current_index + 25);
    double best_distance = std::numeric_limits<double>::infinity();
    int best_index = begin;
    for (int index = begin; index <= end; ++index) {
        const double distance = (state.head<2>() - target_trajectory_[index].head<2>()).norm();
        if (distance < best_distance) {
            best_distance = distance;
            best_index = index;
        }
    }
    return std::max(current_index, best_index);
}

double CasadiMppiController::rollout(const State &initial,
                                    const std::vector<Control> &controls,
                                    int start_index) const {
    State state = initial;
    double total = 0.0;
    const State &goal = target_trajectory_.back();
    for (int step = 0; step < params_.horizon; ++step) {
        const int target_index = std::min(
            start_index + step, static_cast<int>(target_trajectory_.size()) - 1);
        const double distance = (state.head<2>() - goal.head<2>()).norm();
        total += symbolicCost(state, controls[static_cast<size_t>(step)],
                              target_trajectory_[target_index], distance);
        state = updateState(state, controls[static_cast<size_t>(step)]);
    }
    const double distance = (state.head<2>() - goal.head<2>()).norm();
    total += 2.5 * symbolicCost(state, Control::Zero(), goal, distance);
    return total;
}

ControllerResult CasadiMppiController::computeCommand(const Pose2D &pose,
                                                       const Twist2D &velocity,
                                                       Twist2D &command) {
    command = {};
    if (cancelled_.load(std::memory_order_relaxed)) {
        return ControllerResult::Cancelled;
    }
    if (target_trajectory_.empty()) {
        return ControllerResult::EmptyPath;
    }
    const State &goal = target_trajectory_.back();
    const double xy_error = std::hypot(goal(0) - pose.x, goal(1) - pose.y);
    const double yaw_error = std::abs(shortestAngularDiff(pose.yaw, goal(2)));
    if (xy_error <= params_.goal_xy_tolerance &&
        yaw_error <= params_.goal_yaw_tolerance) {
        goal_reached_ = true;
        return ControllerResult::GoalReached;
    }

    State initial;
    initial << pose.x, pose.y, pose.yaw, velocity.vx, velocity.vy, velocity.wz;
    current_index_ = nearestForwardIndex(initial, current_index_);
    const int samples = std::max(1, params_.num_samples);
    std::normal_distribution<double> noise_x(0.0, params_.sigma(0));
    std::normal_distribution<double> noise_y(0.0, params_.sigma(1));
    std::normal_distribution<double> noise_w(0.0, params_.sigma(2));
    std::vector<std::vector<Control>> sample_controls(
        static_cast<size_t>(samples), std::vector<Control>(control_sequence_.size()));
    std::vector<double> costs(static_cast<size_t>(samples));
    for (int sample = 0; sample < samples; ++sample) {
        for (size_t step = 0; step < control_sequence_.size(); ++step) {
            Control control =
                control_sequence_[step] + Control(noise_x(rng_), noise_y(rng_), noise_w(rng_));
            for (Eigen::Index axis = 0; axis < control.size(); ++axis) {
                control(axis) = clamp(control(axis), -params_.u_max(axis), params_.u_max(axis));
            }
            sample_controls[static_cast<size_t>(sample)][step] = control;
        }
        costs[static_cast<size_t>(sample)] =
            rollout(initial, sample_controls[static_cast<size_t>(sample)], current_index_);
    }
    const double minimum = *std::min_element(costs.begin(), costs.end());
    double weight_sum = 0.0;
    std::vector<double> weights(costs.size());
    for (size_t sample = 0; sample < costs.size(); ++sample) {
        weights[sample] = std::exp(-(costs[sample] - minimum) /
                                   std::max(1e-9, params_.lambda));
        weight_sum += weights[sample];
    }
    if (!std::isfinite(weight_sum) || weight_sum <= 0.0) {
        return ControllerResult::ComputationFailed;
    }
    for (size_t step = 0; step < control_sequence_.size(); ++step) {
        Control weighted = Control::Zero();
        for (size_t sample = 0; sample < sample_controls.size(); ++sample) {
            weighted += weights[sample] * sample_controls[sample][step];
        }
        control_sequence_[step] = weighted / weight_sum;
    }
    const State next = updateState(initial, control_sequence_.front());
    command = {next(3), next(4), next(5)};
    predicted_trajectory_.clear();
    predicted_trajectory_.push_back(initial);
    State predicted = initial;
    for (const Control &control : control_sequence_) {
        predicted = updateState(predicted, control);
        predicted_trajectory_.push_back(predicted);
    }
    std::rotate(control_sequence_.begin(), control_sequence_.begin() + 1,
                control_sequence_.end());
    control_sequence_.back().setZero();
    goal_reached_ = false;
    return ControllerResult::Success;
}

bool CasadiMppiController::isGoalReached() const noexcept {
    return goal_reached_;
}

const std::vector<State> &CasadiMppiController::predictedTrajectory() const noexcept {
    return predicted_trajectory_;
}

}  // namespace texnitis::nav_core::mppi
