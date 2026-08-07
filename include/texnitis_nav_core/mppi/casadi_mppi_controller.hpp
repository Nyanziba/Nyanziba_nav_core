/// @file
/// @brief CasADi-backed MPPI ported from 2026-R2-Packages.

#pragma once

#include <Eigen/Dense>
#include <casadi/casadi.hpp>

#include <atomic>
#include <cstdint>
#include <random>
#include <vector>

#include "texnitis_nav_core/grid_map_view.hpp"
#include "texnitis_nav_core/mppi/mecanum_kinematics.hpp"
#include "texnitis_nav_core/result.hpp"
#include "texnitis_nav_core/types.hpp"

namespace texnitis::nav_core::mppi {

struct CasadiMppiParams {
    int horizon{20};
    int num_samples{160};
    double lambda{1.25};
    Eigen::Vector3d sigma{1.2, 1.2, 0.45};
    Eigen::Vector3d u_max{2.5, 2.5, 5.0};
    double dt{0.05};
    double v_max{1.2};
    double omega_max{1.8};
    double wheel_base{0.30};
    double target_velocity{0.9};
    double goal_xy_tolerance{0.05};
    double goal_yaw_tolerance{0.10};
    int occupied_threshold{65};
    bool unknown_is_obstacle{true};
    uint64_t seed{42};
};

/// CasADi symbolic dynamics / cost evaluator plus sample-based MPPI optimizer.
///
/// This is the ROS-free port of 2026-R2-Packages'
/// mecanum_mppi_controller::MPPIController. Unlike the earlier lightweight
/// Eigen controller it consumes measured body velocity and an occupancy map.
class CasadiMppiController {
   public:
    explicit CasadiMppiController(const CasadiMppiParams &params = {});

    /// 実行中に差し替えても内部バッファ構造を壊さないパラメータだけを反映する。
    ///
    /// 反映するのは lambda / sigma / u_max / v_max / omega_max /
    /// target_velocity / goal_*_tolerance / occupied_threshold /
    /// unknown_is_obstacle。これらは computeCommand() から毎周期 params_ を
    /// 参照して使われるだけなので、値を差し替えるだけで次周期から効く。
    ///
    /// 一方で horizon は control_sequence_ の長さ、dt と wheel_base は
    /// initializeCasadi() が構築した CasADi シンボリック関数、seed は rng_ の
    /// 初期化に焼き込まれており、ここでは意図的に無視する。これらを変えるには
    /// インスタンスの再構築が必要で、ウォームスタート済みの制御列が失われる。
    ///
    /// @note 呼び出し側は computeCommand() と排他すること。
    void setTuningParams(const CasadiMppiParams &params);

    void setPlan(const Path2D &path);
    void setObstacleMap(const GridMapView &map);
    void reset();
    void cancel() noexcept;

    ControllerResult computeCommand(const Pose2D &pose,
                                    const Twist2D &velocity,
                                    Twist2D &command);
    [[nodiscard]] bool isGoalReached() const noexcept;
    [[nodiscard]] const std::vector<State> &predictedTrajectory() const noexcept;

   private:
    [[nodiscard]] State updateState(const State &state, const Control &control) const;
    [[nodiscard]] double symbolicCost(const State &state,
                                      const Control &control,
                                      const State &target,
                                      double distance_to_goal) const;
    [[nodiscard]] double obstacleCost(const State &state) const;
    [[nodiscard]] double rollout(const State &initial,
                                 const std::vector<Control> &controls,
                                 int start_index) const;
    [[nodiscard]] int nearestForwardIndex(const State &state, int current_index) const;
    void buildTargetTrajectory(const Path2D &path);
    void initializeCasadi();

    CasadiMppiParams params_;
    MecanumKinematics kinematics_;
    std::vector<State> target_trajectory_;
    std::vector<Control> control_sequence_;
    std::vector<State> predicted_trajectory_;
    std::vector<int8_t> map_data_;
    int map_width_{0};
    int map_height_{0};
    double map_resolution_{0.05};
    double map_origin_x_{0.0};
    double map_origin_y_{0.0};
    int current_index_{0};
    bool goal_reached_{false};
    std::atomic<bool> cancelled_{false};
    std::mt19937_64 rng_;
    casadi::Function dynamics_function_;
    casadi::Function cost_function_;
};

}  // namespace texnitis::nav_core::mppi
