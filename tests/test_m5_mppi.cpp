#include "texnitis_nav_core/mppi/mecanum_kinematics.hpp"
#include "texnitis_nav_core/mppi/mecanum_mppi_controller.hpp"
#include "texnitis_nav_core/types.hpp"

#include <cmath>

#include <gtest/gtest.h>

namespace tnm = texnitis::nav_core::mppi;
namespace tnc = texnitis::nav_core;

TEST(MecanumKinematics, RestStaysAtRest) {
    tnm::MecanumKinematics kinematics(1.0, 1.0, 0.05);
    const auto next =
        kinematics.updateState(tnm::State::Zero(), tnm::Control::Zero());
    EXPECT_TRUE(next.isZero());
}

TEST(MecanumKinematics, ForwardAccelMovesPositiveX) {
    tnm::MecanumKinematics kinematics(1.0, 1.0, 0.10);
    tnm::Control control;
    control << 1.0, 0.0, 0.0;
    const auto next =
        kinematics.updateState(tnm::State::Zero(), control);
    EXPECT_GT(next(3), 0.0);
    EXPECT_GT(next(0), 0.0);
}

TEST(MecanumKinematics, VelocityMagnitudeIsClamped) {
    tnm::MecanumKinematics kinematics(0.5, 1.0, 0.10);
    tnm::State state = tnm::State::Zero();
    state(3) = 1.0;
    const auto next =
        kinematics.updateState(state, tnm::Control::Zero());
    EXPECT_LE(std::hypot(next(3), next(4)), 0.5 + 1e-9);
}

TEST(MecanumMppi, EmptyPathIsEmpty) {
    tnm::MppiParams params;
    params.horizon = 5;
    params.num_samples = 16;
    tnm::MecanumMppiController controller(params);
    tnc::Twist2D command;
    EXPECT_EQ(
        controller.computeCommand(tnc::Pose2D{}, command),
        tnc::ControllerResult::EmptyPath);
}

TEST(MecanumMppi, ProducesNonZeroCommandTowardGoal) {
    tnm::MppiParams params;
    params.horizon = 10;
    params.num_samples = 64;
    params.dt = 0.10;
    params.lambda = 0.10;
    params.sigma = Eigen::Vector3d(0.5, 0.5, 0.5);
    params.u_max = Eigen::Vector3d(2.0, 2.0, 2.0);
    params.v_max = 0.5;
    params.omega_max = 1.5;
    params.goal_checker.xy_tolerance = 0.05;
    params.goal_checker.yaw_tolerance = 0.20;
    params.goal_checker.stateful = true;
    tnm::MecanumMppiController controller(params);

    tnc::Path2D path;
    for (int i = 0; i <= 10; ++i) {
        path.poses.push_back({0.10 * i, 0.0, 0.0});
    }
    controller.setPlan(path);

    tnc::Twist2D command;
    const auto status =
        controller.computeCommand(tnc::Pose2D{0.0, 0.0, 0.0}, command);
    EXPECT_EQ(status, tnc::ControllerResult::Success);
    EXPECT_GT(command.vx, 0.0);
    EXPECT_LE(std::abs(command.vx), params.v_max + 1e-9);
}

TEST(MecanumMppi, GoalReachedReturnsZeroCommand) {
    tnm::MppiParams params;
    params.horizon = 5;
    params.num_samples = 16;
    params.goal_checker.xy_tolerance = 0.10;
    params.goal_checker.yaw_tolerance = 0.20;
    tnm::MecanumMppiController controller(params);

    tnc::Path2D path;
    path.poses = {
        {0.0, 0.0, 0.0},
        {0.5, 0.0, 0.0},
        {1.0, 0.0, 0.0},
    };
    controller.setPlan(path);

    tnc::Twist2D command;
    const auto status =
        controller.computeCommand(tnc::Pose2D{1.0, 0.0, 0.0}, command);
    EXPECT_EQ(status, tnc::ControllerResult::GoalReached);
    EXPECT_DOUBLE_EQ(command.vx, 0.0);
    EXPECT_DOUBLE_EQ(command.vy, 0.0);
    EXPECT_DOUBLE_EQ(command.wz, 0.0);
}
