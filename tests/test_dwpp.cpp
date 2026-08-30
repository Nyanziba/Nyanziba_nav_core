// DwppController / dynamic window 演算のテスト。

#include "texnitis_nav_core/controllers/dwpp_controller.hpp"
#include "texnitis_nav_core/controllers/dynamic_window.hpp"
#include "texnitis_nav_core/types.hpp"

#include <gtest/gtest.h>

#include <cmath>

namespace tnc = texnitis::nav_core;

TEST (DynamicWindow, WindowFromRestIsSymmetricInAngularAndForwardOnlyInLinear) {
    const auto window = tnc::computeDynamicWindow (tnc::Twist2D{}, 1.0, 2.0, 0.5, 0.5, 1.0, 1.0, 0.1);
    EXPECT_DOUBLE_EQ (window.min_linear, 0.0);
    EXPECT_DOUBLE_EQ (window.max_linear, 0.05);
    EXPECT_DOUBLE_EQ (window.min_angular, -0.1);
    EXPECT_DOUBLE_EQ (window.max_angular, 0.1);
}

TEST (DynamicWindow, DecelerationLimitAppliesAgainstMotionDirection) {
    const auto window = tnc::computeDynamicWindow (tnc::Twist2D{0.5, 0.0, -1.0}, 1.0, 2.0, 0.2, 0.8, 1.0, 3.0, 0.1);
    EXPECT_DOUBLE_EQ (window.max_linear, 0.52);
    EXPECT_DOUBLE_EQ (window.min_linear, 0.42);
    EXPECT_DOUBLE_EQ (window.max_angular, -0.7);  // 減速側 (0 へ向かう) は decel
    EXPECT_DOUBLE_EQ (window.min_angular, -1.1);  // 加速側は accel
}

TEST (DynamicWindow, RegulationIntersectsAndCollapsesToNearestBoundary) {
    tnc::DynamicWindow window{0.4, 0.6, -1.0, 1.0};
    const auto intersected = tnc::applyRegulation (window, 0.5);
    EXPECT_DOUBLE_EQ (intersected.min_linear, 0.4);
    EXPECT_DOUBLE_EQ (intersected.max_linear, 0.5);

    const auto collapsed = tnc::applyRegulation (window, 0.1);
    EXPECT_DOUBLE_EQ (collapsed.min_linear, 0.4);
    EXPECT_DOUBLE_EQ (collapsed.max_linear, 0.4);
}

TEST (DynamicWindow, StraightLinePicksMaxLinearAndZeroAngular) {
    const auto cmd = tnc::selectVelocityOnCurvatureLine ({0.0, 0.5, -1.0, 1.0}, 0.0);
    EXPECT_DOUBLE_EQ (cmd.vx, 0.5);
    EXPECT_DOUBLE_EQ (cmd.wz, 0.0);
}

TEST (DynamicWindow, IntersectingLinePicksFastestPointOnLine) {
    // ω = 2 v が window を横切る: ω_max = 1.0 で v = 0.5 が交点、v_max=0.8 より遅い側が選ばれる
    const auto cmd = tnc::selectVelocityOnCurvatureLine ({0.0, 0.8, -1.0, 1.0}, 2.0);
    EXPECT_DOUBLE_EQ (cmd.vx, 0.5);
    EXPECT_DOUBLE_EQ (cmd.wz, 1.0);
}

TEST (DynamicWindow, NonIntersectingLinePicksClosestCorner) {
    // window は ω ∈ [0.5, 1.0], v ∈ [0, 0.1]; 直線 ω = 1 v は届かないので最近点 (0.1, 0.5)
    const auto cmd = tnc::selectVelocityOnCurvatureLine ({0.0, 0.1, 0.5, 1.0}, 1.0);
    EXPECT_DOUBLE_EQ (cmd.vx, 0.1);
    EXPECT_DOUBLE_EQ (cmd.wz, 0.5);
}

namespace {

tnc::DwppParams testParams () {
    tnc::DwppParams params;
    params.max_linear_velocity      = 0.50;
    params.max_angular_velocity     = 1.50;
    params.max_linear_acceleration  = 0.50;
    params.max_linear_deceleration  = 0.50;
    params.max_angular_acceleration = 3.00;
    params.max_angular_deceleration = 3.00;
    params.control_dt               = 0.10;
    params.min_lookahead_distance   = 0.20;
    params.max_lookahead_distance   = 1.00;
    params.approach_distance        = 0.30;
    return params;
}

tnc::Path2D straightPath (int count, double step) {
    tnc::Path2D path;
    for (int i = 0; i < count; ++i) path.poses.push_back ({step * i, 0.0, 0.0});
    return path;
}

}  // namespace

TEST (Dwpp, EmptyPathReturnsEmptyPath) {
    tnc::DwppController controller;
    tnc::Twist2D        cmd;
    EXPECT_EQ (controller.computeCommand (tnc::Pose2D{}, cmd), tnc::ControllerResult::EmptyPath);
}

TEST (Dwpp, EveryCommandRespectsAccelerationAndVelocityLimits) {
    const auto           params = testParams ();
    tnc::DwppController  controller (params);
    controller.setPlan (straightPath (60, 0.1));

    tnc::Twist2D previous;
    tnc::Pose2D  pose{0.0, 0.05, 0.3};  // 少しオフセット + 向きずれで曲率を出す
    for (int step = 0; step < 30; ++step) {
        tnc::Twist2D cmd;
        ASSERT_EQ (controller.computeCommand (pose, cmd), tnc::ControllerResult::Success);
        EXPECT_LE (cmd.vx, params.max_linear_velocity + 1e-9);
        EXPECT_GE (cmd.vx, 0.0);
        EXPECT_LE (std::fabs (cmd.wz), params.max_angular_velocity + 1e-9);
        EXPECT_LE (cmd.vx - previous.vx, params.max_linear_acceleration * params.control_dt + 1e-9);
        EXPECT_LE (previous.vx - cmd.vx, params.max_linear_deceleration * params.control_dt + 1e-9);
        EXPECT_LE (std::fabs (cmd.wz - previous.wz),
                   std::max (params.max_angular_acceleration, params.max_angular_deceleration) *
                           params.control_dt + 1e-9);
        EXPECT_DOUBLE_EQ (cmd.vy, 0.0);
        previous = cmd;
        // 簡易積分で前進させる
        pose.x += cmd.vx * std::cos (pose.yaw) * params.control_dt;
        pose.y += cmd.vx * std::sin (pose.yaw) * params.control_dt;
        pose.yaw = tnc::normalizeAngle (pose.yaw + cmd.wz * params.control_dt);
    }
    EXPECT_GT (pose.x, 0.5);  // 進んでいる
}

TEST (Dwpp, SharpCurvatureRegulatesLinearVelocity) {
    auto params = testParams ();
    params.min_turning_radius = 1.0;
    tnc::DwppController controller (params);
    EXPECT_DOUBLE_EQ (controller.regulatedLinearVelocity (0.0, 10.0), params.max_linear_velocity);
    EXPECT_NEAR (controller.regulatedLinearVelocity (4.0, 10.0), params.max_linear_velocity * 0.25, 1e-9);
    EXPECT_GE (controller.regulatedLinearVelocity (1000.0, 10.0), params.min_regulated_velocity);
}

TEST (Dwpp, ApproachingGoalRegulatesLinearVelocityDownToFloor) {
    const auto          params = testParams ();
    tnc::DwppController controller (params);
    EXPECT_NEAR (controller.regulatedLinearVelocity (0.0, 0.15), params.max_linear_velocity * 0.5, 1e-9);
    EXPECT_DOUBLE_EQ (controller.regulatedLinearVelocity (0.0, 0.0), params.approach_min_velocity);
}

TEST (Dwpp, ReachesGoalAndReportsIt) {
    auto params                       = testParams ();
    params.goal_checker.xy_tolerance  = 0.10;
    params.goal_checker.yaw_tolerance = 0.20;
    tnc::DwppController controller (params);
    controller.setPlan (straightPath (11, 0.1));

    tnc::Twist2D cmd;
    EXPECT_EQ (controller.computeCommand (tnc::Pose2D{1.0, 0.0, 0.0}, cmd), tnc::ControllerResult::GoalReached);
    EXPECT_DOUBLE_EQ (cmd.vx, 0.0);
    EXPECT_TRUE (controller.isGoalReached (0.0, 0.0));
}

TEST (Dwpp, AtGoalPositionOnlyRotatesTowardGoalYaw) {
    auto params                       = testParams ();
    params.goal_checker.xy_tolerance  = 0.10;
    params.goal_checker.yaw_tolerance = 0.05;
    tnc::DwppController controller (params);
    tnc::Path2D path = straightPath (11, 0.1);
    path.poses.back ().yaw = 1.0;
    controller.setPlan (path);

    tnc::Twist2D cmd;
    EXPECT_EQ (controller.computeCommand (tnc::Pose2D{1.0, 0.0, 0.0}, cmd), tnc::ControllerResult::Success);
    EXPECT_DOUBLE_EQ (cmd.vx, 0.0);
    EXPECT_GT (cmd.wz, 0.0);
    EXPECT_LE (cmd.wz, params.max_angular_acceleration * params.control_dt + 1e-9);
}
