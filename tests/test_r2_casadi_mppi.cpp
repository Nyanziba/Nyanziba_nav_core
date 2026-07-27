#include <gtest/gtest.h>

#include "texnitis_nav_core/mppi/casadi_mppi_controller.hpp"

namespace nm = texnitis::nav_core::mppi;
namespace nc = texnitis::nav_core;

TEST(R2CasadiMppi, EmptyPlanReturnsEmptyPath) {
    nm::CasadiMppiParams params;
    params.horizon = 4;
    params.num_samples = 8;
    nm::CasadiMppiController controller(params);
    nc::Twist2D command;
    EXPECT_EQ(controller.computeCommand({}, {}, command),
              nc::ControllerResult::EmptyPath);
}

TEST(R2CasadiMppi, ProducesFiniteCommandTowardGoal) {
    nm::CasadiMppiParams params;
    params.horizon = 8;
    params.num_samples = 32;
    params.seed = 7;
    nm::CasadiMppiController controller(params);
    nc::Path2D path;
    for (int index = 0; index <= 10; ++index) {
        path.poses.push_back({0.1 * index, 0.0, 0.0});
    }
    controller.setPlan(path);
    nc::Twist2D command;
    EXPECT_EQ(controller.computeCommand({}, {}, command),
              nc::ControllerResult::Success);
    EXPECT_TRUE(std::isfinite(command.vx));
    EXPECT_TRUE(std::isfinite(command.vy));
    EXPECT_TRUE(std::isfinite(command.wz));
    EXPECT_GT(command.vx, -0.2);
}

TEST(R2CasadiMppi, RecognizesGoalPose) {
    nm::CasadiMppiParams params;
    params.horizon = 4;
    params.num_samples = 8;
    nm::CasadiMppiController controller(params);
    nc::Path2D path;
    path.poses.push_back({0.0, 0.0, 0.0});
    controller.setPlan(path);
    nc::Twist2D command;
    EXPECT_EQ(controller.computeCommand({}, {}, command),
              nc::ControllerResult::GoalReached);
    EXPECT_TRUE(controller.isGoalReached());
}
