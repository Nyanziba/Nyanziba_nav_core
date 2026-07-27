#include <gtest/gtest.h>

#include "texnitis_nav_core/map_processing/map_preprocessor.hpp"
#include "texnitis_nav_core/motion_models/holonomic_motion_model.hpp"
#include "texnitis_nav_core/planners/kinematic_time_astar_planner.hpp"

#include <memory>
#include <vector>

namespace {
using namespace texnitis::nav_core;

struct OpenMap {
    std::vector<int8_t> cells = std::vector<int8_t> (400, 0);
    GridMapView view{cells.data (), 20, 20, 0.1, 0.0, 0.0};
};

TEST (KinematicTimeAStar, PlansPlain2DMapWithStrictlyIncreasingTime) {
    OpenMap map;
    KinematicTimeAStarPlanner planner (
        KinematicTimeAStarParams{}, std::make_shared<HolonomicMotionModel> ());
    Trajectory2D trajectory;

    const auto result = planner.planTrajectory (
        map.view, Pose2D{0.15, 0.15, 0.0}, Pose2D{1.15, 0.15, 0.0}, trajectory);

    ASSERT_EQ (result, PlanResult::Success);
    ASSERT_GE (trajectory.points.size (), 2U);
    for (size_t i = 1; i < trajectory.points.size (); ++i) {
        EXPECT_GT (trajectory.points[i].time_from_start,
                   trajectory.points[i - 1].time_from_start);
    }
    EXPECT_DOUBLE_EQ (trajectory.points.back ().velocity.vx, 0.0);
    EXPECT_DOUBLE_EQ (trajectory.points.back ().velocity.vy, 0.0);
    EXPECT_DOUBLE_EQ (trajectory.points.back ().velocity.wz, 0.0);
}

TEST (KinematicTimeAStar, RejectsMissingRequiredSlopeLayer) {
    OpenMap map;
    KinematicTimeAStarParams params;
    params.map_preprocessor.missing_terrain_policy = MissingTerrainPolicy::RequireSlope;
    KinematicTimeAStarPlanner planner (
        params, std::make_shared<HolonomicMotionModel> ());
    Trajectory2D trajectory;

    EXPECT_EQ (
        planner.planTrajectory (map.view, Pose2D{0.15, 0.15, 0.0},
                                Pose2D{1.15, 0.15, 0.0}, trajectory),
        PlanResult::NotInitialized);
    EXPECT_TRUE (trajectory.points.empty ());
}

TEST (KinematicTimeAStar, RejectsInvalidMotionModelParameters) {
    OpenMap map;
    HolonomicMotionModelParams model_params;
    model_params.max_velocity_x = 0.0;
    KinematicTimeAStarPlanner planner (
        KinematicTimeAStarParams{},
        std::make_shared<HolonomicMotionModel> (model_params));
    Trajectory2D trajectory;

    EXPECT_EQ (
        planner.planTrajectory (map.view, Pose2D{0.15, 0.15, 0.0},
                                Pose2D{1.15, 0.15, 0.0}, trajectory),
        PlanResult::NotInitialized);
}

}  // namespace
