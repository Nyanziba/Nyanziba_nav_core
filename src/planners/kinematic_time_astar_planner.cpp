#include "texnitis_nav_core/planners/kinematic_time_astar_planner.hpp"
#include "texnitis_nav_core/planners/astar_planner.hpp"
#include <cmath>
namespace texnitis::nav_core {
KinematicTimeAStarPlanner::KinematicTimeAStarPlanner (
    KinematicTimeAStarParams p, std::shared_ptr<const MotionModel> model)
    : params_ (p), motion_model_ (std::move (model)),
      preprocessor_ (p.map_preprocessor), terrain_evaluator_ (p.terrain_vehicle) {}

PlanResult KinematicTimeAStarPlanner::planPath (
    const GridMapView &map, const Pose2D &start, const Pose2D &goal, Path2D &path) {
    return planPathWithTerrain (map, {}, start, goal, path);
}
PlanResult KinematicTimeAStarPlanner::planPathWithTerrain (
    const GridMapView &map, const TerrainLayersView &terrain,
    const Pose2D &start, const Pose2D &goal, Path2D &path) {
    Trajectory2D trajectory;
    const auto result =
        planTrajectoryWithTerrain (map, terrain, start, goal, trajectory);
    path.poses.clear ();
    for (const auto &point : trajectory.points) path.poses.push_back (point.pose);
    return result;
}
PlanResult KinematicTimeAStarPlanner::planTrajectory (
    const GridMapView &map, const Pose2D &start, const Pose2D &goal,
    Trajectory2D &trajectory) {
    return planTrajectoryWithTerrain (map, {}, start, goal, trajectory);
}
PlanResult KinematicTimeAStarPlanner::planTrajectoryWithTerrain (
    const GridMapView &map, const TerrainLayersView &terrain,
    const Pose2D &start, const Pose2D &goal, Trajectory2D &trajectory) {
    trajectory.points.clear ();
    last_plan_cost_ = 0.0;
    cancel_flag_.store (false);
    if (!motion_model_ || !motion_model_->valid ()) return PlanResult::NotInitialized;
    const auto preprocessed = preprocessor_.process (map, terrain, processed_storage_);
    if (preprocessed == PreprocessResult::InvalidMap) return PlanResult::InvalidMap;
    if (preprocessed == PreprocessResult::MissingTerrain) return PlanResult::NotInitialized;
    if (preprocessed != PreprocessResult::Success) return PlanResult::InternalError;
    AStarParams astar_params;
    astar_params.occupied_threshold = params_.map_preprocessor.occupied_threshold;
    astar_params.unknown_is_obstacle = params_.map_preprocessor.unknown_is_obstacle;
    astar_params.inflation_radius = params_.map_preprocessor.inflation_radius;
    astar_params.max_iterations = params_.max_iterations;
    astar_params.heuristic_weight = params_.heuristic_weight;
    AStarPlanner astar (astar_params);
    Path2D path;
    const auto plan_result =
        astar.planPath (processed_storage_.view ().occupancy, start, goal, path);
    if (plan_result != PlanResult::Success) return plan_result;
    if (cancel_flag_.load ()) return PlanResult::Cancelled;
    trajectory.points.reserve (path.poses.size ());
    double elapsed = 0.0;
    for (size_t i = 0; i < path.poses.size (); ++i) {
        TrajectoryPoint2D point;
        point.pose = path.poses[i];
        if (i + 1 < path.poses.size ()) {
            const auto &next = path.poses[i + 1];
            const double dx = next.x - point.pose.x;
            const double dy = next.y - point.pose.y;
            const double heading = std::atan2 (dy, dx);
            point.pose.yaw = heading;
            double segment_time =
                motion_model_->lowerBoundTime (point.pose, next);
            int mx = 0, my = 0;
            const auto processed = processed_storage_.view ();
            if (processed.occupancy.worldToMap (point.pose.x, point.pose.y, mx, my) &&
                processed.gradient_x && processed.gradient_y) {
                const size_t index = static_cast<size_t> (my) * map.width + mx;
                const double gx = processed.gradient_x[index];
                const double gy = processed.gradient_y[index];
                if (std::isfinite (gx) && std::isfinite (gy)) {
                    const auto estimate = terrain_evaluator_.evaluate (
                        segment_time, {heading, point.pose.yaw, gx, gy});
                    if (!estimate.traversable) {
                        trajectory.points.clear ();
                        return PlanResult::NoPathFound;
                    }
                    segment_time = estimate.travel_time;
                }
            }
            if (!std::isfinite (segment_time) || segment_time <= 0.0)
                return PlanResult::InternalError;
            point.velocity.vx = dx / segment_time;
            point.velocity.vy = dy / segment_time;
            point.time_from_start = elapsed;
            trajectory.points.push_back (point);
            elapsed += segment_time;
            last_plan_cost_ += segment_time;
        } else {
            point.pose = goal;
            point.time_from_start = elapsed;
            trajectory.points.push_back (point);
        }
    }
    return trajectory.points.size () >= 2 ? PlanResult::Success
                                          : PlanResult::InternalError;
}
}  // namespace texnitis::nav_core
