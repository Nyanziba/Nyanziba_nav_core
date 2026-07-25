#include "texnitis_nav_core/terrain/terrain_traversal_evaluator.hpp"
#include <algorithm>
#include <cmath>
namespace texnitis::nav_core {
TerrainTraversalEstimate TerrainTraversalEvaluator::evaluate (
    double flat_time, const TerrainTraversalContext &c) const noexcept {
    TerrainTraversalEstimate result;
    const double ct = std::cos (c.travel_heading);
    const double st = std::sin (c.travel_heading);
    result.longitudinal_grade = c.gradient_x * ct + c.gradient_y * st;
    const double cb = std::cos (c.body_yaw);
    const double sb = std::sin (c.body_yaw);
    result.lateral_grade = -c.gradient_x * sb + c.gradient_y * cb;
    if (std::abs (result.longitudinal_grade) >
        params_.maximum_longitudinal_grade) result.traversable = false;
    const double rollover_limit =
        params_.track_width * 0.5 / std::max (params_.center_of_gravity_height, 1e-9) *
        params_.rollover_safety_factor;
    result.rollover_margin = rollover_limit - std::abs (result.lateral_grade);
    if (result.rollover_margin < 0.0) result.traversable = false;
    const double penalty = result.longitudinal_grade >= 0.0
        ? params_.uphill_speed_scale_per_grade * result.longitudinal_grade
        : params_.downhill_speed_scale_per_grade * std::abs (result.longitudinal_grade);
    result.speed_scale = std::clamp (1.0 - penalty,
                                     params_.minimum_speed_scale, 1.0);
    result.travel_time = flat_time / result.speed_scale;
    return result;
}
}  // namespace texnitis::nav_core
