#include "texnitis_nav_core/motion_models/holonomic_motion_model.hpp"
#include <algorithm>
#include <cmath>
namespace texnitis::nav_core {
HolonomicMotionModel::HolonomicMotionModel (HolonomicMotionModelParams p) : params_ (p) {
    constexpr double angles[]{0.0, kPi / 4.0, kPi / 2.0, 3.0 * kPi / 4.0,
                              kPi, -3.0 * kPi / 4.0, -kPi / 2.0, -kPi / 4.0};
    for (double angle : angles) {
        MotionPrimitive primitive;
        primitive.length = p.primitive_length;
        primitive.samples.push_back (
            {p.primitive_length * std::cos (angle),
             p.primitive_length * std::sin (angle), 0.0});
        primitives_.push_back (primitive);
    }
}
bool HolonomicMotionModel::valid () const noexcept {
    return params_.primitive_length > 0.0 && params_.heading_bins > 0 &&
           params_.max_velocity_x > 0.0 && params_.max_velocity_y > 0.0 &&
           params_.max_acceleration_x > 0.0 && params_.max_acceleration_y > 0.0 &&
           params_.max_angular_velocity > 0.0 && params_.max_angular_acceleration > 0.0;
}
double HolonomicMotionModel::transitionTime (const MotionPrimitive &p) const noexcept {
    return trapezoidalTravelTime (
        p.length, std::min (params_.max_velocity_x, params_.max_velocity_y),
        std::min (params_.max_acceleration_x, params_.max_acceleration_y));
}
double HolonomicMotionModel::lowerBoundTime (const Pose2D &a, const Pose2D &b) const noexcept {
    const double tx = trapezoidalTravelTime (b.x - a.x, params_.max_velocity_x, params_.max_acceleration_x);
    const double ty = trapezoidalTravelTime (b.y - a.y, params_.max_velocity_y, params_.max_acceleration_y);
    const double tr = trapezoidalTravelTime (shortestAngularDiff (a.yaw, b.yaw),
                                             params_.max_angular_velocity,
                                             params_.max_angular_acceleration);
    return std::max ({tx, ty, tr});
}
}  // namespace texnitis::nav_core
