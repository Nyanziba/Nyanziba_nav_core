#include "texnitis_nav_core/motion_models/differential_drive_motion_model.hpp"
#include <algorithm>
#include <cmath>
namespace texnitis::nav_core {
DifferentialDriveMotionModel::DifferentialDriveMotionModel (
    DifferentialDriveMotionModelParams p) : params_ (p) {
    for (double curvature : {0.0, 1.0 / p.minimum_turning_radius,
                             -1.0 / p.minimum_turning_radius}) {
        MotionPrimitive primitive;
        primitive.length = p.primitive_length;
        primitive.delta_yaw = curvature * p.primitive_length;
        primitive.samples.push_back (
            {p.primitive_length, 0.0, primitive.delta_yaw});
        primitives_.push_back (primitive);
    }
    if (p.allow_in_place_rotation) {
        MotionPrimitive primitive;
        primitive.in_place = true;
        primitive.delta_yaw = 2.0 * kPi / std::max (1, p.heading_bins);
        primitive.samples.push_back ({0.0, 0.0, primitive.delta_yaw});
        primitives_.push_back (primitive);
    }
}
bool DifferentialDriveMotionModel::valid () const noexcept {
    return params_.primitive_length > 0.0 && params_.heading_bins > 0 &&
           params_.max_linear_velocity > 0.0 && params_.max_linear_acceleration > 0.0 &&
           params_.max_angular_velocity > 0.0 && params_.max_angular_acceleration > 0.0 &&
           params_.minimum_turning_radius > 0.0;
}
double DifferentialDriveMotionModel::transitionTime (const MotionPrimitive &p) const noexcept {
    const double translation = trapezoidalTravelTime (
        p.length, params_.max_linear_velocity, params_.max_linear_acceleration);
    const double rotation = trapezoidalTravelTime (
        p.delta_yaw, params_.max_angular_velocity, params_.max_angular_acceleration);
    return std::max (translation, rotation);
}
double DifferentialDriveMotionModel::lowerBoundTime (const Pose2D &a, const Pose2D &b) const noexcept {
    return std::max (
        trapezoidalTravelTime (distanceXY (a, b), params_.max_linear_velocity,
                               params_.max_linear_acceleration),
        trapezoidalTravelTime (shortestAngularDiff (a.yaw, b.yaw),
                               params_.max_angular_velocity,
                               params_.max_angular_acceleration));
}
}  // namespace texnitis::nav_core
