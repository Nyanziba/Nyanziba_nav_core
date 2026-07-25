#include "texnitis_nav_core/motion_models/motion_model.hpp"
#include <algorithm>
#include <cmath>
namespace texnitis::nav_core {
double trapezoidalTravelTime (double d, double vmax, double accel) noexcept {
    d = std::abs (d);
    if (d == 0.0) return 0.0;
    if (vmax <= 0.0 || accel <= 0.0) return INFINITY;
    const double ramp_distance = vmax * vmax / accel;
    if (d <= ramp_distance) return 2.0 * std::sqrt (d / accel);
    return 2.0 * vmax / accel + (d - ramp_distance) / vmax;
}
}  // namespace texnitis::nav_core
