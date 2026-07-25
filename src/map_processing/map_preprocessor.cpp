#include "texnitis_nav_core/map_processing/map_preprocessor.hpp"
#include <algorithm>
#include <cmath>
namespace texnitis::nav_core {
ProcessedPlanningMap ProcessedPlanningMapStorage::view () const noexcept {
    return {geometry_,
            traversal_cost_.empty () ? nullptr : traversal_cost_.data (),
            elevation_m_.empty () ? nullptr : elevation_m_.data (),
            gradient_x_.empty () ? nullptr : gradient_x_.data (),
            gradient_y_.empty () ? nullptr : gradient_y_.data ()};
}
PreprocessResult MapPreprocessor::process (
    const GridMapView &map, const TerrainLayersView &terrain,
    ProcessedPlanningMapStorage &out) const {
    if (!map.data || map.width <= 0 || map.height <= 0 || map.resolution <= 0.0)
        return PreprocessResult::InvalidMap;
    if (params_.occupied_threshold < 0 || params_.occupied_threshold > 100 ||
        params_.inflation_radius < 0.0 || params_.slope_cost_scale < 0.0)
        return PreprocessResult::InvalidParameter;
    const bool elevation_valid = terrain.elevation && terrain.elevation->valid ();
    const bool slope_valid = terrain.slope && terrain.slope->valid ();
    const auto policy = params_.missing_terrain_policy;
    if ((policy == MissingTerrainPolicy::RequireElevation && !elevation_valid) ||
        (policy == MissingTerrainPolicy::RequireSlope && !slope_valid) ||
        (policy == MissingTerrainPolicy::RequireAll &&
         (!elevation_valid || !slope_valid)))
        return PreprocessResult::MissingTerrain;
    const size_t count = static_cast<size_t> (map.width) * map.height;
    out.occupancy_.assign (map.data, map.data + count);
    out.traversal_cost_.assign (count, 0.0F);
    out.elevation_m_.clear ();
    out.gradient_x_.clear ();
    out.gradient_y_.clear ();
    if (elevation_valid) {
        out.elevation_m_.resize (count, NAN);
        for (int y = 0; y < map.height; ++y)
            for (int x = 0; x < map.width; ++x)
                out.elevation_m_[static_cast<size_t> (y) * map.width + x] =
                    terrain.elevation->at (x, y);
    }
    if (slope_valid) {
        out.gradient_x_.resize (count, NAN);
        out.gradient_y_.resize (count, NAN);
        for (int y = 0; y < map.height; ++y) {
            for (int x = 0; x < map.width; ++x) {
                const size_t i = static_cast<size_t> (y) * map.width + x;
                const float gx = terrain.slope->gradient_x.at (x, y);
                const float gy = terrain.slope->gradient_y.at (x, y);
                out.gradient_x_[i] = gx;
                out.gradient_y_[i] = gy;
                if (std::isfinite (gx) && std::isfinite (gy)) {
                    const double slope = std::atan (std::hypot (gx, gy));
                    out.traversal_cost_[i] =
                        static_cast<float> (slope * params_.slope_cost_scale);
                    if (params_.max_slope > 0.0 && slope > params_.max_slope)
                        out.occupancy_[i] = 100;
                }
            }
        }
    }
    out.geometry_ = map;
    out.geometry_.data = out.occupancy_.data ();
    return PreprocessResult::Success;
}
}  // namespace texnitis::nav_core
