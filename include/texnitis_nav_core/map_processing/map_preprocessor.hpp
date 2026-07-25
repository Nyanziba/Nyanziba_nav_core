#pragma once
#include "texnitis_nav_core/grid_map_view.hpp"
#include "texnitis_nav_core/map_processing/terrain_grid.hpp"
#include <vector>
namespace texnitis::nav_core {
enum class PreprocessResult { Success, InvalidMap, MissingTerrain, InvalidParameter };
struct MapPreprocessorParams {
    int occupied_threshold{65};
    bool unknown_is_obstacle{true};
    double inflation_radius{0.30};
    double max_step_height{0.05};
    double max_slope{0.35};
    double slope_cost_scale{1.0};
    MissingTerrainPolicy missing_terrain_policy{MissingTerrainPolicy::Allow2DOnly};
};
struct ProcessedPlanningMap {
    GridMapView occupancy;
    const float *traversal_cost{nullptr};
    const float *elevation_m{nullptr};
    const float *gradient_x{nullptr};
    const float *gradient_y{nullptr};
};
class ProcessedPlanningMapStorage {
  public:
    [[nodiscard]] ProcessedPlanningMap view () const noexcept;
  private:
    friend class MapPreprocessor;
    GridMapView geometry_{};
    std::vector<int8_t> occupancy_;
    std::vector<float> traversal_cost_, elevation_m_, gradient_x_, gradient_y_;
};
class MapPreprocessor {
  public:
    explicit MapPreprocessor (MapPreprocessorParams params = {}) : params_ (params) {}
    [[nodiscard]] PreprocessResult process (
        const GridMapView &, const TerrainLayersView &, ProcessedPlanningMapStorage &) const;
  private:
    MapPreprocessorParams params_;
};
}  // namespace texnitis::nav_core
