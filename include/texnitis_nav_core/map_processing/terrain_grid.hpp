#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>

namespace texnitis::nav_core {
struct FloatGridView {
    const float *data{nullptr};
    int width{0};
    int height{0};
    double resolution{0.05};
    double origin_x{0.0};
    double origin_y{0.0};
    const uint8_t *valid_mask{nullptr};
    uint8_t required_valid_bits{0};
    [[nodiscard]] bool valid () const noexcept {
        return data && width > 0 && height > 0 && resolution > 0.0;
    }
    [[nodiscard]] bool inBounds (int x, int y) const noexcept {
        return x >= 0 && y >= 0 && x < width && y < height;
    }
    [[nodiscard]] float at (int x, int y) const noexcept {
        if (!valid () || !inBounds (x, y)) return NAN;
        const size_t i = static_cast<size_t> (y) * width + x;
        if (valid_mask && required_valid_bits &&
            (valid_mask[i] & required_valid_bits) != required_valid_bits) return NAN;
        return data[i];
    }
};
using ElevationGridView = FloatGridView;
struct SlopeGridView {
    FloatGridView gradient_x;
    FloatGridView gradient_y;
    [[nodiscard]] bool valid () const noexcept {
        return gradient_x.valid () && gradient_y.valid () &&
               gradient_x.width == gradient_y.width &&
               gradient_x.height == gradient_y.height &&
               gradient_x.resolution == gradient_y.resolution &&
               gradient_x.origin_x == gradient_y.origin_x &&
               gradient_x.origin_y == gradient_y.origin_y;
    }
};
struct TerrainLayersView {
    std::optional<ElevationGridView> elevation;
    std::optional<SlopeGridView> slope;
};
enum class MissingTerrainPolicy { Allow2DOnly, RequireElevation, RequireSlope, RequireAll };
}  // namespace texnitis::nav_core
