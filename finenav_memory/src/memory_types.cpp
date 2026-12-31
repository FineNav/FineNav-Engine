// Copyright (c) 2026.
// IWIN-FINS Lab, Shanghai Jiao Tong University, Shanghai, China.
// All rights reserved.

#include "finenav_memory/memory_types.hpp"

#include <array>
#include <charconv>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <system_error>

namespace finenav::memory {
namespace {

std::int64_t quantize(double value, double resolution) {
    const long double scaled = static_cast<long double>(value) / static_cast<long double>(resolution);
    const long double cell = std::floor(scaled);
    const long double lowest = static_cast<long double>(std::numeric_limits<std::int64_t>::lowest());
    const long double highest = static_cast<long double>(std::numeric_limits<std::int64_t>::max());
    if (cell < lowest || cell > highest) {
        throw std::out_of_range("spatialCellId: quantized coordinate does not fit in int64_t.");
    }
    return static_cast<std::int64_t>(cell);
}

std::string formatResolution(double resolution) {
    std::array<char, 64> buffer{};
    const auto result = std::to_chars(buffer.data(), buffer.data() + buffer.size(), resolution);
    if (result.ec != std::errc{}) {
        throw std::invalid_argument("spatialCellId: could not format resolution.");
    }
    return std::string(buffer.data(), result.ptr);
}

}  // namespace

std::string spatialCellId(std::string_view frame_id, const common::Position3D& position, double resolution) {
    if (frame_id.empty()) {
        throw std::invalid_argument("spatialCellId: frame_id must not be empty.");
    }
    if (!std::isfinite(resolution) || resolution <= 0.0) {
        throw std::invalid_argument("spatialCellId: resolution must be positive and finite.");
    }
    if (!std::isfinite(position.x) || !std::isfinite(position.y) || !std::isfinite(position.z)) {
        throw std::invalid_argument("spatialCellId: position must contain finite coordinates.");
    }

    const std::int64_t ix = quantize(position.x, resolution);
    const std::int64_t iy = quantize(position.y, resolution);
    const std::int64_t iz = quantize(position.z, resolution);

    std::string id = "cell:";
    id += std::to_string(frame_id.size());
    id += ':';
    id += frame_id;
    id += ':';
    id += formatResolution(resolution);
    id += ':';
    id += std::to_string(ix);
    id += ',';
    id += std::to_string(iy);
    id += ',';
    id += std::to_string(iz);
    return id;
}

}  // namespace finenav::memory
