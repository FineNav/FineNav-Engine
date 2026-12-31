// Copyright (c) 2026.
// IWIN-FINS Lab, Shanghai Jiao Tong University, Shanghai, China.
// All rights reserved.

#pragma once

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

#include "finenav_memory/i_memory_retriever.hpp"
#include "finenav_memory/memory_types.hpp"

namespace finenav::memory::detail {

inline bool isFinite(const common::Position3D& position) {
    return std::isfinite(position.x) && std::isfinite(position.y) && std::isfinite(position.z);
}

inline bool regionIsValid(const common::Region3D& region) {
    return isFinite(region.min) && isFinite(region.max) && region.min.x <= region.max.x &&
           region.min.y <= region.max.y && region.min.z <= region.max.z;
}

inline void validateLabel(const SemanticLabel& label) {
    if (label.name.empty()) {
        throw std::invalid_argument("SemanticLabel::name must not be empty.");
    }
    if (!std::isfinite(label.confidence) || label.confidence < 0.0 || label.confidence > 1.0) {
        throw std::invalid_argument("SemanticLabel::confidence must be finite and in [0, 1].");
    }
}

inline void validateMemory(const LocationMemory& memory) {
    if (memory.id.empty()) {
        throw std::invalid_argument("LocationMemory::id must not be empty.");
    }
    if (memory.frame_id.empty()) {
        throw std::invalid_argument("LocationMemory::frame_id must not be empty.");
    }
    if (!isFinite(memory.position)) {
        throw std::invalid_argument("LocationMemory::position must contain finite coordinates.");
    }
    validateLabel(memory.label);
    if (memory.observed_at_ns < 0) {
        throw std::invalid_argument("LocationMemory::observed_at_ns must not be negative.");
    }
}

inline void validateLabels(const std::vector<std::string>& labels, std::string_view field_name) {
    if (std::any_of(labels.begin(), labels.end(), [](const std::string& label) { return label.empty(); })) {
        throw std::invalid_argument(std::string(field_name) + " must not contain an empty label.");
    }
}

inline void validateDistanceAndConfidence(const std::optional<double>& max_distance,
                                          const std::optional<double>& min_confidence) {
    if (max_distance.has_value() && (!std::isfinite(*max_distance) || *max_distance < 0.0)) {
        throw std::invalid_argument("max_distance must be finite and non-negative.");
    }
    if (min_confidence.has_value() &&
        (!std::isfinite(*min_confidence) || *min_confidence < 0.0 || *min_confidence > 1.0)) {
        throw std::invalid_argument("min_confidence must be finite and in [0, 1].");
    }
}

inline void validateQuery(const MemoryQuery& query) {
    validateLabels(query.labels, "MemoryQuery::labels");
    validateDistanceAndConfidence(query.max_distance, query.min_confidence);
    if (query.region.has_value() && !regionIsValid(*query.region)) {
        throw std::invalid_argument("MemoryQuery::region must have finite, ordered bounds.");
    }
    if (query.near.has_value() && !isFinite(*query.near)) {
        throw std::invalid_argument("MemoryQuery::near must contain finite coordinates.");
    }
    if (query.max_distance.has_value() && !query.near.has_value()) {
        throw std::invalid_argument("MemoryQuery::max_distance requires MemoryQuery::near.");
    }
}

inline void validateRetrievalRequest(const MemoryRetrievalRequest& request) {
    if (!isFinite(request.around)) {
        throw std::invalid_argument("MemoryRetrievalRequest::around must contain finite coordinates.");
    }
    validateLabels(request.labels, "MemoryRetrievalRequest::labels");
    validateDistanceAndConfidence(request.max_distance, request.min_confidence);
}

inline void validateObservation(const ExplorationObservation& observation) {
    if (observation.frame_id.empty()) {
        throw std::invalid_argument("ExplorationObservation::frame_id must not be empty.");
    }
    if (!isFinite(observation.position)) {
        throw std::invalid_argument("ExplorationObservation::position must contain finite coordinates.");
    }
    if (observation.observed_at_ns < 0) {
        throw std::invalid_argument("ExplorationObservation::observed_at_ns must not be negative.");
    }
}

inline double distanceBetween(const common::Position3D& a, const common::Position3D& b, DistanceSpace space) {
    const double dx = a.x - b.x;
    const double dy = a.y - b.y;
    const double dz = space == DistanceSpace::spatial ? a.z - b.z : 0.0;
    return std::sqrt(dx * dx + dy * dy + dz * dz);
}

}  // namespace finenav::memory::detail
