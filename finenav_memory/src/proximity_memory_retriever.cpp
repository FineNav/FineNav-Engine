// Copyright (c) 2026.
// IWIN-FINS Lab, Shanghai Jiao Tong University, Shanghai, China.
// All rights reserved.

#include "finenav_memory/proximity_memory_retriever.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "memory_internal.hpp"

namespace finenav::memory {

ProximityMemoryRetriever::ProximityMemoryRetriever(ProximityMemoryRetrieverOptions options) : options_(options) {
    if (!std::isfinite(options_.distance_weight) || options_.distance_weight < 0.0) {
        throw std::invalid_argument("ProximityMemoryRetriever::distance_weight must be finite and non-negative.");
    }
}

std::vector<MemoryMatch> ProximityMemoryRetriever::retrieve(const MemoryRetrievalRequest& request,
                                                            std::span<const LocationMemory> candidates) const {
    detail::validateRetrievalRequest(request);

    std::vector<MemoryMatch> matches;
    matches.reserve(candidates.size());
    for (const LocationMemory& memory : candidates) {
        if (!request.frame_id.empty() && memory.frame_id != request.frame_id) {
            continue;
        }
        if (!request.labels.empty() &&
            std::find(request.labels.begin(), request.labels.end(), memory.label.name) == request.labels.end()) {
            continue;
        }
        if (request.min_confidence.has_value() && memory.label.confidence < *request.min_confidence) {
            continue;
        }

        const double distance = detail::distanceBetween(request.around, memory.position, request.distance_space);
        if (request.max_distance.has_value() && distance > *request.max_distance) {
            continue;
        }
        const double score = memory.label.confidence / (1.0 + options_.distance_weight * distance);
        matches.push_back({memory, score, distance});
    }

    std::sort(matches.begin(), matches.end(), [](const MemoryMatch& a, const MemoryMatch& b) {
        if (a.score != b.score) {
            return a.score > b.score;
        }
        if (a.distance != b.distance) {
            return a.distance < b.distance;
        }
        if (a.memory.observed_at_ns != b.memory.observed_at_ns) {
            return a.memory.observed_at_ns > b.memory.observed_at_ns;
        }
        return a.memory.id < b.memory.id;
    });

    if (request.max_results > 0 && matches.size() > request.max_results) {
        matches.resize(request.max_results);
    }
    return matches;
}

}  // namespace finenav::memory
