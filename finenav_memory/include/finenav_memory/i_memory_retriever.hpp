// Copyright (c) 2026.
// IWIN-FINS Lab, Shanghai Jiao Tong University, Shanghai, China.
// All rights reserved.

#pragma once

#include <cstddef>
#include <optional>
#include <span>
#include <string>
#include <vector>

#include "finenav_common/geometry_types.hpp"
#include "finenav_memory/memory_types.hpp"

namespace finenav::memory {

/**
 * @brief Planning-oriented memory retrieval request.
 *
 * `around` is the world position the planner is reasoning about (current pose,
 * goal, or a sampled candidate). If `labels` is non-empty, only records with
 * one of those labels are eligible. `max_results == 0` means no limit.
 */
struct MemoryRetrievalRequest {
    common::Position3D around;
    std::string frame_id;
    std::vector<std::string> labels;
    std::optional<double> max_distance;
    DistanceSpace distance_space{DistanceSpace::planar};
    std::optional<double> min_confidence;
    std::size_t max_results{10};
};

/**
 * @brief Pluggable memory-ranking backend used by memory-guided planners.
 *
 * SemanticMemory narrows the store according to the request before calling
 * retrieve(). A backend receives only eligible candidates and is responsible
 * for scoring/ranking them and respecting max_results.
 *
 * Implementations must be safe for concurrent const calls when shared by
 * multiple planners.
 */
class IMemoryRetriever {
  public:
    virtual ~IMemoryRetriever() = default;

    virtual std::vector<MemoryMatch> retrieve(const MemoryRetrievalRequest& request,
                                              std::span<const LocationMemory> candidates) const = 0;
};

}  // namespace finenav::memory
