// Copyright (c) 2026.
// IWIN-FINS Lab, Shanghai Jiao Tong University, Shanghai, China.
// All rights reserved.

#pragma once

#include <cstddef>
#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "finenav_common/geometry_types.hpp"

namespace finenav::memory {

/// Unix-epoch nanoseconds. Zero means that the observation was not timestamped.
using TimestampNs = std::int64_t;

/**
 * @brief A semantic annotation assigned by an exploration or perception backend.
 *
 * Confidence is normalized to [0, 1]. Attributes are deliberately simple
 * string key/value pairs so memory records remain portable across storage
 * backends and model implementations.
 */
struct SemanticLabel {
    std::string name;
    double confidence{1.0};
    std::map<std::string, std::string> attributes;
};

/**
 * @brief One persistently stored semantic annotation for an explored location.
 *
 * `id` is caller-defined and is the upsert key. Use spatialCellId() to map a
 * position to a stable cell-sized key, or use an application/topological key
 * when the algorithm owns its own spatial discretization.
 */
struct LocationMemory {
    std::string id;
    common::Position3D position;
    std::string frame_id{"map"};
    SemanticLabel label;
    TimestampNs observed_at_ns{0};
    std::string source;
    std::map<std::string, std::string> metadata;
};

enum class UpsertResult {
    inserted,
    updated,
};

enum class DistanceSpace {
    planar,   ///< Ignore z (usual for ground-robot planning).
    spatial,  ///< Full 3D Euclidean distance.
};

enum class MemoryOrder {
    nearest,
    most_recent,
    highest_confidence,
    id,
};

/**
 * @brief Storage-level filter and deterministic ordering request.
 *
 * Empty `frame_id` accepts every frame. An empty `labels` vector accepts every
 * label. `limit == 0` means no limit. When `order == nearest` and `near` is
 * absent, records are ordered by recency and then by id.
 */
struct MemoryQuery {
    std::string frame_id;
    std::vector<std::string> labels;
    std::optional<common::Region3D> region;
    std::optional<common::Position3D> near;
    std::optional<double> max_distance;
    DistanceSpace distance_space{DistanceSpace::planar};
    std::optional<double> min_confidence;
    MemoryOrder order{MemoryOrder::nearest};
    std::size_t limit{0};
};

/**
 * @brief A retrieved memory and the planner-facing ranking metadata.
 *
 * `score` is higher-is-better; its scale is defined by the retriever backend.
 * `distance` is populated when retrieval is anchored at a position.
 */
struct MemoryMatch {
    LocationMemory memory;
    double score{0.0};
    std::optional<double> distance;
};

/**
 * @brief Raw input handed to an AI/semantic labeling backend.
 *
 * `features` is an opaque numeric descriptor (for example an image or LiDAR
 * embedding). `context` carries backend-specific scalar inputs.
 */
struct ExplorationObservation {
    common::Position3D position;
    std::string frame_id{"map"};
    TimestampNs observed_at_ns{0};
    std::vector<double> features;
    std::map<std::string, std::string> context;
    std::string source;
};

/**
 * @brief Derive a stable memory id from a position quantized into a cell.
 *
 * Different frames, resolutions, or quantized cells always produce different
 * ids. The frame is length-prefixed, so arbitrary frame names cannot collide
 * with the numeric parts of the id.
 *
 * @throws std::invalid_argument if frame is empty, resolution is not a
 *         positive finite number, or position contains a non-finite value.
 * @throws std::out_of_range if a quantized cell does not fit in int64_t.
 */
std::string spatialCellId(std::string_view frame_id, const common::Position3D& position, double resolution);

}  // namespace finenav::memory
