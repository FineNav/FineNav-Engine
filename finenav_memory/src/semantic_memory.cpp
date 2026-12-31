// Copyright (c) 2026.
// IWIN-FINS Lab, Shanghai Jiao Tong University, Shanghai, China.
// All rights reserved.

#include "finenav_memory/semantic_memory.hpp"

#include <chrono>
#include <stdexcept>
#include <utility>

#include "finenav_memory/proximity_memory_retriever.hpp"
#include "memory_internal.hpp"

namespace finenav::memory {
namespace {

TimestampNs systemTimestampNs() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::system_clock::now().time_since_epoch())
        .count();
}

}  // namespace

SemanticMemory::SemanticMemory(std::shared_ptr<IMemoryStore> store, std::shared_ptr<IMemoryLabeler> labeler,
                               std::shared_ptr<IMemoryRetriever> retriever)
    : store_(std::move(store)), labeler_(std::move(labeler)), retriever_(std::move(retriever)) {
    if (!store_) {
        throw std::invalid_argument("SemanticMemory requires a non-null IMemoryStore.");
    }
    if (!retriever_) {
        retriever_ = std::make_shared<ProximityMemoryRetriever>();
    }
}

UpsertResult SemanticMemory::upsert(const LocationMemory& memory) {
    return store_->upsert(memory);
}

void SemanticMemory::upsertMany(std::span<const LocationMemory> memories) {
    store_->upsertMany(memories);
}

bool SemanticMemory::remove(std::string_view id) {
    return store_->remove(id);
}

std::optional<LocationMemory> SemanticMemory::get(std::string_view id) const {
    return store_->get(id);
}

std::vector<LocationMemory> SemanticMemory::query(const MemoryQuery& query) const {
    detail::validateQuery(query);
    return store_->query(query);
}

std::vector<MemoryMatch> SemanticMemory::retrieve(const MemoryRetrievalRequest& request) const {
    detail::validateRetrievalRequest(request);

    MemoryQuery candidate_query;
    candidate_query.frame_id = request.frame_id;
    candidate_query.labels = request.labels;
    candidate_query.near = request.around;
    candidate_query.max_distance = request.max_distance;
    candidate_query.distance_space = request.distance_space;
    candidate_query.min_confidence = request.min_confidence;
    candidate_query.order = MemoryOrder::nearest;
    candidate_query.limit = 0;

    const std::vector<LocationMemory> candidates = store_->query(candidate_query);
    std::vector<MemoryMatch> matches = retriever_->retrieve(request, candidates);
    if (request.max_results > 0 && matches.size() > request.max_results) {
        matches.resize(request.max_results);
    }
    return matches;
}

std::optional<LocationMemory> SemanticMemory::observe(const ExplorationObservation& observation,
                                                      std::string location_id) {
    detail::validateObservation(observation);
    if (!labeler_) {
        throw std::logic_error("SemanticMemory::observe requires an IMemoryLabeler backend.");
    }

    std::optional<SemanticLabel> label;
    {
        std::lock_guard lock(labeler_mutex_);
        label = labeler_->infer(observation);
    }
    if (!label.has_value()) {
        return std::nullopt;
    }
    if (location_id.empty()) {
        location_id = spatialCellId(observation.frame_id, observation.position, 0.05);
    }

    LocationMemory memory;
    memory.id = std::move(location_id);
    memory.position = observation.position;
    memory.frame_id = observation.frame_id;
    memory.label = std::move(*label);
    memory.observed_at_ns = observation.observed_at_ns == 0 ? systemTimestampNs() : observation.observed_at_ns;
    memory.source = observation.source;
    memory.metadata = observation.context;

    store_->upsert(memory);
    return memory;
}

std::vector<LocationMemory> SemanticMemory::snapshot() const {
    return store_->snapshot();
}

std::size_t SemanticMemory::size() const {
    return store_->size();
}

void SemanticMemory::clear() {
    store_->clear();
}

void SemanticMemory::flush() {
    store_->flush();
}

}  // namespace finenav::memory
