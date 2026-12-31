// Copyright (c) 2026.
// IWIN-FINS Lab, Shanghai Jiao Tong University, Shanghai, China.
// All rights reserved.

#pragma once

#include <cstddef>
#include <memory>
#include <mutex>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "finenav_memory/i_memory_labeler.hpp"
#include "finenav_memory/i_memory_retriever.hpp"
#include "finenav_memory/i_memory_store.hpp"

namespace finenav::memory {

/**
 * @brief Coordinating facade over storage, semantic inference, and retrieval.
 *
 * The core of the memory system is storage and retrieval; labeling and ranking
 * are optional plug-ins around that core. A planner can hold a shared pointer
 * to a SemanticMemory and use the const query()/retrieve() methods, while an
 * exploration frontend records explicit labels or calls observe() to delegate
 * labeling to an IMemoryLabeler.
 *
 * The facade accepts an injected IMemoryRetriever; if omitted, it installs
 * ProximityMemoryRetriever so storage and retrieval work out of the box.
 * Calls to IMemoryLabeler::infer() are serialized; store and retriever
 * implementations must meet the concurrency requirements of their interfaces.
 */
class SemanticMemory {
  public:
    explicit SemanticMemory(std::shared_ptr<IMemoryStore> store, std::shared_ptr<IMemoryLabeler> labeler = nullptr,
                            std::shared_ptr<IMemoryRetriever> retriever = nullptr);

    /// Store or replace an already-classified location.
    UpsertResult upsert(const LocationMemory& memory);

    /// Atomically store or replace a batch of already-classified locations.
    void upsertMany(std::span<const LocationMemory> memories);

    bool remove(std::string_view id);
    std::optional<LocationMemory> get(std::string_view id) const;

    /// Apply storage-level filters and deterministic ordering.
    std::vector<LocationMemory> query(const MemoryQuery& query) const;

    /**
     * @brief Rank nearby, relevant memories for a memory-guided planner.
     *
     * The store narrows candidates by the request filters, then the configured
     * IMemoryRetriever scores and ranks them.
     */
    std::vector<MemoryMatch> retrieve(const MemoryRetrievalRequest& request) const;

    /**
     * @brief Let the configured AI backend label one explored observation.
     *
     * If location_id is empty, a stable spatial cell id is derived from the
     * observation. A missing timestamp is filled with the current system time.
     * Returns nullopt when the labeler abstains, and throws std::logic_error if
     * no labeler is configured.
     */
    std::optional<LocationMemory> observe(const ExplorationObservation& observation, std::string location_id = {});

    std::vector<LocationMemory> snapshot() const;
    std::size_t size() const;
    void clear();
    void flush();

    const std::shared_ptr<IMemoryStore>& store() const noexcept { return store_; }

    const std::shared_ptr<IMemoryLabeler>& labeler() const noexcept { return labeler_; }

    const std::shared_ptr<IMemoryRetriever>& retriever() const noexcept { return retriever_; }

    bool hasLabeler() const noexcept { return labeler_ != nullptr; }

  private:
    std::shared_ptr<IMemoryStore> store_;
    std::shared_ptr<IMemoryLabeler> labeler_;
    std::shared_ptr<IMemoryRetriever> retriever_;
    mutable std::mutex labeler_mutex_;
};

}  // namespace finenav::memory
