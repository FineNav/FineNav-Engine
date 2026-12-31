// Copyright (c) 2026.
// IWIN-FINS Lab, Shanghai Jiao Tong University, Shanghai, China.
// All rights reserved.

#pragma once

#include <cstddef>
#include <optional>
#include <span>
#include <string_view>
#include <vector>

#include "finenav_memory/memory_types.hpp"

namespace finenav::memory {

/**
 * @brief Storage contract for explored-location semantic memories.
 *
 * Implementations are injected into SemanticMemory. They are expected to be
 * safe for concurrent reads and writes because a memory instance may be shared
 * with planner workers.
 *
 * Filtering and ordering follow MemoryQuery exactly. upsertMany() is an
 * all-or-nothing batch: if any record is invalid or persistence fails, no
 * record from the batch becomes visible. flush() commits buffered state; for a
 * write-through or database backend it may be a no-op when already committed.
 */
class IMemoryStore {
  public:
    virtual ~IMemoryStore() = default;

    /// Insert a new record or replace the record with the same id.
    virtual UpsertResult upsert(const LocationMemory& memory) = 0;

    /// Validate and apply a batch atomically.
    virtual void upsertMany(std::span<const LocationMemory> memories) = 0;

    /// Remove one record. Returns false when the id does not exist.
    virtual bool remove(std::string_view id) = 0;

    virtual std::optional<LocationMemory> get(std::string_view id) const = 0;

    /// Return matching records with deterministic tie-breaking.
    virtual std::vector<LocationMemory> query(const MemoryQuery& query) const = 0;

    /// Return every record ordered by id.
    virtual std::vector<LocationMemory> snapshot() const = 0;

    virtual std::size_t size() const = 0;

    virtual void clear() = 0;

    virtual void flush() = 0;
};

}  // namespace finenav::memory
