// Copyright (c) 2026.
// IWIN-FINS Lab, Shanghai Jiao Tong University, Shanghai, China.
// All rights reserved.

#pragma once

#include <filesystem>
#include <map>
#include <memory>
#include <shared_mutex>
#include <stdexcept>
#include <string>

#include "finenav_memory/i_memory_store.hpp"

namespace finenav::memory {

class MemoryPersistenceError : public std::runtime_error {
  public:
    using std::runtime_error::runtime_error;
};

struct JsonFileMemoryStoreOptions {
    /// Persist after every mutation. With false, callers batch changes and call flush().
    bool auto_save{true};
    /// JSON indentation width. Zero writes compact JSON.
    int indent{2};
};

/**
 * @brief Thread-safe, local-file persistent IMemoryStore using versioned JSON.
 *
 * The constructor loads an existing file and starts empty if it does not exist.
 * Writes replace the target through a sibling temporary file and an atomic
 * rename, so readers never observe partially written JSON.
 *
 * Concurrent writers from different processes are not coordinated; one process
 * should own a given path.
 */
class JsonFileMemoryStore final : public IMemoryStore {
  public:
    explicit JsonFileMemoryStore(std::filesystem::path storage_path, JsonFileMemoryStoreOptions options = {});

    const std::filesystem::path& storagePath() const noexcept { return storage_path_; }

    /// Explicitly write the current snapshot to disk.
    void save();

    /// Discard in-memory state and load the current file again (empty if absent).
    void reload();

    UpsertResult upsert(const LocationMemory& memory) override;
    void upsertMany(std::span<const LocationMemory> memories) override;
    bool remove(std::string_view id) override;
    std::optional<LocationMemory> get(std::string_view id) const override;
    std::vector<LocationMemory> query(const MemoryQuery& query) const override;
    std::vector<LocationMemory> snapshot() const override;
    std::size_t size() const override;
    void clear() override;
    void flush() override;

  private:
    using EntryMap = std::map<std::string, LocationMemory>;

    void saveLocked() const;

    std::filesystem::path storage_path_;
    JsonFileMemoryStoreOptions options_;
    mutable std::shared_mutex mutex_;
    EntryMap entries_;
};

}  // namespace finenav::memory
