// Copyright (c) 2026.
// IWIN-FINS Lab, Shanghai Jiao Tong University, Shanghai, China.
// All rights reserved.

#include "finenav_memory/json_file_memory_store.hpp"

#include <algorithm>
#include <fstream>
#include <mutex>
#include <optional>
#include <system_error>

#include <nlohmann/json.hpp>

#include "memory_internal.hpp"

namespace finenav::memory {
namespace {

using json = nlohmann::json;

constexpr int kSchemaVersion = 1;

[[noreturn]] void invalidFile(const std::filesystem::path& path, const std::string& reason) {
    throw MemoryPersistenceError("Invalid memory file '" + path.string() + "': " + reason);
}

const json& requireMember(const json& object, const char* key, const std::filesystem::path& path) {
    const auto it = object.find(key);
    if (it == object.end()) {
        invalidFile(path, std::string("missing required field '") + key + "'.");
    }
    return *it;
}

std::string requireString(const json& object, const char* key, const std::filesystem::path& path) {
    const json& value = requireMember(object, key, path);
    if (!value.is_string()) {
        invalidFile(path, std::string("field '") + key + "' must be a string.");
    }
    return value.get<std::string>();
}

double requireNumber(const json& object, const char* key, const std::filesystem::path& path) {
    const json& value = requireMember(object, key, path);
    if (!value.is_number()) {
        invalidFile(path, std::string("field '") + key + "' must be a number.");
    }
    return value.get<double>();
}

std::map<std::string, std::string> readStringMap(const json& object, const char* key,
                                                 const std::filesystem::path& path) {
    const auto it = object.find(key);
    if (it == object.end()) {
        return {};
    }
    if (!it->is_object()) {
        invalidFile(path, std::string("field '") + key + "' must be an object.");
    }

    std::map<std::string, std::string> result;
    for (const auto& [map_key, map_value] : it->items()) {
        if (!map_value.is_string()) {
            invalidFile(path, std::string("field '") + key + "." + map_key + "' must be a string.");
        }
        result.emplace(map_key, map_value.get<std::string>());
    }
    return result;
}

json stringMapToJson(const std::map<std::string, std::string>& values) {
    json object = json::object();
    for (const auto& [key, value] : values) {
        object[key] = value;
    }
    return object;
}

std::map<std::string, LocationMemory> readEntries(const std::filesystem::path& path) {
    std::error_code error;
    const bool exists = std::filesystem::exists(path, error);
    if (error) {
        throw MemoryPersistenceError("Could not inspect memory file '" + path.string() + "': " + error.message());
    }
    if (!exists) {
        return {};
    }
    if (!std::filesystem::is_regular_file(path, error) || error) {
        throw MemoryPersistenceError("Memory path '" + path.string() + "' is not a regular file.");
    }

    std::ifstream input(path, std::ios::binary);
    if (!input) {
        throw MemoryPersistenceError("Could not open memory file '" + path.string() + "' for reading.");
    }

    try {
        json root;
        input >> root;

        if (!root.is_object()) {
            invalidFile(path, "root must be a JSON object.");
        }
        const json& schema = requireMember(root, "schema_version", path);
        if (!schema.is_number_integer() || schema.get<int>() != kSchemaVersion) {
            invalidFile(path, "unsupported schema_version (expected 1).");
        }
        const json& encoded_entries = requireMember(root, "entries", path);
        if (!encoded_entries.is_array()) {
            invalidFile(path, "field 'entries' must be an array.");
        }

        std::map<std::string, LocationMemory> entries;
        for (const json& encoded : encoded_entries) {
            if (!encoded.is_object()) {
                invalidFile(path, "every entry must be a JSON object.");
            }

            LocationMemory memory;
            memory.id = requireString(encoded, "id", path);
            memory.frame_id = requireString(encoded, "frame_id", path);

            const json& position = requireMember(encoded, "position", path);
            if (!position.is_object()) {
                invalidFile(path, "field 'position' must be an object.");
            }
            memory.position = {
                requireNumber(position, "x", path),
                requireNumber(position, "y", path),
                requireNumber(position, "z", path),
            };

            const json& label = requireMember(encoded, "label", path);
            if (!label.is_object()) {
                invalidFile(path, "field 'label' must be an object.");
            }
            memory.label.name = requireString(label, "name", path);
            memory.label.confidence = requireNumber(label, "confidence", path);
            memory.label.attributes = readStringMap(label, "attributes", path);

            const auto observed_it = encoded.find("observed_at_ns");
            if (observed_it != encoded.end()) {
                if (!observed_it->is_number_integer()) {
                    invalidFile(path, "field 'observed_at_ns' must be an integer.");
                }
                memory.observed_at_ns = observed_it->get<TimestampNs>();
            }

            const auto source_it = encoded.find("source");
            if (source_it != encoded.end()) {
                if (!source_it->is_string()) {
                    invalidFile(path, "field 'source' must be a string.");
                }
                memory.source = source_it->get<std::string>();
            }
            memory.metadata = readStringMap(encoded, "metadata", path);

            detail::validateMemory(memory);
            const std::string id = memory.id;
            const auto [_, inserted] = entries.emplace(id, std::move(memory));
            if (!inserted) {
                invalidFile(path, "duplicate entry id '" + id + "'.");
            }
        }
        return entries;
    } catch (const MemoryPersistenceError&) {
        throw;
    } catch (const std::exception& error) {
        throw MemoryPersistenceError("Could not parse memory file '" + path.string() + "': " + error.what());
    }
}

json encodeEntries(const std::map<std::string, LocationMemory>& entries) {
    json encoded_entries = json::array();
    for (const auto& [_, memory] : entries) {
        json label = {
            {"name", memory.label.name},
            {"confidence", memory.label.confidence},
            {"attributes", stringMapToJson(memory.label.attributes)},
        };
        json encoded = {
            {"id", memory.id},
            {"position", {{"x", memory.position.x}, {"y", memory.position.y}, {"z", memory.position.z}}},
            {"frame_id", memory.frame_id},
            {"label", std::move(label)},
            {"observed_at_ns", memory.observed_at_ns},
            {"source", memory.source},
            {"metadata", stringMapToJson(memory.metadata)},
        };
        encoded_entries.push_back(std::move(encoded));
    }
    return {
        {"schema_version", kSchemaVersion},
        {"entries", std::move(encoded_entries)},
    };
}

void writeEntries(const std::filesystem::path& path, const std::map<std::string, LocationMemory>& entries, int indent) {
    const std::filesystem::path parent = path.parent_path();
    std::error_code error;
    if (!parent.empty()) {
        std::filesystem::create_directories(parent, error);
        if (error) {
            throw MemoryPersistenceError("Could not create memory directory '" + parent.string() +
                                         "': " + error.message());
        }
    }
    if (std::filesystem::is_directory(path, error) && !error) {
        throw MemoryPersistenceError("Memory path '" + path.string() + "' is a directory.");
    }

    const json root = encodeEntries(entries);
    const std::string text = (indent == 0 ? root.dump() : root.dump(indent)) + '\n';
    std::filesystem::path temporary = path;
    temporary += ".tmp";

    {
        std::ofstream output(temporary, std::ios::binary | std::ios::trunc);
        if (!output) {
            throw MemoryPersistenceError("Could not open temporary memory file '" + temporary.string() +
                                         "' for writing.");
        }
        output.write(text.data(), static_cast<std::streamsize>(text.size()));
        output.flush();
        if (!output) {
            output.close();
            std::filesystem::remove(temporary, error);
            throw MemoryPersistenceError("Could not write temporary memory file '" + temporary.string() + "'.");
        }
    }

    std::filesystem::rename(temporary, path, error);
    if (error) {
        std::error_code remove_error;
        std::filesystem::remove(temporary, remove_error);
        throw MemoryPersistenceError("Could not replace memory file '" + path.string() + "': " + error.message());
    }
}

}  // namespace

JsonFileMemoryStore::JsonFileMemoryStore(std::filesystem::path storage_path, JsonFileMemoryStoreOptions options)
    : storage_path_(std::move(storage_path)), options_(options) {
    if (storage_path_.empty() || storage_path_.filename().empty()) {
        throw std::invalid_argument("JsonFileMemoryStore requires a file path.");
    }
    if (options_.indent < 0 || options_.indent > 8) {
        throw std::invalid_argument("JsonFileMemoryStore::indent must be in [0, 8].");
    }
    reload();
}

void JsonFileMemoryStore::save() {
    std::unique_lock lock(mutex_);
    saveLocked();
}

void JsonFileMemoryStore::saveLocked() const {
    writeEntries(storage_path_, entries_, options_.indent);
}

void JsonFileMemoryStore::reload() {
    auto loaded = readEntries(storage_path_);
    std::unique_lock lock(mutex_);
    entries_ = std::move(loaded);
}

UpsertResult JsonFileMemoryStore::upsert(const LocationMemory& memory) {
    detail::validateMemory(memory);

    std::unique_lock lock(mutex_);
    const auto existing = entries_.find(memory.id);
    std::optional<LocationMemory> previous;
    if (existing != entries_.end()) {
        previous = existing->second;
    }
    entries_[memory.id] = memory;

    if (options_.auto_save) {
        try {
            saveLocked();
        } catch (...) {
            if (previous.has_value()) {
                entries_[memory.id] = std::move(*previous);
            } else {
                entries_.erase(memory.id);
            }
            throw;
        }
    }
    return previous.has_value() ? UpsertResult::updated : UpsertResult::inserted;
}

void JsonFileMemoryStore::upsertMany(std::span<const LocationMemory> memories) {
    for (const LocationMemory& memory : memories) {
        detail::validateMemory(memory);
    }
    if (memories.empty()) {
        return;
    }

    std::unique_lock lock(mutex_);
    std::map<std::string, std::optional<LocationMemory>> previous;
    for (const LocationMemory& memory : memories) {
        if (previous.find(memory.id) == previous.end()) {
            const auto existing = entries_.find(memory.id);
            previous.emplace(
                memory.id, existing == entries_.end() ? std::nullopt : std::optional<LocationMemory>{existing->second});
        }
        entries_[memory.id] = memory;
    }

    if (!options_.auto_save) {
        return;
    }
    try {
        saveLocked();
    } catch (...) {
        for (auto& [id, old_memory] : previous) {
            if (old_memory.has_value()) {
                entries_[id] = std::move(*old_memory);
            } else {
                entries_.erase(id);
            }
        }
        throw;
    }
}

bool JsonFileMemoryStore::remove(std::string_view id) {
    std::unique_lock lock(mutex_);
    const auto existing = entries_.find(std::string(id));
    if (existing == entries_.end()) {
        return false;
    }

    const std::string key = existing->first;
    LocationMemory previous = std::move(existing->second);
    entries_.erase(existing);
    if (options_.auto_save) {
        try {
            saveLocked();
        } catch (...) {
            entries_.emplace(key, std::move(previous));
            throw;
        }
    }
    return true;
}

std::optional<LocationMemory> JsonFileMemoryStore::get(std::string_view id) const {
    std::shared_lock lock(mutex_);
    const auto it = entries_.find(std::string(id));
    if (it == entries_.end()) {
        return std::nullopt;
    }
    return it->second;
}

std::vector<LocationMemory> JsonFileMemoryStore::query(const MemoryQuery& query) const {
    detail::validateQuery(query);

    struct Candidate {
        LocationMemory memory;
        std::optional<double> distance;
    };

    std::vector<Candidate> candidates;
    {
        std::shared_lock lock(mutex_);
        candidates.reserve(entries_.size());
        for (const auto& [_, memory] : entries_) {
            if (!query.frame_id.empty() && memory.frame_id != query.frame_id) {
                continue;
            }
            if (!query.labels.empty() &&
                std::find(query.labels.begin(), query.labels.end(), memory.label.name) == query.labels.end()) {
                continue;
            }
            if (query.region.has_value() && !common::contains(*query.region, memory.position)) {
                continue;
            }
            if (query.min_confidence.has_value() && memory.label.confidence < *query.min_confidence) {
                continue;
            }

            std::optional<double> distance;
            if (query.near.has_value()) {
                distance = detail::distanceBetween(*query.near, memory.position, query.distance_space);
                if (query.max_distance.has_value() && *distance > *query.max_distance) {
                    continue;
                }
            }
            candidates.push_back({memory, distance});
        }
    }

    const auto by_recent = [](const Candidate& a, const Candidate& b) {
        if (a.memory.observed_at_ns != b.memory.observed_at_ns) {
            return a.memory.observed_at_ns > b.memory.observed_at_ns;
        }
        return a.memory.id < b.memory.id;
    };

    std::sort(candidates.begin(), candidates.end(), [&](const Candidate& a, const Candidate& b) {
        switch (query.order) {
            case MemoryOrder::nearest:
                if (query.near.has_value()) {
                    if (*a.distance != *b.distance) {
                        return *a.distance < *b.distance;
                    }
                    return by_recent(a, b);
                }
                return by_recent(a, b);
            case MemoryOrder::most_recent:
                return by_recent(a, b);
            case MemoryOrder::highest_confidence:
                if (a.memory.label.confidence != b.memory.label.confidence) {
                    return a.memory.label.confidence > b.memory.label.confidence;
                }
                return by_recent(a, b);
            case MemoryOrder::id:
                return a.memory.id < b.memory.id;
        }
        return a.memory.id < b.memory.id;
    });

    if (query.limit > 0 && candidates.size() > query.limit) {
        candidates.resize(query.limit);
    }

    std::vector<LocationMemory> result;
    result.reserve(candidates.size());
    for (Candidate& candidate : candidates) {
        result.push_back(std::move(candidate.memory));
    }
    return result;
}

std::vector<LocationMemory> JsonFileMemoryStore::snapshot() const {
    std::shared_lock lock(mutex_);
    std::vector<LocationMemory> result;
    result.reserve(entries_.size());
    for (const auto& [_, memory] : entries_) {
        result.push_back(memory);
    }
    return result;
}

std::size_t JsonFileMemoryStore::size() const {
    std::shared_lock lock(mutex_);
    return entries_.size();
}

void JsonFileMemoryStore::clear() {
    std::unique_lock lock(mutex_);
    if (entries_.empty()) {
        return;
    }

    EntryMap previous = std::move(entries_);
    entries_.clear();
    if (options_.auto_save) {
        try {
            saveLocked();
        } catch (...) {
            entries_ = std::move(previous);
            throw;
        }
    }
}

void JsonFileMemoryStore::flush() {
    save();
}

}  // namespace finenav::memory
