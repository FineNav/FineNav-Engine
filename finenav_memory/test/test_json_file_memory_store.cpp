// Copyright (c) 2026.
// IWIN-FINS Lab, Shanghai Jiao Tong University, Shanghai, China.
// All rights reserved.

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <limits>
#include <string>
#include <vector>

#include "finenav_memory/json_file_memory_store.hpp"

namespace {

using finenav::memory::JsonFileMemoryStore;
using finenav::memory::JsonFileMemoryStoreOptions;
using finenav::memory::LocationMemory;
using finenav::memory::MemoryOrder;
using finenav::memory::MemoryPersistenceError;
using finenav::memory::MemoryQuery;
using finenav::memory::UpsertResult;

class TempDirectory {
  public:
    TempDirectory() {
        static std::atomic<unsigned> counter{0};
        const auto stamp = std::chrono::steady_clock::now().time_since_epoch().count();
        path_ = std::filesystem::temp_directory_path() /
                ("finenav_memory_store_test_" + std::to_string(stamp) + "_" + std::to_string(counter++));
        std::filesystem::create_directories(path_);
    }

    ~TempDirectory() {
        std::error_code error;
        std::filesystem::remove_all(path_, error);
    }

    const std::filesystem::path& path() const { return path_; }

  private:
    std::filesystem::path path_;
};

LocationMemory makeMemory(std::string id, double x, double y, double z = 0.0, std::string label = "room",
                          double confidence = 0.8, finenav::memory::TimestampNs observed_at_ns = 100) {
    LocationMemory memory;
    memory.id = std::move(id);
    memory.position = {x, y, z};
    memory.frame_id = "map";
    memory.label.name = std::move(label);
    memory.label.confidence = confidence;
    memory.label.attributes.emplace("surface", "floor");
    memory.observed_at_ns = observed_at_ns;
    memory.source = "unit_test";
    memory.metadata.emplace("zone", "east");
    return memory;
}

TEST(JsonFileMemoryStore, PersistsInsertUpdateAndRemoveAcrossInstances) {
    TempDirectory temporary;
    const auto path = temporary.path() / "nested" / "memory.json";

    {
        JsonFileMemoryStore store(path);
        EXPECT_EQ(store.upsert(makeMemory("b", 2.0, 0.0)), UpsertResult::inserted);
        EXPECT_EQ(store.upsert(makeMemory("a", 1.0, 0.0)), UpsertResult::inserted);

        LocationMemory updated = makeMemory("a", 1.5, -2.0, 0.3, "corridor", 0.95, 250);
        updated.metadata["zone"] = "west";
        EXPECT_EQ(store.upsert(updated), UpsertResult::updated);
        EXPECT_EQ(store.size(), 2U);
    }

    {
        JsonFileMemoryStore reloaded(path);
        ASSERT_EQ(reloaded.size(), 2U);
        const auto snapshot = reloaded.snapshot();
        ASSERT_EQ(snapshot.size(), 2U);
        EXPECT_EQ(snapshot[0].id, "a");
        EXPECT_EQ(snapshot[1].id, "b");

        const auto a = reloaded.get("a");
        ASSERT_TRUE(a.has_value());
        EXPECT_DOUBLE_EQ(a->position.x, 1.5);
        EXPECT_DOUBLE_EQ(a->position.y, -2.0);
        EXPECT_DOUBLE_EQ(a->position.z, 0.3);
        EXPECT_EQ(a->label.name, "corridor");
        EXPECT_DOUBLE_EQ(a->label.confidence, 0.95);
        EXPECT_EQ(a->label.attributes.at("surface"), "floor");
        EXPECT_EQ(a->metadata.at("zone"), "west");
        EXPECT_EQ(a->observed_at_ns, 250);
        EXPECT_EQ(a->source, "unit_test");

        EXPECT_TRUE(reloaded.remove("b"));
        EXPECT_FALSE(reloaded.remove("b"));
    }

    JsonFileMemoryStore after_remove(path);
    EXPECT_EQ(after_remove.size(), 1U);
    EXPECT_FALSE(after_remove.get("b").has_value());
}

TEST(JsonFileMemoryStore, ExplicitFlushControlsDurability) {
    TempDirectory temporary;
    const auto path = temporary.path() / "memory.json";
    JsonFileMemoryStore store(path, JsonFileMemoryStoreOptions{.auto_save = false, .indent = 0});
    EXPECT_EQ(store.upsert(makeMemory("a", 0.0, 0.0)), UpsertResult::inserted);

    {
        JsonFileMemoryStore before_flush(path);
        EXPECT_EQ(before_flush.size(), 0U);
    }

    store.flush();
    JsonFileMemoryStore after_flush(path);
    EXPECT_EQ(after_flush.size(), 1U);
    EXPECT_TRUE(after_flush.get("a").has_value());
}

TEST(JsonFileMemoryStore, UpsertManyIsAtomicAndLastDuplicateWins) {
    TempDirectory temporary;
    const auto path = temporary.path() / "memory.json";
    JsonFileMemoryStore store(path);

    std::vector<LocationMemory> invalid_batch = {
        makeMemory("a", 0.0, 0.0),
        makeMemory("bad", 1.0, 1.0, 0.0, "room", 1.5),
    };
    EXPECT_THROW(store.upsertMany(invalid_batch), std::invalid_argument);
    EXPECT_EQ(store.size(), 0U);

    std::vector<LocationMemory> valid_batch = {
        makeMemory("a", 0.0, 0.0, 0.0, "room", 0.4),
        makeMemory("a", 0.0, 0.0, 0.0, "corridor", 0.9),
        makeMemory("b", 1.0, 0.0),
    };
    store.upsertMany(valid_batch);
    ASSERT_EQ(store.size(), 2U);
    EXPECT_EQ(store.get("a")->label.name, "corridor");

    JsonFileMemoryStore reloaded(path);
    ASSERT_EQ(reloaded.size(), 2U);
    EXPECT_EQ(reloaded.get("a")->label.name, "corridor");
    EXPECT_TRUE(reloaded.get("b").has_value());
}

TEST(JsonFileMemoryStore, QueryAppliesSpatialAndSemanticFilters) {
    TempDirectory temporary;
    JsonFileMemoryStore store(temporary.path() / "memory.json");

    LocationMemory a = makeMemory("a", 0.0, 0.0, 0.0, "room", 0.5, 100);
    LocationMemory b = makeMemory("b", 3.0, 4.0, 0.0, "corridor", 0.9, 300);
    LocationMemory c = makeMemory("c", 3.0, 4.0, 2.0, "corridor", 0.9, 200);
    LocationMemory d = makeMemory("d", 3.0, 4.0, 0.0, "obstacle", 0.7, 400);
    d.frame_id = "other";
    store.upsertMany({a, b, c, d});

    MemoryQuery labels;
    labels.labels = {"corridor"};
    const auto corridors = store.query(labels);
    ASSERT_EQ(corridors.size(), 2U);
    EXPECT_EQ(corridors[0].id, "b");
    EXPECT_EQ(corridors[1].id, "c");

    MemoryQuery region;
    region.frame_id = "map";
    region.region = finenav::common::Region3D{{-1.0, -1.0, -1.0}, {1.0, 1.0, 1.0}};
    const auto in_region = store.query(region);
    ASSERT_EQ(in_region.size(), 1U);
    EXPECT_EQ(in_region[0].id, "a");

    MemoryQuery planar;
    planar.near = finenav::common::Position3D{3.0, 4.0, 3.0};
    planar.max_distance = 0.5;
    planar.order = MemoryOrder::nearest;
    const auto planar_matches = store.query(planar);
    ASSERT_EQ(planar_matches.size(), 3U);
    EXPECT_EQ(planar_matches[0].id, "d");
    EXPECT_EQ(planar_matches[1].id, "b");
    EXPECT_EQ(planar_matches[2].id, "c");

    MemoryQuery spatial = planar;
    spatial.distance_space = finenav::memory::DistanceSpace::spatial;
    spatial.max_distance = 1.1;
    const auto spatial_matches = store.query(spatial);
    ASSERT_EQ(spatial_matches.size(), 1U);
    EXPECT_EQ(spatial_matches[0].id, "c");

    MemoryQuery confidence;
    confidence.min_confidence = 0.85;
    confidence.order = MemoryOrder::id;
    const auto confident = store.query(confidence);
    ASSERT_EQ(confident.size(), 2U);
    EXPECT_EQ(confident[0].id, "b");
    EXPECT_EQ(confident[1].id, "c");
}

TEST(JsonFileMemoryStore, QueryOrdersAndLimitsDeterministically) {
    TempDirectory temporary;
    JsonFileMemoryStore store(temporary.path() / "memory.json");
    store.upsertMany({
        makeMemory("c", 1.0, 0.0, 0.0, "room", 0.5, 100),
        makeMemory("a", 1.0, 0.0, 0.0, "room", 0.9, 200),
        makeMemory("b", 1.0, 0.0, 0.0, "room", 0.9, 300),
    });

    MemoryQuery recent;
    recent.order = MemoryOrder::most_recent;
    auto records = store.query(recent);
    ASSERT_EQ(records.size(), 3U);
    EXPECT_EQ(records[0].id, "b");
    EXPECT_EQ(records[1].id, "a");
    EXPECT_EQ(records[2].id, "c");

    MemoryQuery confident;
    confident.order = MemoryOrder::highest_confidence;
    confident.limit = 2;
    records = store.query(confident);
    ASSERT_EQ(records.size(), 2U);
    EXPECT_EQ(records[0].id, "b");
    EXPECT_EQ(records[1].id, "a");

    MemoryQuery by_id;
    by_id.order = MemoryOrder::id;
    records = store.query(by_id);
    ASSERT_EQ(records.size(), 3U);
    EXPECT_EQ(records[0].id, "a");
    EXPECT_EQ(records[1].id, "b");
    EXPECT_EQ(records[2].id, "c");
}

TEST(JsonFileMemoryStore, RejectsInvalidRecordsAndQueriesWithoutMutation) {
    TempDirectory temporary;
    JsonFileMemoryStore store(temporary.path() / "memory.json");
    store.upsert(makeMemory("valid", 0.0, 0.0));

    LocationMemory empty_id = makeMemory("", 0.0, 0.0);
    LocationMemory non_finite = makeMemory("nan", std::numeric_limits<double>::quiet_NaN(), 0.0);
    LocationMemory bad_confidence = makeMemory("conf", 0.0, 0.0, 0.0, "room", 1.1);
    LocationMemory empty_label = makeMemory("label", 0.0, 0.0, 0.0, "");
    (void)empty_id;
    (void)non_finite;
    (void)bad_confidence;
    (void)empty_label;

    EXPECT_THROW(store.upsert(empty_id), std::invalid_argument);
    EXPECT_THROW(store.upsert(non_finite), std::invalid_argument);
    EXPECT_THROW(store.upsert(bad_confidence), std::invalid_argument);
    EXPECT_THROW(store.upsert(empty_label), std::invalid_argument);
    EXPECT_EQ(store.size(), 1U);
    EXPECT_EQ(store.get("valid")->label.name, "room");

    MemoryQuery missing_near;
    missing_near.max_distance = 2.0;
    EXPECT_THROW((void)store.query(missing_near), std::invalid_argument);

    LocationMemory invalid_update = store.get("valid").value();
    invalid_update.label.name.clear();
    EXPECT_THROW(store.upsert(invalid_update), std::invalid_argument);
    EXPECT_EQ(store.get("valid")->label.name, "room");
}

TEST(JsonFileMemoryStore, ReportsMalformedFilesAndKeepsLoadedStateOnFailedReload) {
    TempDirectory temporary;
    const auto path = temporary.path() / "memory.json";
    {
        std::ofstream output(path);
        output << "{not valid json";
    }
    EXPECT_THROW(JsonFileMemoryStore store(path), MemoryPersistenceError);

    {
        std::ofstream output(path);
        output << R"({"schema_version": 2, "entries": []})";
    }
    EXPECT_THROW(JsonFileMemoryStore store(path), MemoryPersistenceError);

    std::filesystem::remove(path);
    JsonFileMemoryStore store(path);
    store.upsert(makeMemory("a", 0.0, 0.0));
    {
        std::ofstream output(path);
        output << "[]";
    }
    EXPECT_THROW(store.reload(), MemoryPersistenceError);
    ASSERT_EQ(store.size(), 1U);
    EXPECT_TRUE(store.get("a").has_value());
}

}  // namespace

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
