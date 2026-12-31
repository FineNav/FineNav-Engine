// Copyright (c) 2026.
// IWIN-FINS Lab, Shanghai Jiao Tong University, Shanghai, China.
// All rights reserved.

#include <gtest/gtest.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <functional>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "finenav_memory/json_file_memory_store.hpp"
#include "finenav_memory/proximity_memory_retriever.hpp"
#include "finenav_memory/semantic_memory.hpp"

namespace {

using finenav::memory::ExplorationObservation;
using finenav::memory::IMemoryLabeler;
using finenav::memory::IMemoryRetriever;
using finenav::memory::JsonFileMemoryStore;
using finenav::memory::LocationMemory;
using finenav::memory::MemoryMatch;
using finenav::memory::MemoryRetrievalRequest;
using finenav::memory::SemanticLabel;
using finenav::memory::SemanticMemory;

class TempDirectory {
  public:
    TempDirectory() {
        static std::atomic<unsigned> counter{0};
        const auto stamp = std::chrono::steady_clock::now().time_since_epoch().count();
        path_ = std::filesystem::temp_directory_path() /
                ("finenav_semantic_memory_test_" + std::to_string(stamp) + "_" + std::to_string(counter++));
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

class FunctionLabeler final : public IMemoryLabeler {
  public:
    explicit FunctionLabeler(std::function<std::optional<SemanticLabel>(const ExplorationObservation&)> function)
        : function_(std::move(function)) {}

    std::optional<SemanticLabel> infer(const ExplorationObservation& observation) override {
        ++calls;
        return function_(observation);
    }

    int calls{0};

  private:
    std::function<std::optional<SemanticLabel>(const ExplorationObservation&)> function_;
};

class ReverseRetriever final : public IMemoryRetriever {
  public:
    std::vector<MemoryMatch> retrieve(const MemoryRetrievalRequest& request,
                                      std::span<const LocationMemory> candidates) const override {
        ++calls;
        std::vector<MemoryMatch> matches;
        for (const LocationMemory& memory : candidates) {
            matches.push_back({memory, 2.0, 3.0});
        }
        std::reverse(matches.begin(), matches.end());
        if (request.max_results > 0 && matches.size() > request.max_results) {
            matches.resize(request.max_results);
        }
        return matches;
    }

    mutable int calls{0};
};

LocationMemory record(std::string id, const finenav::common::Position3D& position, std::string label, double confidence,
                      finenav::memory::TimestampNs observed_at_ns) {
    LocationMemory memory;
    memory.id = std::move(id);
    memory.position = position;
    memory.label.name = std::move(label);
    memory.label.confidence = confidence;
    memory.observed_at_ns = observed_at_ns;
    return memory;
}

TEST(SpatialCellId, QuantizesWithinCellAndSeparatesFrameResolutionAndDepth) {
    const auto a = finenav::memory::spatialCellId("map", {0.01, 0.02, 0.0}, 0.1);
    const auto same = finenav::memory::spatialCellId("map", {0.09, 0.09, 0.09}, 0.1);
    const auto next = finenav::memory::spatialCellId("map", {0.1, 0.02, 0.0}, 0.1);
    const auto finer = finenav::memory::spatialCellId("map", {0.01, 0.02, 0.0}, 0.05);
    const auto other_frame = finenav::memory::spatialCellId("other", {0.01, 0.02, 0.0}, 0.1);

    EXPECT_EQ(a, same);
    EXPECT_NE(a, next);
    EXPECT_NE(a, finer);
    EXPECT_NE(a, other_frame);

    EXPECT_THROW((void)finenav::memory::spatialCellId("", {0.0, 0.0, 0.0}, 0.1), std::invalid_argument);
    EXPECT_THROW((void)finenav::memory::spatialCellId("map", {0.0, 0.0, 0.0}, 0.0), std::invalid_argument);
    EXPECT_THROW((void)finenav::memory::spatialCellId("map", {std::numeric_limits<double>::infinity(), 0.0, 0.0}, 0.1),
                 std::invalid_argument);
}

TEST(SemanticMemory, ObserveAssignsStableIdAndPersistsPrediction) {
    TempDirectory temporary;
    const auto path = temporary.path() / "memory.json";

    auto labeler = std::make_shared<FunctionLabeler>([](const ExplorationObservation& observation) {
        return SemanticLabel{
            .name = observation.features.front() > 0.5 ? "doorway" : "wall",
            .confidence = 0.82,
            .attributes = {{"model", "test-v1"}},
        };
    });
    auto store = std::make_shared<JsonFileMemoryStore>(path);
    SemanticMemory memory(store, labeler);

    ExplorationObservation observation;
    observation.position = {1.23, -4.56, 0.0};
    observation.observed_at_ns = 1234;
    observation.features = {0.9};
    observation.context = {{"sensor", "front_camera"}};
    observation.source = "explore_node";

    const auto first = memory.observe(observation);
    ASSERT_TRUE(first.has_value());
    EXPECT_EQ(first->id, finenav::memory::spatialCellId("map", observation.position, 0.05));
    EXPECT_EQ(first->label.name, "doorway");
    EXPECT_DOUBLE_EQ(first->label.confidence, 0.82);
    EXPECT_EQ(first->source, "explore_node");
    EXPECT_EQ(first->metadata.at("sensor"), "front_camera");
    EXPECT_EQ(first->observed_at_ns, 1234);
    EXPECT_EQ(labeler->calls, 1);

    observation.position.x += 0.01;
    observation.features = {0.1};
    const auto second = memory.observe(observation);
    ASSERT_TRUE(second.has_value());
    EXPECT_EQ(second->id, first->id);
    EXPECT_EQ(second->label.name, "wall");
    EXPECT_EQ(memory.size(), 1U);

    JsonFileMemoryStore reloaded_store(path);
    const auto persisted = reloaded_store.get(first->id);
    ASSERT_TRUE(persisted.has_value());
    EXPECT_EQ(persisted->label.name, "wall");
    EXPECT_EQ(persisted->label.attributes.at("model"), "test-v1");
}

TEST(SemanticMemory, ObserveHonorsAbstentionAndExplicitLocationId) {
    TempDirectory temporary;
    auto labeler = std::make_shared<FunctionLabeler>(
        [](const ExplorationObservation& observation) -> std::optional<SemanticLabel> {
            if (observation.features.empty() || observation.features.front() < 0.5) {
                return std::nullopt;
            }
            return SemanticLabel{.name = "landmark", .confidence = 0.75};
        });
    SemanticMemory memory(std::make_shared<JsonFileMemoryStore>(temporary.path() / "memory.json"), labeler);

    ExplorationObservation observation;
    observation.position = {0.0, 0.0, 0.0};
    observation.features = {0.1};
    EXPECT_FALSE(memory.observe(observation).has_value());
    EXPECT_EQ(memory.size(), 0U);

    observation.features = {0.8};
    const auto stored = memory.observe(observation, "room/east/landmark");
    ASSERT_TRUE(stored.has_value());
    EXPECT_EQ(stored->id, "room/east/landmark");
    EXPECT_GT(stored->observed_at_ns, 0);
    EXPECT_EQ(memory.size(), 1U);
}

TEST(SemanticMemory, ObserveWithoutLabelerFailsExplicitly) {
    TempDirectory temporary;
    SemanticMemory memory(std::make_shared<JsonFileMemoryStore>(temporary.path() / "memory.json"));
    ExplorationObservation observation;
    observation.position = {0.0, 0.0, 0.0};
    EXPECT_FALSE(memory.hasLabeler());
    EXPECT_THROW((void)memory.observe(observation), std::logic_error);
}

TEST(SemanticMemory, DefaultRetrieverRanksByConfidenceAndDistance) {
    TempDirectory temporary;
    SemanticMemory memory(std::make_shared<JsonFileMemoryStore>(temporary.path() / "memory.json"));
    memory.upsertMany({
        record("near_room", {1.0, 0.0, 0.0}, "room", 0.5, 10),
        record("far_room", {10.0, 0.0, 0.0}, "room", 1.0, 20),
        record("near_obstacle", {0.5, 0.0, 0.0}, "obstacle", 1.0, 30),
    });

    MemoryRetrievalRequest request;
    request.around = {0.0, 0.0, 0.0};
    request.labels = {"room"};
    request.max_distance = 20.0;
    request.min_confidence = 0.4;
    const auto matches = memory.retrieve(request);

    ASSERT_EQ(matches.size(), 2U);
    EXPECT_EQ(matches[0].memory.id, "near_room");
    EXPECT_NEAR(matches[0].score, 0.25, 1e-12);
    ASSERT_TRUE(matches[0].distance.has_value());
    EXPECT_NEAR(*matches[0].distance, 1.0, 1e-12);
    EXPECT_EQ(matches[1].memory.id, "far_room");
    EXPECT_NEAR(matches[1].score, 1.0 / 11.0, 1e-12);

    request.max_results = 1;
    const auto limited = memory.retrieve(request);
    ASSERT_EQ(limited.size(), 1U);
    EXPECT_EQ(limited[0].memory.id, "near_room");
}

TEST(SemanticMemory, CustomRetrieverBackendControlsRanking) {
    TempDirectory temporary;
    auto retriever = std::make_shared<ReverseRetriever>();
    SemanticMemory memory(std::make_shared<JsonFileMemoryStore>(temporary.path() / "memory.json"), nullptr, retriever);
    memory.upsertMany({
        record("a", {1.0, 0.0, 0.0}, "room", 0.8, 10),
        record("b", {2.0, 0.0, 0.0}, "room", 0.9, 20),
        record("c", {3.0, 0.0, 0.0}, "room", 0.7, 30),
    });

    MemoryRetrievalRequest request;
    request.around = {0.0, 0.0, 0.0};
    request.max_results = 2;
    const auto matches = memory.retrieve(request);
    EXPECT_EQ(retriever->calls, 1);
    ASSERT_EQ(matches.size(), 2U);
    EXPECT_EQ(matches[0].memory.id, "c");
    EXPECT_EQ(matches[1].memory.id, "b");
    EXPECT_DOUBLE_EQ(matches[0].score, 2.0);
}

TEST(SemanticMemory, ReadOnlyFacadeSupportsPlannerReuse) {
    TempDirectory temporary;
    auto memory =
        std::make_shared<SemanticMemory>(std::make_shared<JsonFileMemoryStore>(temporary.path() / "memory.json"));
    memory->upsert(record("door", {2.0, 0.0, 0.0}, "doorway", 0.9, 10));
    std::shared_ptr<const SemanticMemory> planner_view = memory;

    MemoryRetrievalRequest request;
    request.around = {1.5, 0.0, 0.0};
    request.labels = {"doorway"};
    const auto matches = planner_view->retrieve(request);
    ASSERT_EQ(matches.size(), 1U);
    EXPECT_EQ(matches[0].memory.id, "door");
}

}  // namespace

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
