// Copyright (c) 2026.
// IWIN-FINS Lab, Shanghai Jiao Tong University, Shanghai, China.
// All rights reserved.

#pragma once

#include "finenav_memory/i_memory_retriever.hpp"

namespace finenav::memory {

struct ProximityMemoryRetrieverOptions {
    /// Higher values make distance dominate confidence more strongly.
    double distance_weight{1.0};
};

/**
 * @brief Default deterministic retriever: confidence discounted by distance.
 *
 * score = confidence / (1 + distance_weight * distance)
 *
 * Ties are broken by smaller distance, then newer observation, then id. This
 * gives planners a usable default without imposing a learned model.
 */
class ProximityMemoryRetriever final : public IMemoryRetriever {
  public:
    explicit ProximityMemoryRetriever(ProximityMemoryRetrieverOptions options = {});

    std::vector<MemoryMatch> retrieve(const MemoryRetrievalRequest& request,
                                      std::span<const LocationMemory> candidates) const override;

  private:
    ProximityMemoryRetrieverOptions options_;
};

}  // namespace finenav::memory
