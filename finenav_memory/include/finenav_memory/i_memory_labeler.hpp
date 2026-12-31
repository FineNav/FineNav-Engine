// Copyright (c) 2026.
// IWIN-FINS Lab, Shanghai Jiao Tong University, Shanghai, China.
// All rights reserved.

#pragma once

#include <optional>

#include "finenav_memory/memory_types.hpp"

namespace finenav::memory {

/**
 * @brief Pluggable semantic inference backend for AI exploration algorithms.
 *
 * A backend turns one exploration observation into a semantic label or an
 * explicit "no confident label" result. It does not own storage: SemanticMemory
 * persists accepted predictions and serializes calls to infer().
 */
class IMemoryLabeler {
  public:
    virtual ~IMemoryLabeler() = default;

    virtual std::optional<SemanticLabel> infer(const ExplorationObservation& observation) = 0;
};

}  // namespace finenav::memory
