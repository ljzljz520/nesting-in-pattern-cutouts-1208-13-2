#pragma once

#include "nest/model.h"
#include <cstdint>
#include <string>

namespace nest {

struct GenOptions {
    uint64_t edgeTotal = FULL_EDGE_TARGET;  // sum of edges across all patterns
    uint32_t patternCount = 30;
    uint32_t slotCount = 250;               // trials = slotCount * pieceCount (20)
    uint64_t seed = 20261210ULL;
};

// Deterministically build the whole benchmark dataset: 30 ring patterns with
// the required tricky features, the 20-piece catalog, the slot anchors along
// hole edges and exactly slotCount*20 local placement trials.
Dataset generateDataset(const GenOptions& opt);

// Canonical catalog metadata (also used by the generator).
std::vector<Piece> buildCatalog();

}  // namespace nest
