#pragma once

#include "nest/liner.h"
#include "nest/model.h"
#include <cstdint>
#include <string>
#include <vector>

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

// ---------------------------------------------------------------------------
// Liner fitting corpus (内衬验配)
// ---------------------------------------------------------------------------

struct LinerGenOptions {
    uint32_t holeCount = 8000;    // combos = holeCount * 10 (5 grades x L/R)
    uint32_t defectCount = 8;     // planted 露底 combos (one per defect hole)
    uint64_t seed = 20261211ULL;
};

struct LinerDefect {
    uint32_t holeIndex = 0;
    uint32_t side = 0;        // liner side that fails to cover (0=L, 1=R)
    uint32_t linerIndex = 0;  // catalog index of the failing liner
    uint32_t comboId = 0;
    double burrAzimuthDeg = 0.0;
};

// Deterministically build the liner corpus: 10 catalog liners (5 aperture
// grades x left/right), holeCount inspection holes, and exactly defectCount
// planted 露底 combos. Self-verifies every grade-matched combo after
// generation and throws if the planted contract does not hold.
LinerCorpus generateLinerCorpus(const LinerGenOptions& opt, std::vector<LinerDefect>& defects);

}  // namespace nest
