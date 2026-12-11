#pragma once

#include "nest/bvh.h"
#include "nest/model.h"
#include <cstdint>
#include <string>
#include <vector>

namespace nest {

struct TrialResult {
    uint32_t id = 0;
    double clearance = 0.0;       // min boundary distance mm (0 on intersection)
    bool contained = false;       // all piece vertices inside target hole, outside islands
    bool fit = false;             // contained && clearance >= required
    uint32_t nearEdge = UINT32_MAX;     // global edge id within its pattern
    uint32_t nearContour = UINT32_MAX;
    uint32_t nearEdgeIndex = UINT32_MAX;
};

struct Selection {
    uint32_t slot = 0;
    uint32_t pattern = 0;
    uint32_t piece = UINT32_MAX;  // catalog index; UINT32_MAX = no fitting piece
    std::string pieceId;
    double clearance = 0.0;
    uint32_t fitCount = 0;
    bool selected = false;
};

struct PerfBlock {
    double loadMs = 0.0;
    double indexBuildMs = 0.0;
    double evalMs = 0.0;
    double jsonMs = 0.0;
    double totalMs = 0.0;
    double peakRssMib = 0.0;
    uint64_t indexBytes = 0;
    uint32_t threads = 1;
};

struct SolveOutput {
    std::string engine;
    std::vector<TrialResult> results;
    std::vector<Selection> selections;
    PerfBlock perf;
};

// Shared containment test: transformed piece must lie in the designated hole
// and outside every island contour of the pattern.
bool pieceContained(const Pattern& pat, uint32_t holeContour,
                    const std::vector<Vec2>& world, const PatternIndex* indexed);

TrialResult evaluateNative(const Dataset& ds, const NativeIndexSet& index, const Trial& t);
TrialResult evaluateReference(const Dataset& ds, const Trial& t);

std::vector<Selection> buildSelections(const Dataset& ds,
                                       const std::vector<TrialResult>& results);

// Serialize the shared result schema consumed by crosscheck / cut / evaluator.
std::string resultsToJson(const Dataset& ds, const SolveOutput& out);

}  // namespace nest
