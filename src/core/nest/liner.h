#pragma once

#include "nest/model.h"

#include <cstdint>
#include <string>
#include <vector>

namespace nest {

// ---------------------------------------------------------------------------
// Liner fitting verification (内衬验配).
//
// Every hollowed hole (镂空孔) must be backed by a catalog liner (衬片) of the
// matching aperture grade. The verifier measures the narrowest overlap width
// (搭边宽度) between the hole edge and the liner edge, flags bottom exposure
// (露底) wherever the hole edge pokes outside the liner, and issues an
// assembly tag (装配签) only when the hole is fully covered with enough
// overlap on both the left and right liner of its grade (左右对调).
// ---------------------------------------------------------------------------

constexpr uint32_t LINER_GRADE_COUNT = 5;
constexpr uint32_t LINER_SIDE_COUNT = 2;
constexpr uint32_t LINER_CATALOG_SIZE = LINER_GRADE_COUNT * LINER_SIDE_COUNT;
constexpr double LINER_FIT_EPS_MM = 2e-3;

enum LinerSide : uint32_t { SIDE_L = 0, SIDE_R = 1 };

enum LinerVerdict : uint32_t {
    VERDICT_OK = 0,
    VERDICT_GRADE_MISMATCH = 1,   // liner grade != hole grade: rejected without geometry
    VERDICT_EXPOSED = 2,          // 露底: hole edge outside liner
    VERDICT_OVERLAP_SHORT = 3     // 搭边不足: covered but below required width
};

const char* linerVerdictName(uint32_t v);

struct Liner {
    uint32_t index = 0;
    std::string id;        // "LN1-L" .. "LN5-R"
    uint32_t grade = 1;    // aperture grade 1..5 (五档孔径)
    uint32_t side = SIDE_L;
    Contour outline;       // canonical registration frame, quantized
};

struct LinerHole {
    uint32_t index = 0;
    std::string id;        // "H00001"
    uint32_t grade = 1;    // aperture grade this hole belongs to
    uint32_t family = 0;   // shape family (round/ellipse/rrect/star/blob)
    uint32_t plannedSide = SIDE_L;  // inspector's planned liner side
    double required = 1.0; // required min overlap width mm (搭边门槛)
    Pose jitter;           // placement scatter: liner canonical frame -> inspection frame
    Contour outline;       // hole edge, inspection frame
};

struct LinerCorpus {
    std::vector<Liner> liners;
    std::vector<LinerHole> holes;
    uint64_t comboCount() const {
        return static_cast<uint64_t>(holes.size()) * LINER_CATALOG_SIZE;
    }
};

struct ComboResult {
    uint32_t id = 0;              // hole * LINER_CATALOG_SIZE + liner
    uint32_t hole = 0;
    uint32_t liner = 0;
    uint32_t verdict = VERDICT_GRADE_MISMATCH;
    bool covered = false;         // every hole vertex inside the liner
    double overlap = 0.0;         // 最窄搭边宽度 mm (0 when exposed / mismatched)
    uint32_t holeEdge = UINT32_MAX;
    uint32_t linerEdge = UINT32_MAX;
    double hx = 0.0, hy = 0.0;    // 最窄搭边位置 (inspection frame, on hole edge)
    double lx = 0.0, ly = 0.0;    // matching point on liner edge
    bool hasExposure = false;     // some hole vertex pokes outside the liner
    double exposedX = 0.0, exposedY = 0.0;  // deepest exposed hole vertex
    double exposedDepth = 0.0;    // how far it pokes out, mm
};

struct LinerTag {                 // 装配签
    std::string tagId;            // "AT000001"
    uint32_t hole = 0;
    std::string holeId;
    uint32_t liner = 0;
    std::string linerId;
    uint32_t grade = 1;
    uint32_t side = SIDE_L;
    double overlap = 0.0;         // 最窄搭边宽度 mm
    double required = 0.0;
    uint32_t holeEdge = 0;
    double hx = 0.0, hy = 0.0;    // 最窄搭边位置 (点回去查)
};

struct LinerPerf {
    double loadMs = 0.0;
    double indexMs = 0.0;
    double evalMs = 0.0;          // batch eval at the requested thread count
    double eval1tMs = 0.0;        // native single-thread pass (ratio contract)
    double jsonMs = 0.0;
    double totalMs = 0.0;
    double peakRssMib = 0.0;
    uint32_t threads = 1;
    uint64_t indexBytes = 0;
};

struct LinerBatchOutput {
    std::vector<ComboResult> results;
    LinerPerf perf;
};

// BVH over one closed contour's edges (canonical frame, decoded points).
// Same branch-and-bound contract as the pattern index; ties resolve to the
// lowest edge id so native and edge-by-edge scans agree bit for bit.
class ContourBvh {
public:
    std::vector<Vec2> pts;  // decoded canonical points, edge e = pts[e]->pts[e+1]

    struct Node {
        double minx = 0, miny = 0, maxx = 0, maxy = 0;
        int32_t c0 = -1;  // internal: left child; leaf: -(firstOrder+1)
        int32_t c1 = -1;  // internal: right child; leaf: count
    };
    std::vector<Node> nodes;
    std::vector<uint32_t> order;
    uint64_t bytes = 0;

    void build(const std::vector<Vec2>& p);
    void nearestSegment(const Vec2& a, const Vec2& b, double& bestD2, uint32_t& bestEdge) const;
    bool pointInside(const Vec2& p) const;
};

class LinerIndexSet {
public:
    std::vector<ContourBvh> byLiner;
    void build(const LinerCorpus& corpus);
    uint64_t indexBytes() const;
};

std::vector<Vec2> decodeContour(const Contour& c);
Pose inversePose(const Pose& p);
// Hole edge points expressed in the liner canonical frame (jitter^-1 applied).
std::vector<Vec2> holePointsInLinerFrame(const LinerHole& h);

// Closest points between two segments; returns the squared distance.
double segSegClosestPoints(const Vec2& a, const Vec2& b, const Vec2& c, const Vec2& d,
                           Vec2& pAB, Vec2& pCD);

ComboResult evaluateLinerComboNative(const LinerCorpus& corpus, const LinerIndexSet& index,
                                     uint32_t holeIdx, const std::vector<Vec2>& holeFrame,
                                     uint32_t linerIdx);
ComboResult evaluateLinerComboReference(const LinerCorpus& corpus,
                                        const std::vector<std::vector<Vec2>>& linerPts,
                                        uint32_t holeIdx, const std::vector<Vec2>& holeFrame,
                                        uint32_t linerIdx);

// Batch driver: evaluates every hole x catalog liner combo. The native engine
// always runs an extra single-thread timing pass for the speedup contract.
LinerBatchOutput runLinerBatch(const LinerCorpus& corpus, const std::string& engine,
                               uint32_t threads);

// 装配签: one tag per hole whose two grade-matched combos (左右对调) both pass.
std::vector<LinerTag> issueLinerTags(const LinerCorpus& corpus,
                                     const std::vector<ComboResult>& results);
// Holes with at least one 露底 combo: must be intercepted and returned.
std::vector<uint32_t> interceptedHoles(const LinerCorpus& corpus,
                                       const std::vector<ComboResult>& results);

std::string linerResultsToJson(const LinerCorpus& corpus,
                               const std::vector<ComboResult>& results,
                               const std::string& engine, const LinerPerf& perf);
std::string linerTagsToJson(const LinerCorpus& corpus, const std::vector<LinerTag>& tags,
                            const std::vector<uint32_t>& intercepted);

// JSON readers shared by the recall/cross-check app and the viewer gallery.
std::vector<ComboResult> readLinerResultsJson(const std::string& path);
std::vector<LinerTag> readLinerTagsJson(const std::string& path);

}  // namespace nest
