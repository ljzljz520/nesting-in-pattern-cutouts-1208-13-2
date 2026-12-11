#include "nest/solver.h"

#include "nest/json_writer.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace nest {

// Production coordinates are quantized to 1 um (QSCALE=1000) and hole edges are
// dense polylines whose central-tangent seating frame differs from each chord
// by a few microns even at the full 3M-edge density. The fit predicate keeps a
// 2 um numerical/sampling margin; genuinely blocked geometry (tangencies,
// islands, gaps narrower than the piece) still fails containment or clearance.
constexpr double FIT_EPS_MM = 2e-3;

bool pieceContained(const Pattern& pat, uint32_t holeContour,
                    const std::vector<Vec2>& world, const PatternIndex* indexed) {
    if (holeContour >= pat.contours.size()) return false;
    const Contour& hole = pat.contours[holeContour];
    for (const Vec2& v : world) {
        bool inHole = indexed ? indexed->pointInContourIndexed(v, holeContour)
                              : pointInContour(v, hole);
        if (!inHole) return false;
    }
    for (uint32_t c = 0; c < pat.contours.size(); ++c) {
        if (pat.contours[c].role != ROLE_ISLAND) continue;
        for (const Vec2& v : world) {
            bool inIsland = indexed ? indexed->pointInContourIndexed(v, c)
                                     : pointInContour(v, pat.contours[c]);
            if (inIsland) return false;
        }
    }
    return true;
}

TrialResult evaluateNative(const Dataset& ds, const NativeIndexSet& index, const Trial& t) {
    TrialResult r;
    r.id = t.id;
    const Pattern& pat = ds.patterns[t.pattern];
    const Piece& piece = ds.pieces[t.piece];
    std::vector<Vec2> w = transformedPiece(piece, t.pose);

    const PatternIndex& pi = index.byPattern[t.pattern];
    r.contained = pieceContained(pat, t.holeContour, w, &pi);

    double bestD2 = std::numeric_limits<double>::infinity();
    uint32_t bestEdge = UINT32_MAX;
    int pw = static_cast<int>(w.size());
    for (int i = 0; i < pw; ++i)
        pi.nearestSegment(w[i], w[(i + 1) % pw], bestD2, bestEdge);

    r.clearance = std::sqrt(bestD2);
    r.nearEdge = bestEdge;
    if (bestEdge != UINT32_MAX) {
        r.nearContour = pi.contourOfEdge(bestEdge);
        r.nearEdgeIndex = pi.localIndexOfEdge(bestEdge);
    }
    r.fit = r.contained && r.clearance + FIT_EPS_MM >= t.required;
    return r;
}

TrialResult evaluateReference(const Dataset& ds, const Trial& t) {
    TrialResult r;
    r.id = t.id;
    const Pattern& pat = ds.patterns[t.pattern];
    const Piece& piece = ds.pieces[t.piece];
    std::vector<Vec2> w = transformedPiece(piece, t.pose);

    r.contained = pieceContained(pat, t.holeContour, w, nullptr);

    double bestD2 = std::numeric_limits<double>::infinity();
    uint32_t bestEdge = UINT32_MAX;
    uint32_t gid = 0;
    int pw = static_cast<int>(w.size());
    for (uint32_t c = 0; c < pat.contours.size(); ++c) {
        const Contour& co = pat.contours[c];
        int n = co.pointCount();
        for (int i = 0; i < n; ++i) {
            Vec2 ea = co.at(i);
            Vec2 eb = co.at(i + 1 >= n ? 0 : i + 1);
            for (int j = 0; j < pw; ++j) {
                Vec2 pa = w[j];
                Vec2 pb = w[(j + 1) % pw];
                double d2 = segSegDist2(pa, pb, ea, eb);
                if (d2 < bestD2) {
                    bestD2 = d2;
                    bestEdge = gid;
                    r.nearContour = c;
                    r.nearEdgeIndex = static_cast<uint32_t>(i);
                }
            }
            ++gid;
        }
    }
    r.clearance = std::sqrt(bestD2);
    r.nearEdge = bestEdge;
    r.fit = r.contained && r.clearance + FIT_EPS_MM >= t.required;
    return r;
}

std::vector<Selection> buildSelections(const Dataset& ds,
                                       const std::vector<TrialResult>& results) {
    std::vector<std::vector<uint32_t>> bySlot(ds.slots.size());
    for (const Trial& t : ds.trials) bySlot[t.slot].push_back(t.id);

    std::vector<Selection> sels(ds.slots.size());
    for (const Slot& s : ds.slots) {
        Selection& sel = sels[s.id];
        sel.slot = s.id;
        sel.pattern = s.pattern;
        uint32_t bestPiece = UINT32_MAX;
        double bestArea = -1.0;
        double bestClear = 0.0;
        uint32_t fitCount = 0;
        for (uint32_t tid : bySlot[s.id]) {
            if (tid >= results.size()) continue;
            const TrialResult& rr = results[tid];
            const Trial& t = ds.trials[tid];
            if (!rr.fit) continue;
            ++fitCount;
            double area = ds.pieces[t.piece].area;
            if (bestPiece == UINT32_MAX || area > bestArea + 1e-12 ||
                (std::fabs(area - bestArea) <= 1e-12 && t.piece < bestPiece)) {
                bestPiece = t.piece;
                bestArea = area;
                bestClear = rr.clearance;
            }
        }
        sel.fitCount = fitCount;
        if (bestPiece != UINT32_MAX) {
            sel.selected = true;
            sel.piece = bestPiece;
            sel.pieceId = ds.pieces[bestPiece].id;
            sel.clearance = bestClear;
        }
    }
    return sels;
}

std::string resultsToJson(const Dataset& ds, const SolveOutput& out) {
    JsonWriter j;
    j.beginObject();
    j.key("schema").string("nest-results/1");
    j.key("engine").string(out.engine);
    j.key("counts").beginObject();
    j.key("patterns").integer(static_cast<int64_t>(ds.patterns.size()));
    j.key("edges").integer(static_cast<int64_t>(ds.edgeTotal()));
    j.key("pieces").integer(static_cast<int64_t>(ds.pieces.size()));
    j.key("slots").integer(static_cast<int64_t>(ds.slots.size()));
    j.key("trials").integer(static_cast<int64_t>(ds.trials.size()));
    j.endObject();
    j.key("perf").beginObject();
    j.key("load_ms").number(out.perf.loadMs, 6);
    j.key("index_build_ms").number(out.perf.indexBuildMs, 6);
    j.key("eval_ms").number(out.perf.evalMs, 6);
    j.key("json_ms").number(out.perf.jsonMs, 6);
    j.key("total_ms").number(out.perf.totalMs, 6);
    j.key("peak_rss_mib").number(out.perf.peakRssMib, 3);
    j.key("index_bytes").integer(static_cast<int64_t>(out.perf.indexBytes));
    j.key("threads").integer(static_cast<int64_t>(out.perf.threads));
    j.endObject();

    j.key("trials").beginArray();
    for (const TrialResult& r : out.results) {
        if (r.id >= ds.trials.size()) continue;
        const Trial& t = ds.trials[r.id];
        j.beginObject();
        j.key("id").integer(r.id);
        j.key("slot").integer(t.slot);
        j.key("pattern").integer(t.pattern);
        j.key("piece").integer(t.piece);
        j.key("piece_id").string(ds.pieces[t.piece].id);
        j.key("required_mm").number(t.required, 6);
        j.key("clearance_mm").number(r.clearance, 12);
        j.key("contained").boolean(r.contained);
        j.key("fit").boolean(r.fit);
        j.key("near_edge").integer(static_cast<int64_t>(r.nearEdge == UINT32_MAX ? -1 : r.nearEdge));
        j.key("near_contour").integer(static_cast<int64_t>(r.nearContour == UINT32_MAX ? -1 : r.nearContour));
        j.key("near_edge_index").integer(static_cast<int64_t>(r.nearEdgeIndex == UINT32_MAX ? -1 : r.nearEdgeIndex));
        j.endObject();
    }
    j.endArray();

    j.key("selections").beginArray();
    for (const Selection& s : out.selections) {
        j.beginObject();
        j.key("slot").integer(s.slot);
        j.key("pattern").integer(s.pattern);
        j.key("selected").boolean(s.selected);
        j.key("piece").integer(static_cast<int64_t>(s.piece == UINT32_MAX ? -1 : s.piece));
        j.key("piece_id").string(s.pieceId);
        j.key("clearance_mm").number(s.clearance, 12);
        j.key("fit_count").integer(s.fitCount);
        j.endObject();
    }
    j.endArray();
    j.endObject();
    return j.take();
}

}  // namespace nest
