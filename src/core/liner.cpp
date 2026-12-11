#include "nest/liner.h"

#include "nest/io.h"
#include "nest/json_parse.h"
#include "nest/json_writer.h"

#include <algorithm>
#include <chrono>
#include <climits>
#include <cmath>
#include <functional>
#include <limits>
#include <thread>

namespace nest {

namespace {

constexpr int LINER_LEAF_SIZE = 12;
constexpr double EXPOSED_EPS2 = 1e-12;  // mm^2: touching edges count as exposed

double nowMs() {
    using namespace std::chrono;
    return duration<double, std::milli>(steady_clock::now().time_since_epoch()).count();
}

}  // namespace

const char* linerVerdictName(uint32_t v) {
    switch (v) {
        case VERDICT_OK: return "ok";
        case VERDICT_GRADE_MISMATCH: return "grade-mismatch";
        case VERDICT_EXPOSED: return "exposed";
        case VERDICT_OVERLAP_SHORT: return "overlap-short";
        default: return "unknown";
    }
}

std::vector<Vec2> decodeContour(const Contour& c) {
    std::vector<Vec2> v;
    int n = c.pointCount();
    v.reserve(n);
    for (int i = 0; i < n; ++i) v.push_back(c.at(i));
    return v;
}

Pose inversePose(const Pose& p) {
    double c = std::cos(p.angle), s = std::sin(p.angle);
    Pose inv;
    inv.angle = -p.angle;
    inv.x = -c * p.x - s * p.y;
    inv.y = s * p.x - c * p.y;
    return inv;
}

std::vector<Vec2> holePointsInLinerFrame(const LinerHole& h) {
    std::vector<Vec2> v = decodeContour(h.outline);
    Pose inv = inversePose(h.jitter);
    for (Vec2& p : v) p = transformPoint(inv, p);
    return v;
}

// ---------------------------------------------------------------------------
// ContourBvh
// ---------------------------------------------------------------------------

void ContourBvh::build(const std::vector<Vec2>& p) {
    pts = p;
    uint32_t n = static_cast<uint32_t>(pts.size());
    order.resize(n);
    for (uint32_t i = 0; i < n; ++i) order[i] = i;
    nodes.clear();
    nodes.reserve(2 * (n / LINER_LEAF_SIZE + 1) + 16);

    auto edgeA = [&](uint32_t e) { return pts[e]; };
    auto edgeB = [&](uint32_t e) { return pts[(e + 1) % n]; };

    std::function<int32_t(int, int)> buildRange = [&](int lo, int hi) -> int32_t {
        double x0 = 1e300, y0 = 1e300, x1 = -1e300, y1 = -1e300;
        for (int k = lo; k < hi; ++k) {
            Vec2 a = edgeA(order[k]), b = edgeB(order[k]);
            x0 = std::min(x0, std::min(a.x, b.x));
            x1 = std::max(x1, std::max(a.x, b.x));
            y0 = std::min(y0, std::min(a.y, b.y));
            y1 = std::max(y1, std::max(a.y, b.y));
        }
        Node node;
        node.minx = x0; node.miny = y0; node.maxx = x1; node.maxy = y1;
        int32_t idx = static_cast<int32_t>(nodes.size());
        nodes.push_back(node);
        if (hi - lo <= LINER_LEAF_SIZE) {
            nodes[idx].c0 = -static_cast<int32_t>(lo + 1);
            nodes[idx].c1 = static_cast<int32_t>(hi - lo);
            return idx;
        }
        bool splitX = (x1 - x0) >= (y1 - y0);
        auto center = [&](uint32_t e) {
            Vec2 a = edgeA(e), b = edgeB(e);
            return splitX ? (a.x + b.x) : (a.y + b.y);
        };
        int mid = (lo + hi) / 2;
        std::nth_element(order.begin() + lo, order.begin() + mid, order.begin() + hi,
                         [&](uint32_t a, uint32_t b) { return center(a) < center(b); });
        int32_t lc = buildRange(lo, mid);
        int32_t rc = buildRange(mid, hi);
        nodes[idx].c0 = lc;
        nodes[idx].c1 = rc;
        return idx;
    };

    if (n > 0) buildRange(0, static_cast<int>(n));
    bytes = nodes.capacity() * sizeof(Node) + order.capacity() * sizeof(uint32_t) +
            pts.capacity() * sizeof(Vec2);
}

void ContourBvh::nearestSegment(const Vec2& a, const Vec2& b,
                                double& bestD2, uint32_t& bestEdge) const {
    uint32_t n = static_cast<uint32_t>(pts.size());
    double qx0 = std::min(a.x, b.x), qx1 = std::max(a.x, b.x);
    double qy0 = std::min(a.y, b.y), qy1 = std::max(a.y, b.y);
    thread_local std::vector<int32_t> stk;
    stk.clear();
    stk.reserve(64);
    stk.push_back(0);
    while (!stk.empty()) {
        int32_t ni = stk.back();
        stk.pop_back();
        const Node& nd = nodes[ni];
        double gx = std::max({nd.minx - qx1, qx0 - nd.maxx, 0.0});
        double gy = std::max({nd.miny - qy1, qy0 - nd.maxy, 0.0});
        double lb2 = gx * gx + gy * gy;
        if (lb2 > bestD2) continue;  // keep == so the lowest-edge tie-break stays exact
        if (nd.c0 < 0) {
            int start = -nd.c0 - 1;
            int count = nd.c1;
            for (int k = 0; k < count; ++k) {
                uint32_t eid = order[start + k];
                double d2 = segSegDist2(a, b, pts[eid], pts[(eid + 1) % n]);
                if (d2 < bestD2 || (d2 == bestD2 && eid < bestEdge)) {
                    bestD2 = d2;
                    bestEdge = eid;
                }
            }
        } else {
            stk.push_back(nd.c0);
            stk.push_back(nd.c1);
        }
    }
}

bool ContourBvh::pointInside(const Vec2& p) const {
    uint32_t n = static_cast<uint32_t>(pts.size());
    bool inside = false;
    double px = p.x, py = p.y;
    thread_local std::vector<int32_t> stk;
    stk.clear();
    stk.reserve(64);
    stk.push_back(0);
    while (!stk.empty()) {
        int32_t ni = stk.back();
        stk.pop_back();
        const Node& nd = nodes[ni];
        if (py < nd.miny || py > nd.maxy || nd.maxx < px) continue;
        if (nd.c0 < 0) {
            int start = -nd.c0 - 1;
            int count = nd.c1;
            for (int k = 0; k < count; ++k) {
                uint32_t eid = order[start + k];
                Vec2 a = pts[eid], b = pts[(eid + 1) % n];
                if ((a.y > py) != (b.y > py)) {
                    double xint = a.x + (py - a.y) * (b.x - a.x) / (b.y - a.y);
                    if (xint > px) inside = !inside;
                }
            }
        } else {
            stk.push_back(nd.c0);
            stk.push_back(nd.c1);
        }
    }
    return inside;
}

void LinerIndexSet::build(const LinerCorpus& corpus) {
    byLiner.resize(corpus.liners.size());
    for (size_t i = 0; i < corpus.liners.size(); ++i)
        byLiner[i].build(decodeContour(corpus.liners[i].outline));
}

uint64_t LinerIndexSet::indexBytes() const {
    uint64_t total = 0;
    for (const auto& b : byLiner) total += b.bytes;
    return total;
}

// ---------------------------------------------------------------------------
// Closest points between two segments (deterministic candidate order).
// ---------------------------------------------------------------------------

double segSegClosestPoints(const Vec2& a, const Vec2& b, const Vec2& c, const Vec2& d,
                           Vec2& pAB, Vec2& pCD) {
    if (segmentsIntersect(a, b, c, d)) {
        Vec2 r = b - a, s = d - c;
        double den = cross(r, s);
        if (std::fabs(den) > 1e-24) {
            double t = cross(c - a, s) / den;
            t = std::max(0.0, std::min(1.0, t));
            pAB = a + r * t;
            pCD = pAB;
        } else {
            pAB = a;
            pCD = a;
        }
        return 0.0;
    }
    double best = std::numeric_limits<double>::infinity();
    auto proj = [](const Vec2& p, const Vec2& u, const Vec2& v) {
        Vec2 uv = v - u;
        double l2 = norm2(uv);
        double t = l2 > 1e-24 ? dot(p - u, uv) / l2 : 0.0;
        t = std::max(0.0, std::min(1.0, t));
        return u + uv * t;
    };
    Vec2 q;
    q = proj(a, c, d);
    best = norm2(a - q); pAB = a; pCD = q;
    q = proj(b, c, d);
    if (norm2(b - q) < best) { best = norm2(b - q); pAB = b; pCD = q; }
    q = proj(c, a, b);
    if (norm2(c - q) < best) { best = norm2(c - q); pAB = q; pCD = c; }
    q = proj(d, a, b);
    if (norm2(d - q) < best) { best = norm2(d - q); pAB = q; pCD = d; }
    return best;
}

// ---------------------------------------------------------------------------
// Combo evaluation. Both engines share the same post-processing so verdicts
// and reported points are computed by identical arithmetic.
// ---------------------------------------------------------------------------

namespace {

struct ScanOutcome {
    bool covered = true;
    bool hasExposure = false;
    uint32_t exposedVtx = 0;
    double exposedD2 = 0.0;
    double bestD2 = std::numeric_limits<double>::infinity();
    uint32_t bestHoleEdge = UINT32_MAX;
    uint32_t bestLinerEdge = UINT32_MAX;
};

ComboResult finishCombo(const LinerCorpus& corpus, uint32_t holeIdx, uint32_t linerIdx,
                        const std::vector<Vec2>& holeFrame, const std::vector<Vec2>& linerPts,
                        const ScanOutcome& sc) {
    const LinerHole& h = corpus.holes[holeIdx];
    ComboResult r;
    r.id = holeIdx * LINER_CATALOG_SIZE + linerIdx;
    r.hole = holeIdx;
    r.liner = linerIdx;
    r.covered = sc.covered;
    r.overlap = std::sqrt(sc.bestD2);
    r.holeEdge = sc.bestHoleEdge;
    r.linerEdge = sc.bestLinerEdge;

    bool touching = sc.bestD2 <= EXPOSED_EPS2;
    if (!sc.covered || touching) {
        r.verdict = VERDICT_EXPOSED;
    } else if (r.overlap + LINER_FIT_EPS_MM >= h.required) {
        r.verdict = VERDICT_OK;
    } else {
        r.verdict = VERDICT_OVERLAP_SHORT;
    }

    if (sc.bestHoleEdge != UINT32_MAX) {
        uint32_t n = static_cast<uint32_t>(holeFrame.size());
        uint32_t m = static_cast<uint32_t>(linerPts.size());
        Vec2 pH, pL;
        segSegClosestPoints(holeFrame[sc.bestHoleEdge], holeFrame[(sc.bestHoleEdge + 1) % n],
                            linerPts[sc.bestLinerEdge], linerPts[(sc.bestLinerEdge + 1) % m],
                            pH, pL);
        Vec2 hw = transformPoint(h.jitter, pH);
        Vec2 lw = transformPoint(h.jitter, pL);
        r.hx = hw.x; r.hy = hw.y;
        r.lx = lw.x; r.ly = lw.y;
    }
    if (sc.hasExposure) {
        r.hasExposure = true;
        r.exposedDepth = std::sqrt(sc.exposedD2);
        Vec2 ew = transformPoint(h.jitter, holeFrame[sc.exposedVtx]);
        r.exposedX = ew.x;
        r.exposedY = ew.y;
    }
    return r;
}

}  // namespace

ComboResult evaluateLinerComboNative(const LinerCorpus& corpus, const LinerIndexSet& index,
                                     uint32_t holeIdx, const std::vector<Vec2>& holeFrame,
                                     uint32_t linerIdx) {
    const LinerHole& h = corpus.holes[holeIdx];
    const Liner& ln = corpus.liners[linerIdx];
    ComboResult r;
    r.id = holeIdx * LINER_CATALOG_SIZE + linerIdx;
    r.hole = holeIdx;
    r.liner = linerIdx;
    if (h.grade != ln.grade) {
        r.verdict = VERDICT_GRADE_MISMATCH;
        return r;
    }

    const ContourBvh& bvh = index.byLiner[linerIdx];
    ScanOutcome sc;
    uint32_t n = static_cast<uint32_t>(holeFrame.size());

    for (uint32_t i = 0; i < n; ++i) {
        if (bvh.pointInside(holeFrame[i])) continue;
        sc.covered = false;
        double d2 = std::numeric_limits<double>::infinity();
        uint32_t e = UINT32_MAX;
        bvh.nearestSegment(holeFrame[i], holeFrame[i], d2, e);
        if (!sc.hasExposure || d2 > sc.exposedD2) {
            sc.hasExposure = true;
            sc.exposedD2 = d2;
            sc.exposedVtx = i;
        }
    }
    for (uint32_t i = 0; i < n; ++i) {
        double d2 = sc.bestD2;
        uint32_t e = sc.bestLinerEdge;
        bvh.nearestSegment(holeFrame[i], holeFrame[(i + 1) % n], d2, e);
        if (d2 < sc.bestD2 ||
            (d2 == sc.bestD2 && (i < sc.bestHoleEdge ||
             (i == sc.bestHoleEdge && e < sc.bestLinerEdge)))) {
            sc.bestD2 = d2;
            sc.bestHoleEdge = i;
            sc.bestLinerEdge = e;
        }
    }
    return finishCombo(corpus, holeIdx, linerIdx, holeFrame, bvh.pts, sc);
}

ComboResult evaluateLinerComboReference(const LinerCorpus& corpus,
                                        const std::vector<std::vector<Vec2>>& linerPts,
                                        uint32_t holeIdx, const std::vector<Vec2>& holeFrame,
                                        uint32_t linerIdx) {
    const LinerHole& h = corpus.holes[holeIdx];
    const Liner& ln = corpus.liners[linerIdx];
    ComboResult r;
    r.id = holeIdx * LINER_CATALOG_SIZE + linerIdx;
    r.hole = holeIdx;
    r.liner = linerIdx;
    if (h.grade != ln.grade) {
        r.verdict = VERDICT_GRADE_MISMATCH;
        return r;
    }

    const std::vector<Vec2>& lp = linerPts[linerIdx];
    uint32_t n = static_cast<uint32_t>(holeFrame.size());
    uint32_t m = static_cast<uint32_t>(lp.size());
    ScanOutcome sc;

    for (uint32_t i = 0; i < n; ++i) {
        if (pointInPolygon(holeFrame[i], lp)) continue;
        sc.covered = false;
        double d2 = std::numeric_limits<double>::infinity();
        for (uint32_t j = 0; j < m; ++j)
            d2 = std::min(d2, pointSegDist2(holeFrame[i], lp[j], lp[(j + 1) % m]));
        if (!sc.hasExposure || d2 > sc.exposedD2) {
            sc.hasExposure = true;
            sc.exposedD2 = d2;
            sc.exposedVtx = i;
        }
    }
    for (uint32_t i = 0; i < n; ++i) {
        Vec2 pa = holeFrame[i], pb = holeFrame[(i + 1) % n];
        for (uint32_t j = 0; j < m; ++j) {
            double d2 = segSegDist2(pa, pb, lp[j], lp[(j + 1) % m]);
            if (d2 < sc.bestD2 ||
                (d2 == sc.bestD2 && (i < sc.bestHoleEdge ||
                 (i == sc.bestHoleEdge && j < sc.bestLinerEdge)))) {
                sc.bestD2 = d2;
                sc.bestHoleEdge = i;
                sc.bestLinerEdge = j;
            }
        }
    }
    return finishCombo(corpus, holeIdx, linerIdx, holeFrame, lp, sc);
}

// ---------------------------------------------------------------------------
// Batch driver
// ---------------------------------------------------------------------------

namespace {

void runPass(const LinerCorpus& corpus, const std::string& engine,
             const LinerIndexSet* index, const std::vector<std::vector<Vec2>>& linerPts,
             uint32_t threads, std::vector<ComboResult>& results) {
    uint32_t holeCount = static_cast<uint32_t>(corpus.holes.size());
    uint32_t linerCount = static_cast<uint32_t>(corpus.liners.size());
    auto chunk = [&](uint32_t h0, uint32_t h1) {
        for (uint32_t hi = h0; hi < h1; ++hi) {
            std::vector<Vec2> frame = holePointsInLinerFrame(corpus.holes[hi]);
            for (uint32_t li = 0; li < linerCount; ++li) {
                ComboResult r = (engine == "native")
                    ? evaluateLinerComboNative(corpus, *index, hi, frame, li)
                    : evaluateLinerComboReference(corpus, linerPts, hi, frame, li);
                results[r.id] = r;
            }
        }
    };
    if (threads <= 1) {
        chunk(0, holeCount);
        return;
    }
    std::vector<std::thread> pool;
    pool.reserve(threads);
    uint32_t per = (holeCount + threads - 1) / threads;
    for (uint32_t t = 0; t < threads; ++t) {
        uint32_t h0 = t * per;
        uint32_t h1 = std::min(holeCount, h0 + per);
        if (h0 >= h1) break;
        pool.emplace_back(chunk, h0, h1);
    }
    for (auto& th : pool) th.join();
}

}  // namespace

LinerBatchOutput runLinerBatch(const LinerCorpus& corpus, const std::string& engine,
                               uint32_t threads) {
    LinerBatchOutput out;
    double t0 = nowMs();

    LinerIndexSet index;
    std::vector<std::vector<Vec2>> linerPts(corpus.liners.size());
    for (size_t i = 0; i < corpus.liners.size(); ++i)
        linerPts[i] = decodeContour(corpus.liners[i].outline);
    if (engine == "native") index.build(corpus);
    double t1 = nowMs();

    out.results.resize(static_cast<size_t>(corpus.comboCount()));
    uint32_t tThreads = engine == "native" ? std::max(1u, threads) : 1u;

    if (engine == "native" && tThreads > 1) {
        // Contract timing: single-thread pass first (results identical), then
        // the production multi-thread pass.
        std::vector<ComboResult> scratch(out.results.size());
        runPass(corpus, engine, &index, linerPts, 1, scratch);
        double t1t = nowMs();
        runPass(corpus, engine, &index, linerPts, tThreads, out.results);
        double t2 = nowMs();
        out.perf.eval1tMs = t1t - t1;
        out.perf.evalMs = t2 - t1t;
    } else {
        runPass(corpus, engine, &index, linerPts, tThreads, out.results);
        double t2 = nowMs();
        out.perf.evalMs = t2 - t1;
        out.perf.eval1tMs = out.perf.evalMs;
    }

    out.perf.indexMs = t1 - t0;
    out.perf.threads = tThreads;
    out.perf.indexBytes = engine == "native" ? index.indexBytes() : 0;
    out.perf.peakRssMib = peakRssMib();
    out.perf.totalMs = nowMs() - t0;
    return out;
}

// ---------------------------------------------------------------------------
// Tags (装配签) and interception
// ---------------------------------------------------------------------------

std::vector<LinerTag> issueLinerTags(const LinerCorpus& corpus,
                                     const std::vector<ComboResult>& results) {
    std::vector<LinerTag> tags;
    for (const LinerHole& h : corpus.holes) {
        uint32_t liL = (h.grade - 1) * 2 + SIDE_L;
        uint32_t liR = (h.grade - 1) * 2 + SIDE_R;
        const ComboResult& rL = results[h.index * LINER_CATALOG_SIZE + liL];
        const ComboResult& rR = results[h.index * LINER_CATALOG_SIZE + liR];
        if (rL.verdict != VERDICT_OK || rR.verdict != VERDICT_OK) continue;
        uint32_t planned = (h.grade - 1) * 2 + h.plannedSide;
        const ComboResult& rp = results[h.index * LINER_CATALOG_SIZE + planned];
        LinerTag t;
        char buf[24];
        std::snprintf(buf, sizeof(buf), "AT%06u", h.index + 1);
        t.tagId = buf;
        t.hole = h.index;
        t.holeId = h.id;
        t.liner = planned;
        t.linerId = corpus.liners[planned].id;
        t.grade = h.grade;
        t.side = h.plannedSide;
        t.overlap = rp.overlap;
        t.required = h.required;
        t.holeEdge = rp.holeEdge;
        t.hx = rp.hx;
        t.hy = rp.hy;
        tags.push_back(t);
    }
    return tags;
}

std::vector<uint32_t> interceptedHoles(const LinerCorpus& corpus,
                                       const std::vector<ComboResult>& results) {
    std::vector<uint32_t> out;
    for (const LinerHole& h : corpus.holes) {
        uint32_t liL = (h.grade - 1) * 2 + SIDE_L;
        uint32_t liR = (h.grade - 1) * 2 + SIDE_R;
        const ComboResult& rL = results[h.index * LINER_CATALOG_SIZE + liL];
        const ComboResult& rR = results[h.index * LINER_CATALOG_SIZE + liR];
        if (rL.verdict == VERDICT_EXPOSED || rR.verdict == VERDICT_EXPOSED)
            out.push_back(h.index);
    }
    return out;
}

// ---------------------------------------------------------------------------
// JSON serialization
// ---------------------------------------------------------------------------

std::string linerResultsToJson(const LinerCorpus& corpus,
                               const std::vector<ComboResult>& results,
                               const std::string& engine, const LinerPerf& perf) {
    uint64_t nOk = 0, nMismatch = 0, nExposed = 0, nShort = 0;
    for (const ComboResult& r : results) {
        switch (r.verdict) {
            case VERDICT_OK: ++nOk; break;
            case VERDICT_GRADE_MISMATCH: ++nMismatch; break;
            case VERDICT_EXPOSED: ++nExposed; break;
            default: ++nShort; break;
        }
    }

    JsonWriter j;
    j.beginObject();
    j.key("schema").string("nest-liner/1");
    j.key("engine").string(engine);
    j.key("counts").beginObject();
    j.key("holes").integer(static_cast<int64_t>(corpus.holes.size()));
    j.key("liners").integer(static_cast<int64_t>(corpus.liners.size()));
    j.key("grades").integer(LINER_GRADE_COUNT);
    j.key("combos").integer(static_cast<int64_t>(results.size()));
    j.key("geometric_combos").integer(static_cast<int64_t>(nOk + nExposed + nShort));
    j.key("ok").integer(static_cast<int64_t>(nOk));
    j.key("grade_mismatch").integer(static_cast<int64_t>(nMismatch));
    j.key("exposed").integer(static_cast<int64_t>(nExposed));
    j.key("overlap_short").integer(static_cast<int64_t>(nShort));
    j.endObject();
    j.key("perf").beginObject();
    j.key("load_ms").number(perf.loadMs, 6);
    j.key("index_ms").number(perf.indexMs, 6);
    j.key("eval_ms").number(perf.evalMs, 6);
    j.key("eval_1t_ms").number(perf.eval1tMs, 6);
    j.key("total_ms").number(perf.totalMs, 6);
    j.key("peak_rss_mib").number(perf.peakRssMib, 3);
    j.key("index_bytes").integer(static_cast<int64_t>(perf.indexBytes));
    j.key("threads").integer(perf.threads);
    j.endObject();

    j.key("combos").beginArray();
    for (const ComboResult& r : results) {
        const LinerHole& h = corpus.holes[r.hole];
        const Liner& ln = corpus.liners[r.liner];
        j.beginObject();
        j.key("id").integer(r.id);
        j.key("hole").integer(r.hole);
        j.key("hole_id").string(h.id);
        j.key("liner").integer(r.liner);
        j.key("liner_id").string(ln.id);
        j.key("grade").integer(ln.grade);
        j.key("side").string(ln.side == SIDE_L ? "L" : "R");
        j.key("verdict").string(linerVerdictName(r.verdict));
        if (r.verdict != VERDICT_GRADE_MISMATCH) {
            j.key("covered").boolean(r.covered);
            j.key("overlap_mm").number(r.overlap, 12);
            j.key("required_mm").number(h.required, 6);
            j.key("hole_edge").integer(static_cast<int64_t>(r.holeEdge));
            j.key("liner_edge").integer(static_cast<int64_t>(r.linerEdge));
            j.key("hx").number(r.hx, 6);
            j.key("hy").number(r.hy, 6);
            j.key("lx").number(r.lx, 6);
            j.key("ly").number(r.ly, 6);
            if (r.hasExposure) {
                j.key("exposed_x").number(r.exposedX, 6);
                j.key("exposed_y").number(r.exposedY, 6);
                j.key("exposed_depth_mm").number(r.exposedDepth, 6);
            }
        }
        j.endObject();
    }
    j.endArray();
    j.endObject();
    return j.take();
}

std::string linerTagsToJson(const LinerCorpus& corpus, const std::vector<LinerTag>& tags,
                            const std::vector<uint32_t>& intercepted) {
    JsonWriter j;
    j.beginObject();
    j.key("schema").string("nest-liner-tags/1");
    j.key("summary").beginObject();
    j.key("holes").integer(static_cast<int64_t>(corpus.holes.size()));
    j.key("combos").integer(static_cast<int64_t>(corpus.comboCount()));
    j.key("tags").integer(static_cast<int64_t>(tags.size()));
    j.key("intercepted").integer(static_cast<int64_t>(intercepted.size()));
    j.endObject();

    j.key("intercepted_list").beginArray();
    for (uint32_t hi : intercepted) {
        const LinerHole& h = corpus.holes[hi];
        j.beginObject();
        j.key("hole").integer(hi);
        j.key("hole_id").string(h.id);
        j.key("grade").integer(h.grade);
        j.key("reason").string("exposed");
        j.endObject();
    }
    j.endArray();

    j.key("tags").beginArray();
    for (const LinerTag& t : tags) {
        j.beginObject();
        j.key("tag_id").string(t.tagId);
        j.key("hole").integer(t.hole);
        j.key("hole_id").string(t.holeId);
        j.key("liner").integer(t.liner);
        j.key("liner_id").string(t.linerId);
        j.key("grade").integer(t.grade);
        j.key("side").string(t.side == SIDE_L ? "L" : "R");
        j.key("overlap_mm").number(t.overlap, 12);
        j.key("required_mm").number(t.required, 6);
        j.key("hole_edge").integer(static_cast<int64_t>(t.holeEdge));
        j.key("hx").number(t.hx, 6);
        j.key("hy").number(t.hy, 6);
        j.endObject();
    }
    j.endArray();
    j.endObject();
    return j.take();
}

// ---------------------------------------------------------------------------
// JSON readers
// ---------------------------------------------------------------------------

namespace {

ComboResult comboFromJson(const JVal& v) {
    ComboResult r;
    r.id = static_cast<uint32_t>(v.at("id").asInt());
    r.hole = static_cast<uint32_t>(v.at("hole").asInt());
    r.liner = static_cast<uint32_t>(v.at("liner").asInt());
    std::string verdict = v.at("verdict").asStr();
    r.verdict = verdict == "ok" ? VERDICT_OK
              : verdict == "exposed" ? VERDICT_EXPOSED
              : verdict == "overlap-short" ? VERDICT_OVERLAP_SHORT
              : VERDICT_GRADE_MISMATCH;
    if (const JVal* c = v.find("covered")) r.covered = c->asBool();
    if (const JVal* c = v.find("overlap_mm")) r.overlap = c->asNum();
    if (const JVal* c = v.find("hole_edge")) r.holeEdge = static_cast<uint32_t>(c->asInt());
    if (const JVal* c = v.find("liner_edge")) r.linerEdge = static_cast<uint32_t>(c->asInt());
    if (const JVal* c = v.find("hx")) r.hx = c->asNum();
    if (const JVal* c = v.find("hy")) r.hy = c->asNum();
    if (const JVal* c = v.find("lx")) r.lx = c->asNum();
    if (const JVal* c = v.find("ly")) r.ly = c->asNum();
    if (const JVal* c = v.find("exposed_x")) {
        r.hasExposure = true;
        r.exposedX = c->asNum();
        r.exposedY = v.at("exposed_y").asNum();
        r.exposedDepth = v.at("exposed_depth_mm").asNum();
    }
    return r;
}

}  // namespace

std::vector<ComboResult> readLinerResultsJson(const std::string& path) {
    JVal root = parseJson(readTextFile(path));
    std::vector<ComboResult> out;
    out.reserve(root.at("combos").arr.size());
    for (const JVal& v : root.at("combos").arr) out.push_back(comboFromJson(v));
    return out;
}

std::vector<LinerTag> readLinerTagsJson(const std::string& path) {
    JVal root = parseJson(readTextFile(path));
    std::vector<LinerTag> out;
    for (const JVal& v : root.at("tags").arr) {
        LinerTag t;
        t.tagId = v.at("tag_id").asStr();
        t.hole = static_cast<uint32_t>(v.at("hole").asInt());
        t.holeId = v.at("hole_id").asStr();
        t.liner = static_cast<uint32_t>(v.at("liner").asInt());
        t.linerId = v.at("liner_id").asStr();
        t.grade = static_cast<uint32_t>(v.at("grade").asInt());
        t.side = v.at("side").asStr() == "R" ? SIDE_R : SIDE_L;
        t.overlap = v.at("overlap_mm").asNum();
        t.required = v.at("required_mm").asNum();
        t.holeEdge = static_cast<uint32_t>(v.at("hole_edge").asInt());
        t.hx = v.at("hx").asNum();
        t.hy = v.at("hy").asNum();
        out.push_back(t);
    }
    return out;
}

}  // namespace nest
