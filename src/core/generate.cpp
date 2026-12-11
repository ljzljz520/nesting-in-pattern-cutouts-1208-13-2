#include "nest/generate.h"

#include "nest/model.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <functional>
#include <numeric>
#include <vector>

namespace nest {

namespace {

struct Rng {
    uint64_t s;
    explicit Rng(uint64_t seed) : s(seed ? seed : 0x123456789abcdef0ULL) {}
    uint64_t nextU64() {
        uint64_t z = (s += 0x9e3779b97f4a7c15ULL);
        z = (z ^ (z >> 30)) * 0xbf58476d1ce4e5b9ULL;
        z = (z ^ (z >> 27)) * 0x94d049bb133111ebULL;
        return z ^ (z >> 31);
    }
    double u01() { return static_cast<double>(nextU64() >> 11) / 9007199254740992.0; }
    uint32_t range(uint32_t n) { return static_cast<uint32_t>(nextU64() % n); }
};

uint64_t mix64(uint64_t x) {
    x += 0x9e3779b97f4a7c15ULL;
    x = (x ^ (x >> 30)) * 0xbf58476d1ce4e5b9ULL;
    x = (x ^ (x >> 27)) * 0x94d049bb133111ebULL;
    return x ^ (x >> 31);
}

struct Curve {
    std::function<Vec2(double)> at;
    double weight = 1.0;  // sampling weight ~ arc length (mm)
};

struct ContourSpec {
    uint32_t role = ROLE_HOLE;
    std::string label;
    std::vector<Curve> curves;
};

Curve lineC(Vec2 a, Vec2 b) {
    double w = norm(b - a);
    return {[a, b](double t) { return a + (b - a) * t; }, w > 1e-9 ? w : 1.0};
}

Curve arcC(Vec2 c, double r, double a0, double a1) {
    double span = a1 - a0;
    return {[c, r, a0, span](double t) {
                double a = a0 + span * t;
                return Vec2{c.x + r * std::cos(a), c.y + r * std::sin(a)};
            },
            std::max(1e-6, r * std::fabs(span))};
}

Curve paramC(std::function<Vec2(double)> f, double weight) { return {std::move(f), std::max(1e-6, weight)}; }

std::vector<Curve> circleCurves(Vec2 c, double r) {
    // Split at cardinal angles so tangency points (0, pi/2, pi, 3pi/2) are
    // exact shared vertices across contours built from the same parameters.
    std::vector<Curve> cs;
    const double Q = M_PI / 2.0;
    for (int k = 0; k < 4; ++k) cs.push_back(arcC(c, r, k * Q, (k + 1) * Q));
    return cs;
}

std::vector<Curve> roundedRectCurves(double w, double h, double r) {
    double x = w / 2.0, y = h / 2.0;
    r = std::min(r, std::min(x, y) - 1e-6);
    std::vector<Curve> cs;
    cs.push_back(lineC({-x + r, -y}, {x - r, -y}));
    cs.push_back(arcC({x - r, -y + r}, r, -M_PI / 2, 0.0));
    cs.push_back(lineC({x, -y + r}, {x, y - r}));
    cs.push_back(arcC({x - r, y - r}, r, 0.0, M_PI / 2));
    cs.push_back(lineC({x - r, y}, {-x + r, y}));
    cs.push_back(arcC({-x + r, y - r}, r, M_PI / 2, M_PI));
    cs.push_back(lineC({-x, y - r}, {-x, -y + r}));
    cs.push_back(arcC({-x + r, -y + r}, r, M_PI, 3 * M_PI / 2));
    return cs;
}

std::vector<Curve> polygonCurves(const std::vector<Vec2>& pts) {
    std::vector<Curve> cs;
    for (size_t i = 0; i < pts.size(); ++i) cs.push_back(lineC(pts[i], pts[(i + 1) % pts.size()]));
    return cs;
}

// Sample a contour spec into exactly nSegments closed polyline points.
std::vector<int32_t> sampleContour(const ContourSpec& spec, int nSegments) {
    int kc = static_cast<int>(spec.curves.size());
    if (kc == 0 || nSegments < kc) nSegments = std::max(kc, 16);
    double wsum = 0.0;
    for (const auto& c : spec.curves) wsum += c.weight;
    std::vector<int> k(kc);
    std::vector<double> frac(kc);
    int assigned = 0;
    for (int i = 0; i < kc; ++i) {
        double exact = nSegments * spec.curves[i].weight / wsum;
        k[i] = std::max(1, static_cast<int>(std::floor(exact)));
        frac[i] = exact - std::floor(exact);
        assigned += k[i];
    }
    int rem = nSegments - assigned;
    std::vector<int> order(kc);
    std::iota(order.begin(), order.end(), 0);
    std::sort(order.begin(), order.end(), [&](int a, int b) { return frac[a] > frac[b]; });
    for (int i = 0; i < rem; ++i) k[order[i % kc]]++;

    std::vector<int32_t> q;
    q.reserve(static_cast<size_t>(nSegments) * 2);
    for (int i = 0; i < kc; ++i) {
        for (int j = 0; j < k[i]; ++j) {
            Vec2 p = spec.curves[i].at(static_cast<double>(j) / k[i]);
            q.push_back(static_cast<int32_t>(std::lround(p.x * QSCALE)));
            q.push_back(static_cast<int32_t>(std::lround(p.y * QSCALE)));
        }
    }
    return q;
}

void setBbox(Pattern& p) {
    p.minx = p.miny = 1e9;
    p.maxx = p.maxy = -1e9;
    for (const Contour& c : p.contours) {
        int n = c.pointCount();
        for (int i = 0; i < n; ++i) {
            double x = c.q[2 * i] / QSCALE, y = c.q[2 * i + 1] / QSCALE;
            p.minx = std::min(p.minx, x); p.maxx = std::max(p.maxx, x);
            p.miny = std::min(p.miny, y); p.maxy = std::max(p.maxy, y);
        }
    }
}

// ---------------------------------------------------------------------------
// Catalog of 20 small cut pieces with stable IDs.
// ---------------------------------------------------------------------------

std::vector<Vec2> rectPts(double w, double h) {
    return {{-w / 2, -h / 2}, {w / 2, -h / 2}, {w / 2, h / 2}, {-w / 2, h / 2}};
}

std::vector<Vec2> circlePts(double r, int n) {
    std::vector<Vec2> p;
    for (int i = 0; i < n; ++i) {
        double a = 2 * M_PI * i / n;
        p.push_back({r * std::cos(a), r * std::sin(a)});
    }
    return p;
}

std::vector<Vec2> ellipsePts(double rx, double ry, int n) {
    std::vector<Vec2> p;
    for (int i = 0; i < n; ++i) {
        double a = 2 * M_PI * i / n;
        p.push_back({rx * std::cos(a), ry * std::sin(a)});
    }
    return p;
}

std::vector<Vec2> regularPts(double r, int n, double rot = 0.0) {
    std::vector<Vec2> p;
    for (int i = 0; i < n; ++i) {
        double a = rot + 2 * M_PI * i / n;
        p.push_back({r * std::cos(a), r * std::sin(a)});
    }
    return p;
}

std::vector<Vec2> roundedRectPts(double w, double h, double r, int seg) {
    std::vector<Vec2> p;
    double x = w / 2, y = h / 2;
    auto arc = [&](Vec2 c, double a0, double a1) {
        for (int j = 0; j <= seg; ++j) {
            double a = a0 + (a1 - a0) * j / seg;
            p.push_back({c.x + r * std::cos(a), c.y + r * std::sin(a)});
        }
    };
    // CCW order matching roundedRectCurves.
    p.push_back({-x + r, -y});
    p.push_back({x - r, -y});
    arc({x - r, -y + r}, -M_PI / 2, 0);
    p.push_back({x, y - r});
    arc({x - r, y - r}, 0, M_PI / 2);
    p.push_back({-x + r, y});
    arc({-x + r, y - r}, M_PI / 2, M_PI);
    p.push_back({-x, -y + r});
    arc({-x + r, -y + r}, M_PI, 3 * M_PI / 2);
    return p;
}

Piece makePiece(uint32_t idx, const std::string& id, const std::string& name,
                uint32_t shape, std::vector<Vec2> pts) {
    Piece p;
    p.index = idx;
    p.id = id;
    p.name = name;
    p.shape = shape;
    p.pts = std::move(pts);
    p.area = std::fabs(polygonArea(p.pts));
    p.xmin = p.ymin = 1e9;
    p.xmax = p.ymax = -1e9;
    for (const Vec2& v : p.pts) {
        p.xmin = std::min(p.xmin, v.x); p.xmax = std::max(p.xmax, v.x);
        p.ymin = std::min(p.ymin, v.y); p.ymax = std::max(p.ymax, v.y);
    }
    return p;
}

// ---------------------------------------------------------------------------
// Ten ring-pattern archetypes, three variants each (30 patterns).
// ---------------------------------------------------------------------------

struct ArchetypeBuild {
    std::vector<ContourSpec> contours;
    std::vector<Feature> features;
    const char* slug;
};

ArchetypeBuild buildArchetype(uint32_t arch, uint32_t variant, Rng& rng) {
    ArchetypeBuild ab;
    double v = static_cast<double>(variant);
    auto addFeature = [&](uint32_t kind, uint32_t hint, double x, double y,
                          double width, const std::string& desc) {
        Feature f;
        f.kind = kind; f.contourHint = hint; f.x = x; f.y = y; f.width = width; f.desc = desc;
        ab.features.push_back(f);
    };

    if (arch == 0) {  // round concentric ring
        ab.slug = "round-concentric";
        double R = 150.0 + 6.0 * v;
        double r = 92.0 + 4.0 * v;
        ab.contours.push_back({ROLE_OUTER, "outer", circleCurves({0, 0}, R)});
        ab.contours.push_back({ROLE_HOLE, "hole-main", circleCurves({0, 0}, r)});
        addFeature(FEAT_BASE, 1, r, 0, R - r, "concentric ring web");
    } else if (arch == 1) {  // rounded square ring
        ab.slug = "rounded-square";
        double H = 150.0 + 5.0 * v, ro = 42.0 + 6.0 * v;
        double h = 88.0 + 3.0 * v, ri = 24.0 + 3.0 * v;
        ab.contours.push_back({ROLE_OUTER, "outer", roundedRectCurves(2 * H, 2 * H, ro)});
        ab.contours.push_back({ROLE_HOLE, "hole-main", roundedRectCurves(2 * h, 2 * h, ri)});
        addFeature(FEAT_BASE, 1, h, 0, H - h, "rounded-square web");
    } else if (arch == 2) {  // oval ring
        ab.slug = "oval-ring";
        double ax = 170.0 + 5 * v, ay = 128.0 + 4 * v;
        double bx = 100.0 + 4 * v, by = 68.0 + 3 * v;
        ab.contours.push_back({ROLE_OUTER, "outer",
            {paramC([=](double t) { double a = 2 * M_PI * t; return Vec2{ax * std::cos(a), ay * std::sin(a)}; },
                     M_PI * (3 * (ax + ay) - std::sqrt((3 * ax + ay) * (ax + 3 * ay))))}});
        ab.contours.push_back({ROLE_HOLE, "hole-main",
            {paramC([=](double t) { double a = 2 * M_PI * t; return Vec2{bx * std::cos(a), by * std::sin(a)}; },
                     M_PI * (3 * (bx + by) - std::sqrt((3 * bx + by) * (bx + 3 * by))))}});
        addFeature(FEAT_BASE, 1, bx, 0, ax - bx, "oval side web");
    } else if (arch == 3) {  // gear / wavy outer
        ab.slug = "gear-ring";
        double R = 148.0, A = 9.0 + 2.0 * v;
        int teeth = 18 + 2 * static_cast<int>(v);
        double phase = rng.u01() * 2 * M_PI;
        ab.contours.push_back({ROLE_OUTER, "outer", {paramC(
            [=](double t) {
                double a = 2 * M_PI * t;
                double tri = (2.0 / M_PI) * std::asin(std::sin(teeth * a + phase));
                double rr = R + A * tri;
                return Vec2{rr * std::cos(a), rr * std::sin(a)};
            }, 2 * M_PI * (R + A * 0.5))}});
        double rh = 88.0 + 3 * v;
        ab.contours.push_back({ROLE_HOLE, "hole-main", circleCurves({0, 0}, rh)});
        addFeature(FEAT_CONCAVE, 0, R - A, 0, 2 * A, "gear tooth valley");
        addFeature(FEAT_BASE, 1, rh, 0, R - rh - A, "gear ring web");
    } else if (arch == 4) {  // near-tangent outer/hole web
        ab.slug = "tangent-web";
        double R = 150.0;
        double rh = 104.0 + 2.0 * v;
        double web[3] = {0.0, 0.8, 1.6};
        double w = web[static_cast<int>(v)];
        double oy = R - rh - w;  // hole top lands at R-w (exact tangent when w=0)
        ab.contours.push_back({ROLE_OUTER, "outer", circleCurves({0, 0}, R)});
        ab.contours.push_back({ROLE_HOLE, "hole-main", circleCurves({0, oy}, rh)});
        addFeature(FEAT_TANGENT_WEB, 1, 0, R - w, w,
                   w == 0.0 ? "exact edge tangency outer/hole" : "near-tangent thin web");
    } else if (arch == 5) {  // islands nested in hole, one tangent
        ab.slug = "island-nested";
        double Rh = 120.0 + 3.0 * v;
        double ri = 26.0 + 2.0 * v;
        double gap[3] = {0.0, 0.6, 1.4};
        double g = gap[static_cast<int>(v)];
        double dy = Rh - ri - g;  // tangent point at (0, Rh) when g=0
        ab.contours.push_back({ROLE_OUTER, "outer", circleCurves({0, 0}, 158.0 + 4 * v)});
        ab.contours.push_back({ROLE_HOLE, "hole-main", circleCurves({0, 0}, Rh)});
        ab.contours.push_back({ROLE_ISLAND, "island-tangent", circleCurves({0, dy}, ri)});
        ab.contours.push_back({ROLE_ISLAND, "island-square",
            roundedRectCurves(34 + 4 * v, 34 + 4 * v, 8)});
        // move the square island to a comfortable off-center position by wrapping curves
        for (Curve& c : ab.contours.back().curves) {
            auto fn = c.at;
            c.at = [fn](double t) { Vec2 p = fn(t); return p + Vec2{-58.0, -34.0}; };
        }
        ab.contours.push_back({ROLE_ISLAND, "island-small", circleCurves({58.0, -38.0}, 10.0 + 1.5 * v)});
        addFeature(FEAT_TANGENT_PAIR, 1, 0, Rh, g,
                   g == 0.0 ? "island exactly tangent to hole wall" : "island near-tangent channel");
        addFeature(FEAT_ISLAND, 2, 0, dy, 2 * ri, "nested island body");
        addFeature(FEAT_ISLAND, 3, -58, -34, 34 + 4 * v, "square island in hole");
    } else if (arch == 6) {  // narrow slit / dumbbell hole
        ab.slug = "narrow-slit";
        double W[3] = {2.6, 3.4, 4.8};
        double w = W[static_cast<int>(v)];
        double h = w / 2.0;
        double L = 42.0, Rl = 36.0;
        double a = std::sqrt(std::max(1.0, Rl * Rl - h * h));
        double beta = std::asin(std::min(0.999, h / Rl));
        ContourSpec hole{ROLE_HOLE, "hole-slit", {}};
        Vec2 LT{-L + a, h}, RT{L - a, h}, RB{L - a, -h}, LB{-L + a, -h};
        hole.curves.push_back(lineC(LT, RT));
        hole.curves.push_back(arcC({L, 0}, Rl, M_PI - beta, -M_PI + beta));  // right outer arc
        hole.curves.push_back(lineC(RB, LB));
        hole.curves.push_back(arcC({-L, 0}, Rl, -beta, beta - 2 * M_PI));      // left outer arc
        ab.contours.push_back({ROLE_OUTER, "outer", roundedRectCurves(268.0, 156.0, 62.0)});
        ab.contours.push_back(hole);
        addFeature(FEAT_NARROW_GAP, 1, 0, h, w, "extremely narrow slit neck");
        addFeature(FEAT_NARROW_GAP, 1, 0, -h, w, "slit lower wall");
    } else if (arch == 7) {  // multiple holes with thin web pair
        ab.slug = "multi-hole";
        ab.contours.push_back({ROLE_OUTER, "outer", roundedRectCurves(300.0, 262.0, 60.0)});
        double web[3] = {1.0, 2.5, 4.0};
        double w = web[static_cast<int>(v)];
        double rA = 39.0;
        double d = rA + w / 2.0;
        ab.contours.push_back({ROLE_HOLE, "hole-left", circleCurves({-d, -40.0}, rA)});
        ab.contours.push_back({ROLE_HOLE, "hole-right", circleCurves({d, -40.0}, rA)});
        ab.contours.push_back({ROLE_HOLE, "hole-top", roundedRectCurves(150.0 + 6 * v, 54.0, 22.0)});
        for (Curve& c : ab.contours.back().curves) {
            auto fn = c.at;
            c.at = [fn](double t) { return fn(t) + Vec2{0, 78.0}; };
        }
        ab.contours.push_back({ROLE_HOLE, "hole-bottom", circleCurves({0, -108.0}, 16.0 + 2 * v)});
        addFeature(FEAT_MULTI_HOLE, 1, 0, -40, w, "thin material web between two holes");
        addFeature(FEAT_BASE, 3, 0, 78, 54, "top rounded hole");
    } else if (arch == 8) {  // star hole with concave notches
        ab.slug = "star-hole";
        double R = 104.0 + 4 * v;
        double r = 50.0 + 3 * v;
        int tips = 10 + 2 * static_cast<int>(v);
        std::vector<Vec2> star;
        for (int i = 0; i < 2 * tips; ++i) {
            double a = -M_PI / 2 + i * M_PI / tips;
            double rr = (i % 2 == 0) ? R : r;
            star.push_back({rr * std::cos(a), rr * std::sin(a)});
        }
        ab.contours.push_back({ROLE_OUTER, "outer", circleCurves({0, 0}, 152.0)});
        ab.contours.push_back({ROLE_HOLE, "hole-star", polygonCurves(star)});
        addFeature(FEAT_CONCAVE, 1, star[1].x, star[1].y, 0.0, "sharp concave star notch");
        addFeature(FEAT_BASE, 0, 0, 152, 48.0 + 4 * v, "outer ring margin");
    } else {  // 9 organic blobs with harmonics and a pinch
        ab.slug = "organic-blob";
        double ph1 = rng.u01() * 2 * M_PI, ph2 = rng.u01() * 2 * M_PI;
        double ph3 = rng.u01() * 2 * M_PI;
        ab.contours.push_back({ROLE_OUTER, "outer", {paramC(
            [=](double t) {
                double a = 2 * M_PI * t;
                double rr = 148.0 * (1 + 0.07 * std::sin(3 * a + ph1) +
                                         0.045 * std::sin(7 * a + ph2) +
                                         0.025 * std::sin(13 * a + ph3));
                return Vec2{rr * std::cos(a), rr * std::sin(a)};
            }, 2 * M_PI * 150)}});
        double pinch = 14.0 + 3 * v;
        ab.contours.push_back({ROLE_HOLE, "hole-blob", {paramC(
            [=](double t) {
                double a = 2 * M_PI * t;
                double d = std::atan2(std::sin(a), std::cos(a));
                double gauss = std::exp(-(d * d) / (2 * 0.22 * 0.22));
                double rr = 86.0 * (1 + 0.09 * std::sin(4 * a + ph2) +
                                        0.05 * std::sin(9 * a + ph3) - pinch / 86.0 * gauss);
                return Vec2{rr * std::cos(a), rr * std::sin(a)};
            }, 2 * M_PI * 88)}});
        addFeature(FEAT_CONCAVE, 1, 86.0 - pinch, 0, pinch, "organic pinch / concave indent");
        addFeature(FEAT_BASE, 1, 86, 0, 60, "organic ring web");
    }
    return ab;
}

// ---------------------------------------------------------------------------
// Slot + trial construction
// ---------------------------------------------------------------------------

Vec2 inwardNormal(const Contour& c, int idx, const Vec2& tangent) {
    Vec2 nL{-tangent.y, tangent.x};
    Vec2 probe = c.at(idx) + nL * 0.5;
    if (pointInContour(probe, c)) return normalized(nL);
    return normalized(nL * -1.0);
}

Slot makeBaseSlot(const Pattern& pat, uint32_t contourIdx, int k,
                  uint32_t slotId, uint32_t patternIdx, Rng& rng) {
    const Contour& c = pat.contours[contourIdx];
    int n = c.pointCount();
    double frac = std::fmod(k * 0.6180339887498949 + patternIdx * 0.1371 + contourIdx * 0.2713, 1.0);
    int idx = static_cast<int>(frac * n) % n;
    idx = std::max(0, std::min(n - 1, idx + static_cast<int>(rng.range(7)) - 3));
    Vec2 anchor = c.at(idx);
    Vec2 tangent = normalized(c.at(idx + 1 >= n ? 0 : idx + 1) - c.at(idx - 1 < 0 ? n - 1 : idx - 1));
    if (norm2(tangent) < 1e-12) tangent = {1, 0};
    Vec2 normal = inwardNormal(c, idx, tangent);
    Slot s;
    s.id = slotId; s.pattern = patternIdx; s.contour = contourIdx;
    s.anchor = anchor; s.tangent = tangent; s.normal = normal;
    static const double reqPool[] = {0.5, 1.0, 1.0, 1.5};
    s.required = reqPool[mix64(slotId * 7 + 1) % 4];
    s.seatGap = 0.0;
    s.tag = "edge-seat";
    return s;
}

Slot makeFeatureSlot(const Pattern& pat, const Feature& f, uint32_t slotId,
                     uint32_t patternIdx) {
    uint32_t ci = std::min(f.contourHint, static_cast<uint32_t>(pat.contours.size() - 1));
    const Contour& c = pat.contours[ci];
    int n = c.pointCount();
    int best = 0;
    double bestD = 1e18;
    for (int i = 0; i < n; ++i) {
        Vec2 p = c.at(i);
        double d = norm2(p - Vec2{f.x, f.y});
        if (d < bestD) { bestD = d; best = i; }
    }
    Vec2 anchor = c.at(best);
    Vec2 tangent = normalized(c.at(best + 1 >= n ? 0 : best + 1) -
                               c.at(best - 1 < 0 ? n - 1 : best - 1));
    if (norm2(tangent) < 1e-12) tangent = {1, 0};
    Vec2 normal = inwardNormal(c, best, tangent);
    Slot s;
    s.id = slotId; s.pattern = patternIdx; s.contour = ci;
    s.anchor = anchor; s.tangent = tangent; s.normal = normal;
    if (f.kind == FEAT_NARROW_GAP)
        s.required = (f.width > 0.0 && f.width <= 3.05) ? 0.25 : 0.5;
    else if (f.kind == FEAT_TANGENT_WEB || f.kind == FEAT_TANGENT_PAIR) s.required = 1.0;
    else s.required = 1.0;
    s.seatGap = 0.0;
    s.tag = f.desc;
    return s;
}

const Feature* pickFeature(const Pattern& p) {
    static const uint32_t priority[] = {FEAT_NARROW_GAP, FEAT_TANGENT_PAIR, FEAT_TANGENT_WEB,
                                        FEAT_ISLAND, FEAT_MULTI_HOLE, FEAT_CONCAVE, FEAT_BASE};
    for (uint32_t k : priority)
        for (const Feature& f : p.features)
            if (f.kind == k) return &f;
    return p.features.empty() ? nullptr : &p.features[0];
}

}  // namespace

std::vector<Piece> buildCatalog() {
    std::vector<Piece> pieces;
    auto add = [&](const std::string& id, const std::string& name, uint32_t shape,
                   std::vector<Vec2> pts) {
        pieces.push_back(makePiece(static_cast<uint32_t>(pieces.size()), id, name, shape, std::move(pts)));
    };
    add("P01", "rect-24x16", 1, rectPts(24, 16));
    add("P02", "square-16", 1, rectPts(16, 16));
    add("P03", "strip-30x10", 1, rectPts(30, 10));
    add("P04", "rect-12x24", 1, rectPts(12, 24));
    add("P05", "right-triangle-20", 2, {{-10, -10}, {10, -10}, {-10, 10}});
    add("P06", "triangle-side22", 2, regularPts(13.0, 3, -M_PI / 2));
    add("P07", "disk-r10", 3, circlePts(10, 40));
    add("P08", "disk-r6", 3, circlePts(6, 32));
    add("P09", "roundrect-28x18-r4", 4, roundedRectPts(28, 18, 4, 8));
    add("P10", "roundrect-20x12-r3", 4, roundedRectPts(20, 12, 3, 8));
    add("P11", "ellipse-28x16", 5, ellipsePts(14, 8, 48));
    add("P12", "hex-r11", 6, regularPts(11, 6, M_PI / 6));
    add("P13", "oct-r10", 6, regularPts(10, 8, M_PI / 8));
    add("P14", "L-24x20-t8", 7, {{-12, -10}, {12, -10}, {12, -2}, {-4, -2}, {-4, 10}, {-12, 10}});
    add("P15", "L-16x14-t5", 7, {{-8, -7}, {8, -7}, {8, -2}, {-3, -2}, {-3, 7}, {-8, 7}});
    add("P16", "plus-26-arm8", 8, {{-4, -13}, {4, -13}, {4, -4}, {13, -4}, {13, 4}, {4, 4},
                                    {4, 13}, {-4, 13}, {-4, 4}, {-13, 4}, {-13, -4}, {-4, -4}});
    add("P17", "micro-strip-40x1p6", 1, rectPts(40, 1.6));
    add("P18", "square-8", 1, rectPts(8, 8));
    add("P19", "rhombus-26x16", 9, {{0, -8}, {13, 0}, {0, 8}, {-13, 0}});
    add("P20", "capsule-30x8", 4, roundedRectPts(30, 8, 4, 10));
    return pieces;
}

Dataset generateDataset(const GenOptions& opt) {
    Dataset ds;
    ds.pieces = buildCatalog();
    Rng rng(opt.seed);
    uint32_t nP = opt.patternCount;

    // ---- exact edge budget allocation across patterns (largest remainder) ----
    std::vector<double> pw(nP);
    double pwSum = 0;
    for (uint32_t i = 0; i < nP; ++i) {
        Rng pr(opt.seed * 1000003ULL + i * 7919ULL + 17);
        pw[i] = 0.78 + 0.44 * pr.u01();
        pwSum += pw[i];
    }
    std::vector<uint64_t> budget(nP);
    std::vector<double> exact(nP), frac(nP);
    uint64_t assigned = 0;
    for (uint32_t i = 0; i < nP; ++i) {
        exact[i] = static_cast<double>(opt.edgeTotal) * pw[i] / pwSum;
        budget[i] = static_cast<uint64_t>(std::floor(exact[i]));
        frac[i] = exact[i] - std::floor(exact[i]);
        assigned += budget[i];
    }
    std::vector<uint32_t> ord(nP);
    std::iota(ord.begin(), ord.end(), 0);
    std::sort(ord.begin(), ord.end(), [&](uint32_t a, uint32_t b) { return frac[a] > frac[b]; });
    uint64_t rem = opt.edgeTotal - assigned;
    for (uint64_t i = 0; i < rem; ++i) budget[ord[i % nP]]++;

    // ---- build patterns ----
    ds.patterns.resize(nP);
    for (uint32_t i = 0; i < nP; ++i) {
        uint32_t arch = i % 10;
        uint32_t variant = i / 10;  // 0..2 for 30 patterns
        Rng ar(opt.seed + arch * 1009ULL + variant * 97ULL + 1);
        ArchetypeBuild ab = buildArchetype(arch, variant, ar);

        Pattern& p = ds.patterns[i];
        p.index = i;
        char buf[16];
        std::snprintf(buf, sizeof(buf), "R%02u", i + 1);
        p.id = buf;
        p.name = std::string(ab.slug) + "-v" + std::to_string(variant + 1);
        p.archetype = arch;
        p.features = std::move(ab.features);

        // allocate this pattern's edge budget across contours by curve length
        std::vector<double> cw(ab.contours.size(), 0);
        double cwSum = 0;
        for (size_t c = 0; c < ab.contours.size(); ++c)
            for (const Curve& cu : ab.contours[c].curves) cw[c] += cu.weight;
        for (double w : cw) cwSum += w;
        std::vector<int> cN(ab.contours.size());
        int cAssigned = 0;
        std::vector<double> cFrac(ab.contours.size());
        for (size_t c = 0; c < ab.contours.size(); ++c) {
            double e = static_cast<double>(budget[i]) * cw[c] / cwSum;
            cN[c] = std::max(16, static_cast<int>(std::floor(e)));
            cFrac[c] = e - std::floor(e);
            cAssigned += cN[c];
        }
        int cRem = static_cast<int>(budget[i]) - cAssigned;
        std::vector<uint32_t> cOrd(ab.contours.size());
        std::iota(cOrd.begin(), cOrd.end(), 0);
        std::sort(cOrd.begin(), cOrd.end(), [&](uint32_t a, uint32_t b) { return cFrac[a] > cFrac[b]; });
        for (int k = 0; k < cRem; ++k) cN[cOrd[k % cOrd.size()]]++;

        p.contours.reserve(ab.contours.size());
        for (size_t c = 0; c < ab.contours.size(); ++c) {
            Contour co;
            co.role = ab.contours[c].role;
            co.label = ab.contours[c].label;
            co.q = sampleContour(ab.contours[c], cN[c]);
            p.contours.push_back(std::move(co));
        }
        setBbox(p);
    }

    // ---- slots: (slotCount - nP) distributed base edge seats + one feature
    //      slot per pattern -> exactly slotCount slots ----
    uint32_t basePer = opt.slotCount / nP;
    uint32_t extra = opt.slotCount - basePer * nP;
    std::vector<uint32_t> slotCountFor(nP, basePer);
    for (uint32_t i = 0; i < extra; ++i) slotCountFor[i % nP]++;

    uint32_t slotId = 0;
    for (uint32_t pi = 0; pi < nP; ++pi) {
        const Pattern& p = ds.patterns[pi];
        std::vector<uint32_t> holes;
        for (uint32_t c = 0; c < p.contours.size(); ++c)
            if (p.contours[c].role == ROLE_HOLE) holes.push_back(c);
        if (holes.empty()) holes.push_back(0);
        uint32_t sc = slotCountFor[pi];
        uint32_t nBase = sc - 1;  // last slot is the feature-targeted one
        for (uint32_t k = 0; k < nBase; ++k) {
            uint32_t ci = holes[k % holes.size()];
            ds.slots.push_back(makeBaseSlot(p, ci, static_cast<int>(k), slotId, pi, rng));
            ++slotId;
        }
        const Feature* f = pickFeature(p);
        if (f) {
            ds.slots.push_back(makeFeatureSlot(p, *f, slotId, pi));
        } else {
            ds.slots.push_back(makeBaseSlot(p, holes[0], 0, slotId, pi, rng));
        }
        ++slotId;
    }

    // ---- trials: every slot x every catalog piece. Each piece is seated on
    // the slot's hole-edge frame with the mandated clearance as stand-off:
    // the piece's most outward local-Y support lands exactly `required` mm
    // inside the anchor. Outcomes then reflect true cavity capacity, and the
    // per-slot winner is the largest catalog piece that satisfies the rule.
    uint32_t trialId = 0;
    for (const Slot& s : ds.slots) {
        Vec2 xAxis{s.normal.y, -s.normal.x};  // where local +X maps to
        double theta = std::atan2(-s.normal.x, s.normal.y);
        for (uint32_t pi = 0; pi < ds.pieces.size(); ++pi) {
            const Piece& piece = ds.pieces[pi];
            double g = s.required;
            Vec2 origin = s.anchor + s.normal * (g - piece.ymin);
            Trial t;
            t.id = trialId++;
            t.slot = s.id;
            t.pattern = s.pattern;
            t.piece = pi;
            t.holeContour = s.contour;
            t.pose = {origin.x, origin.y, theta};
            t.required = s.required;
            t.seatGap = g;
            ds.trials.push_back(t);
            (void)xAxis;
        }
    }
    return ds;
}

}  // namespace nest
