#include "nest/generate.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <functional>
#include <stdexcept>
#include <vector>

namespace nest {

namespace {

struct Rng {
    uint64_t s;
    explicit Rng(uint64_t seed) : s(seed ? seed : 0x9e3779b97f4a7c15ULL) {}
    uint64_t nextU64() {
        uint64_t z = (s += 0x9e3779b97f4a7c15ULL);
        z = (z ^ (z >> 30)) * 0xbf58476d1ce4e5b9ULL;
        z = (z ^ (z >> 27)) * 0x94d049bb133111ebULL;
        return z ^ (z >> 31);
    }
    double u01() { return static_cast<double>(nextU64() >> 11) / 9007199254740992.0; }
};

uint64_t lmix(uint64_t x) {
    x += 0x9e3779b97f4a7c15ULL;
    x = (x ^ (x >> 30)) * 0xbf58476d1ce4e5b9ULL;
    x = (x ^ (x >> 27)) * 0x94d049bb133111ebULL;
    return x ^ (x >> 31);
}

double wrapPi(double a) {
    while (a > M_PI) a -= 2.0 * M_PI;
    while (a < -M_PI) a += 2.0 * M_PI;
    return a;
}

double gauss(double d, double sigma) {
    return std::exp(-(d * d) / (2.0 * sigma * sigma));
}

// Nominal aperture radius per grade (五档孔径).
double gradeRadius(uint32_t grade) { return 16.0 + 8.0 * static_cast<double>(grade - 1); }

// ---------------------------------------------------------------------------
// Catalog liners: universal per-grade outline with an asymmetric ear/dip pair
// (left/right mirrors, so 同号左右衬对调 actually changes the geometry) plus
// shallow concave waists that stress the narrowest-overlap search.
// ---------------------------------------------------------------------------

double linerRadiusL(uint32_t grade, double theta) {
    double rg = gradeRadius(grade);
    double g = static_cast<double>(grade);
    double r = rg + 2.8;
    r += 3.0 * gauss(wrapPi(theta - 0.0), 0.30);          // ear at theta=0
    r -= 0.5 * gauss(wrapPi(theta - M_PI), 0.22);         // dip at theta=pi
    static const double wa[3] = {M_PI / 3.0, 2.0 * M_PI / 3.0, 4.0 * M_PI / 3.0};
    static const double wd[3] = {0.40, 0.55, 0.45};
    static const double ws[3] = {0.10, 0.12, 0.09};
    static const double wp[3] = {0.11, 0.07, 0.13};
    for (int k = 0; k < 3; ++k)
        r -= wd[k] * gauss(wrapPi(theta - (wa[k] + wp[k] * g)), ws[k]);
    return r;
}

Contour samplePolar(const std::string& label, uint32_t role,
                    const std::function<double(double)>& radius, int n, double phase) {
    Contour c;
    c.role = role;
    c.label = label;
    c.q.reserve(static_cast<size_t>(n) * 2);
    for (int i = 0; i < n; ++i) {
        double a = phase + 2.0 * M_PI * static_cast<double>(i) / n;
        double r = radius(a);
        c.q.push_back(static_cast<int32_t>(std::lround(r * std::cos(a) * QSCALE)));
        c.q.push_back(static_cast<int32_t>(std::lround(r * std::sin(a) * QSCALE)));
    }
    return c;
}

Liner makeLiner(uint32_t grade, uint32_t side) {
    Liner ln;
    ln.index = (grade - 1) * 2 + side;
    char buf[16];
    std::snprintf(buf, sizeof(buf), "LN%u-%c", grade, side == SIDE_L ? 'L' : 'R');
    ln.id = buf;
    ln.grade = grade;
    ln.side = side;
    const int N = 512;
    if (side == SIDE_L) {
        ln.outline = samplePolar("liner", ROLE_HOLE,
                                 [&](double a) { return linerRadiusL(grade, a); }, N, 0.0);
    } else {
        // Right liner = mirror of the left one about the y-axis (左右对衬),
        // re-wound to keep the CCW vertex order.
        Contour tmp = samplePolar("liner", ROLE_HOLE,
                                  [&](double a) { return linerRadiusL(grade, a); }, N, 0.0);
        ln.outline.role = ROLE_HOLE;
        ln.outline.label = "liner";
        ln.outline.q.resize(tmp.q.size());
        int n = tmp.pointCount();
        for (int i = 0; i < n; ++i) {
            int32_t x = tmp.q[2 * i], y = tmp.q[2 * i + 1];
            int j = (n - i) % n;  // mirror + reverse
            ln.outline.q[2 * j] = -x;
            ln.outline.q[2 * j + 1] = y;
        }
    }
    return ln;
}

// ---------------------------------------------------------------------------
// Hole families (镂空孔). Every family stays within the grade envelope
// (max radius <= Rg) so grade-matched liners always cover non-defect holes.
// ---------------------------------------------------------------------------

Contour makeHoleContour(uint32_t family, double rg, Rng& rng) {
    if (family == 0) {  // round
        double r = rg * (0.96 + 0.04 * rng.u01());
        return samplePolar("hole", ROLE_HOLE, [&](double) { return r; }, 120, 0.0);
    }
    if (family == 1) {  // ellipse
        double rx = rg * (0.95 + 0.05 * rng.u01());
        double ry = rg * (0.75 + 0.15 * rng.u01());
        return samplePolar("hole", ROLE_HOLE,
                           [&](double a) {
                               double c = std::cos(a), s = std::sin(a);
                               return rx * ry / std::sqrt((ry * c) * (ry * c) + (rx * s) * (rx * s));
                           },
                           160, 0.0);
    }
    if (family == 2) {  // rounded rectangle, parametric sampling
        double a = 0.72 * rg, rc = 0.22 * rg;
        Contour c;
        c.role = ROLE_HOLE;
        c.label = "hole";
        std::vector<Vec2> seg;
        auto line = [&](Vec2 u, Vec2 v, int k) {
            for (int i = 0; i < k; ++i) seg.push_back(u + (v - u) * (static_cast<double>(i) / k));
        };
        auto arc = [&](Vec2 o, double r, double a0, double a1, int k) {
            for (int i = 0; i < k; ++i) {
                double t = a0 + (a1 - a0) * (static_cast<double>(i) / k);
                seg.push_back({o.x + r * std::cos(t), o.y + r * std::sin(t)});
            }
        };
        int kl = 34, ka = 8;
        line({-a + rc, -a}, {a - rc, -a}, kl);
        arc({a - rc, -a + rc}, rc, -M_PI / 2, 0.0, ka);
        line({a, -a + rc}, {a, a - rc}, kl);
        arc({a - rc, a - rc}, rc, 0.0, M_PI / 2, ka);
        line({a - rc, a}, {-a + rc, a}, kl);
        arc({-a + rc, a - rc}, rc, M_PI / 2, M_PI, ka);
        line({-a, a - rc}, {-a, -a + rc}, kl);
        arc({-a + rc, -a + rc}, rc, M_PI, 3 * M_PI / 2, ka);
        c.q.reserve(seg.size() * 2);
        for (const Vec2& p : seg) {
            c.q.push_back(static_cast<int32_t>(std::lround(p.x * QSCALE)));
            c.q.push_back(static_cast<int32_t>(std::lround(p.y * QSCALE)));
        }
        return c;
    }
    if (family == 3) {  // star with sharp concave notches (尖锐凹角)
        int tips = 8 + 2 * static_cast<int>(rng.nextU64() % 4);
        double rTip = rg, rNotch = 0.55 * rg;
        std::vector<Vec2> poly;
        for (int i = 0; i < 2 * tips; ++i) {
            double a = -M_PI / 2 + i * M_PI / tips;
            double r = (i % 2 == 0) ? rTip : rNotch;
            poly.push_back({r * std::cos(a), r * std::sin(a)});
        }
        Contour c;
        c.role = ROLE_HOLE;
        c.label = "hole";
        int sub = 8;
        c.q.reserve(poly.size() * sub * 2);
        for (size_t i = 0; i < poly.size(); ++i) {
            Vec2 u = poly[i], v = poly[(i + 1) % poly.size()];
            for (int k = 0; k < sub; ++k) {
                Vec2 p = u + (v - u) * (static_cast<double>(k) / sub);
                c.q.push_back(static_cast<int32_t>(std::lround(p.x * QSCALE)));
                c.q.push_back(static_cast<int32_t>(std::lround(p.y * QSCALE)));
            }
        }
        return c;
    }
    // organic blob with a concave pinch
    double ph1 = rng.u01() * 2 * M_PI, ph2 = rng.u01() * 2 * M_PI;
    double pinch = rg * (0.15 + 0.06 * rng.u01());
    return samplePolar("hole", ROLE_HOLE,
                       [&](double a) {
                           double r = rg * (0.88 + 0.06 * std::sin(3 * a + ph1) +
                                            0.05 * std::sin(7 * a + ph2));
                           r -= pinch * gauss(wrapPi(a - 0.0), 0.25);
                           return r;
                       },
                       240, 0.0);
}

// ---------------------------------------------------------------------------
// Defect burr (毛刺): radially lifts the hole edge up to an absolute
// Rg + 3.8 mm target near the burr azimuth. The failing liner's dip sits at
// Rg + 2.3 mm there, so the burr always pokes out; the mirrored liner's ear
// reaches Rg + 5.8 mm, so the swapped liner still covers with margin.
// ---------------------------------------------------------------------------

void applyBurr(Contour& c, double rg, double thetaB) {
    const double height = 3.8;
    const double sigma = 0.05;
    int n = c.pointCount();

    // Lift existing vertices toward the burr profile (never below the base).
    for (int i = 0; i < n; ++i) {
        double x = c.q[2 * i] / QSCALE, y = c.q[2 * i + 1] / QSCALE;
        double r = std::hypot(x, y);
        if (r < 1e-9) continue;
        double target = rg + height * gauss(wrapPi(std::atan2(y, x) - thetaB), sigma);
        if (target <= r) continue;
        double nx = x / r * target, ny = y / r * target;
        c.q[2 * i] = static_cast<int32_t>(std::lround(nx * QSCALE));
        c.q[2 * i + 1] = static_cast<int32_t>(std::lround(ny * QSCALE));
    }

    // Insert a vertex exactly on the burr axis so the tip reaches full height.
    Vec2 d{std::cos(thetaB), std::sin(thetaB)};
    int hit = -1;
    double rBase = 0.0;
    for (int i = 0; i < n; ++i) {
        Vec2 u{c.q[2 * i] / QSCALE, c.q[2 * i + 1] / QSCALE};
        Vec2 v{c.q[2 * ((i + 1) % n)] / QSCALE, c.q[2 * ((i + 1) % n) + 1] / QSCALE};
        double su = cross(u, d), sv = cross(v, d);
        if ((su > 0) == (sv > 0)) continue;
        double den = su - sv;
        if (std::fabs(den) < 1e-18) continue;
        double r = cross(u, v) / den;
        if (r > 1e-9) { hit = i; rBase = r; break; }
    }
    if (hit < 0) throw std::runtime_error("burr ray missed hole contour");
    (void)rBase;
    double tipR = rg + height;
    int32_t qx = static_cast<int32_t>(std::lround(d.x * tipR * QSCALE));
    int32_t qy = static_cast<int32_t>(std::lround(d.y * tipR * QSCALE));
    c.q.insert(c.q.begin() + 2 * (hit + 1), {qx, qy});
}

}  // namespace

LinerCorpus generateLinerCorpus(const LinerGenOptions& opt, std::vector<LinerDefect>& defects) {
    if (opt.defectCount >= opt.holeCount)
        throw std::runtime_error("liner corpus: defect count must be below hole count");

    LinerCorpus corpus;
    for (uint32_t g = 1; g <= LINER_GRADE_COUNT; ++g) {
        corpus.liners.push_back(makeLiner(g, SIDE_L));
        corpus.liners.push_back(makeLiner(g, SIDE_R));
    }

    // Deterministic defect plan: spread holes, alternating failing side.
    defects.clear();
    {
        std::vector<uint32_t> used;
        for (uint32_t k = 0; k < opt.defectCount; ++k) {
            uint32_t hi = (613u + k * 991u) % opt.holeCount;
            if (std::find(used.begin(), used.end(), hi) != used.end())
                throw std::runtime_error("liner corpus: defect hole collision");
            used.push_back(hi);
            uint32_t side = k % 2;  // 0: left liner fails (burr at pi); 1: right fails
            LinerDefect df;
            df.holeIndex = hi;
            df.side = side;
            df.burrAzimuthDeg = side == SIDE_L ? 180.0 : 0.0;
            defects.push_back(df);
        }
    }

    corpus.holes.resize(opt.holeCount);
    for (uint32_t i = 0; i < opt.holeCount; ++i) {
        LinerHole& h = corpus.holes[i];
        h.index = i;
        char buf[16];
        std::snprintf(buf, sizeof(buf), "H%05u", i + 1);
        h.id = buf;
        h.grade = 1 + i % LINER_GRADE_COUNT;
        h.family = (i / LINER_GRADE_COUNT) % 5;
        h.plannedSide = i % 2;
        static const double reqPool[3] = {0.8, 1.0, 1.2};
        h.required = reqPool[lmix(i * 13 + 7) % 3];
        Rng rng(opt.seed ^ (static_cast<uint64_t>(i) * 0x9e3779b97f4a7c15ULL));
        double rg = gradeRadius(h.grade);
        h.outline = makeHoleContour(h.family, rg, rng);
        h.jitter.x = (rng.u01() * 2.0 - 1.0) * 0.25;
        h.jitter.y = (rng.u01() * 2.0 - 1.0) * 0.25;
        h.jitter.angle = (rng.u01() * 2.0 - 1.0) * (0.15 * M_PI / 180.0);
    }
    for (LinerDefect& df : defects) {
        LinerHole& h = corpus.holes[df.holeIndex];
        double thetaB = df.burrAzimuthDeg * M_PI / 180.0;
        applyBurr(h.outline, gradeRadius(h.grade), thetaB);
        df.linerIndex = (h.grade - 1) * 2 + df.side;
        df.comboId = df.holeIndex * LINER_CATALOG_SIZE + df.linerIndex;
    }

    // Self-check: every grade-matched combo must come out exactly as planned —
    // the defect combos exposed, everything else OK.
    LinerIndexSet index;
    index.build(corpus);
    std::vector<uint32_t> exposed;
    for (const LinerHole& h : corpus.holes) {
        std::vector<Vec2> frame = holePointsInLinerFrame(h);
        for (uint32_t side = 0; side < 2; ++side) {
            uint32_t li = (h.grade - 1) * 2 + side;
            ComboResult r = evaluateLinerComboNative(corpus, index, h.index, frame, li);
            if (r.verdict == VERDICT_EXPOSED) {
                exposed.push_back(r.id);
            } else if (r.verdict != VERDICT_OK) {
                throw std::runtime_error(
                    "liner corpus self-check: unexpected verdict " +
                    std::string(linerVerdictName(r.verdict)) + " at combo " +
                    std::to_string(r.id));
            }
        }
    }
    std::vector<uint32_t> want;
    for (const LinerDefect& df : defects) want.push_back(df.comboId);
    std::sort(exposed.begin(), exposed.end());
    std::sort(want.begin(), want.end());
    if (exposed != want)
        throw std::runtime_error("liner corpus self-check: exposed combos " +
                                 std::to_string(exposed.size()) + " != planned " +
                                 std::to_string(want.size()));
    return corpus;
}

}  // namespace nest
