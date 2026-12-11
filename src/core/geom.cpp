#include "nest/model.h"

#include <algorithm>
#include <cmath>
#include <sys/resource.h>

namespace nest {

Vec2 Contour::at(int i) const {
    int n = pointCount();
    if (n <= 0) return {};
    i %= n;
    if (i < 0) i += n;
    return {static_cast<double>(q[2 * i]) / QSCALE,
            static_cast<double>(q[2 * i + 1]) / QSCALE};
}

uint64_t Pattern::edgeCount() const {
    uint64_t e = 0;
    for (const auto& c : contours) e += static_cast<uint64_t>(c.pointCount());
    return e;
}

const Contour* Pattern::findContour(const std::string& label) const {
    for (const auto& c : contours)
        if (c.label == label) return &c;
    return nullptr;
}

uint64_t Dataset::edgeTotal() const {
    uint64_t e = 0;
    for (const auto& p : patterns) e += p.edgeCount();
    return e;
}

Vec2 transformPoint(const Pose& pose, const Vec2& local) {
    double c = std::cos(pose.angle), s = std::sin(pose.angle);
    return {pose.x + c * local.x - s * local.y,
            pose.y + s * local.x + c * local.y};
}

std::vector<Vec2> transformedPiece(const Piece& p, const Pose& pose) {
    std::vector<Vec2> w;
    w.reserve(p.pts.size());
    for (const auto& v : p.pts) w.push_back(transformPoint(pose, v));
    return w;
}

double pointSegDist2(const Vec2& p, const Vec2& a, const Vec2& b) {
    Vec2 ab = b - a;
    double l2 = norm2(ab);
    double t = 0.0;
    if (l2 > 1e-24) {
        t = dot(p - a, ab) / l2;
        t = std::max(0.0, std::min(1.0, t));
    }
    Vec2 q = a + ab * t;
    return norm2(p - q);
}

// Orientation test with a small robust epsilon scale; coordinates are mm and
// contours are dense, so exact equality only matters for generated tangencies
// which are constructed with shared quantized points.
static double orient(const Vec2& a, const Vec2& b, const Vec2& c) {
    return cross(b - a, c - a);
}

bool segmentsIntersect(const Vec2& a, const Vec2& b, const Vec2& c, const Vec2& d) {
    double o1 = orient(a, b, c);
    double o2 = orient(a, b, d);
    double o3 = orient(c, d, a);
    double o4 = orient(c, d, b);
    const double EPS = 1e-9;  // mm^2-ish orientation tolerance (coords ~ 1e3)
    if (((o1 > EPS && o2 < -EPS) || (o1 < -EPS && o2 > EPS)) &&
        ((o3 > EPS && o4 < -EPS) || (o3 < -EPS && o4 > EPS)))
        return true;
    // Collinear / endpoint touching cases.
    auto onSeg = [](const Vec2& p, const Vec2& a, const Vec2& b) {
        return std::min(a.x, b.x) - 1e-7 <= p.x && p.x <= std::max(a.x, b.x) + 1e-7 &&
               std::min(a.y, b.y) - 1e-7 <= p.y && p.y <= std::max(a.y, b.y) + 1e-7;
    };
    if (std::fabs(o1) <= EPS && onSeg(c, a, b)) return true;
    if (std::fabs(o2) <= EPS && onSeg(d, a, b)) return true;
    if (std::fabs(o3) <= EPS && onSeg(a, c, d)) return true;
    if (std::fabs(o4) <= EPS && onSeg(b, c, d)) return true;
    return false;
}

double segSegDist2(const Vec2& a, const Vec2& b, const Vec2& c, const Vec2& d) {
    if (segmentsIntersect(a, b, c, d)) return 0.0;
    double best = pointSegDist2(a, c, d);
    best = std::min(best, pointSegDist2(b, c, d));
    best = std::min(best, pointSegDist2(c, a, b));
    best = std::min(best, pointSegDist2(d, a, b));
    return best;
}

double segSegDist(const Vec2& a, const Vec2& b, const Vec2& c, const Vec2& d) {
    return std::sqrt(segSegDist2(a, b, c, d));
}

bool pointInPolygon(const Vec2& p, const std::vector<Vec2>& poly) {
    int n = static_cast<int>(poly.size());
    if (n < 3) return false;
    bool inside = false;
    for (int i = 0, j = n - 1; i < n; j = i++) {
        const Vec2& a = poly[j];
        const Vec2& b = poly[i];
        if ((a.y > p.y) != (b.y > p.y)) {
            double xint = a.x + (p.y - a.y) * (b.x - a.x) / (b.y - a.y);
            if (xint > p.x) inside = !inside;
        }
    }
    return inside;
}

bool pointInContour(const Vec2& p, const Contour& c) {
    int n = c.pointCount();
    if (n < 3) return false;
    bool inside = false;
    for (int i = 0, j = n - 1; i < n; j = i++) {
        Vec2 a = c.at(j);
        Vec2 b = c.at(i);
        if ((a.y > p.y) != (b.y > p.y)) {
            double xint = a.x + (p.y - a.y) * (b.x - a.x) / (b.y - a.y);
            if (xint > p.x) inside = !inside;
        }
    }
    return inside;
}

double polygonArea(const std::vector<Vec2>& poly) {
    double s = 0.0;
    int n = static_cast<int>(poly.size());
    for (int i = 0; i < n; ++i) {
        const Vec2& a = poly[i];
        const Vec2& b = poly[(i + 1) % n];
        s += a.x * b.y - b.x * a.y;
    }
    return 0.5 * s;
}

double pointAabbDist(const Vec2& p, double x0, double y0, double x1, double y1) {
    double dx = std::max({x0 - p.x, 0.0, p.x - x1});
    double dy = std::max({y0 - p.y, 0.0, p.y - y1});
    return std::sqrt(dx * dx + dy * dy);
}

uint64_t peakRssKb() {
    struct rusage ru;
    if (getrusage(RUSAGE_SELF, &ru) == 0) return static_cast<uint64_t>(ru.ru_maxrss);
    return 0;
}

double peakRssMib() { return static_cast<double>(peakRssKb()) / 1024.0; }

}  // namespace nest
