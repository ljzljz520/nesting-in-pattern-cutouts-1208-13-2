#pragma once

#include <cstdint>
#include <cmath>
#include <string>
#include <vector>
#include <array>

namespace nest {

// Quantized storage scale: stored coordinates are int32 units of 1/1000 mm
// (1 um resolution). Both solvers decode through the same path, so their
// numbers are directly comparable.
constexpr double QSCALE = 1000.0;
constexpr uint64_t FULL_EDGE_TARGET = 3000000;
constexpr uint32_t FULL_TRIAL_COUNT = 5000;
constexpr double KERF_MM = 0.20;

struct Vec2 {
    double x = 0.0;
    double y = 0.0;
    Vec2() = default;
    Vec2(double x_, double y_) : x(x_), y(y_) {}
};

inline Vec2 operator+(const Vec2& a, const Vec2& b) { return {a.x + b.x, a.y + b.y}; }
inline Vec2 operator-(const Vec2& a, const Vec2& b) { return {a.x - b.x, a.y - b.y}; }
inline Vec2 operator*(const Vec2& a, double k) { return {a.x * k, a.y * k}; }
inline double dot(const Vec2& a, const Vec2& b) { return a.x * b.x + a.y * b.y; }
inline double cross(const Vec2& a, const Vec2& b) { return a.x * b.y - a.y * b.x; }
inline double norm2(const Vec2& a) { return dot(a, a); }
inline double norm(const Vec2& a) { return std::sqrt(norm2(a)); }
inline Vec2 normalized(const Vec2& a) { double n = norm(a); return n > 1e-18 ? a * (1.0 / n) : Vec2{}; }

enum Role : uint32_t { ROLE_OUTER = 0, ROLE_HOLE = 1, ROLE_ISLAND = 2 };

enum FeatureKind : uint32_t {
    FEAT_TANGENT_WEB = 0,      // thin web / exact tangency between outer and hole
    FEAT_ISLAND = 1,           // island nested inside a hole
    FEAT_NARROW_GAP = 2,       // extremely narrow slit / neck
    FEAT_MULTI_HOLE = 3,       // several holes with thin webs
    FEAT_CONCAVE = 4,          // sharp concave notch / star corner
    FEAT_TANGENT_PAIR = 5,     // exact tangent pair of contours
    FEAT_BASE = 6              // ordinary concentric / regular ring
};

struct Feature {
    uint32_t kind = 0;
    uint32_t contourHint = 0;  // contour index the feature is anchored to
    double x = 0.0;
    double y = 0.0;
    double width = 0.0;         // nominal critical clearance width in mm (0 = none)
    std::string desc;
};

struct Contour {
    uint32_t role = ROLE_HOLE;
    std::string label;
    std::vector<int32_t> q;    // interleaved quantized x,y, closed polyline

    int pointCount() const { return static_cast<int>(q.size() / 2); }
    Vec2 at(int i) const;
    double qx(int i) const { return q[2 * ((i % pointCount()) + pointCount()) % pointCount()]; }
};

struct Pattern {
    uint32_t index = 0;
    std::string id;            // e.g. "R01"
    std::string name;           // archetype slug
    uint32_t archetype = 0;
    double minx = 0, miny = 0, maxx = 0, maxy = 0;
    std::vector<Contour> contours;
    std::vector<Feature> features;

    uint64_t edgeCount() const;
    const Contour* findContour(const std::string& label) const;
};

struct Piece {
    uint32_t index = 0;
    std::string id;             // e.g. "P01"
    std::string name;
    uint32_t shape = 0;
    double area = 0.0;
    std::vector<Vec2> pts;     // local mm, reference origin near centroid
    double xmin = 0, ymin = 0, xmax = 0, ymax = 0;
};

struct Slot {
    uint32_t id = 0;
    uint32_t pattern = 0;
    uint32_t contour = 0;      // target hole contour index inside pattern
    Vec2 anchor;               // mm, point on the hole edge
    Vec2 tangent;              // unit tangent along contour direction
    Vec2 normal;               // unit normal pointing into the hole
    double required = 1.0;     // required minimum clearance mm
    double seatGap = 0.0;      // nominal stand-off used while seating
    std::string tag;           // feature tag / slot kind
};

struct Pose {
    double x = 0, y = 0;       // world position of piece local origin (mm)
    double angle = 0.0;        // radians, standard CCW rotation
};

struct Trial {
    uint32_t id = 0;
    uint32_t slot = 0;
    uint32_t pattern = 0;
    uint32_t piece = 0;
    Pose pose;
    double required = 1.0;
    uint32_t holeContour = 0;
    double seatGap = 0.0;
};

struct Dataset {
    std::vector<Pattern> patterns;
    std::vector<Piece> pieces;
    std::vector<Slot> slots;
    std::vector<Trial> trials;
    uint64_t edgeTotal() const;
};

// ---------------------------------------------------------------------------
// Geometry primitives (shared by native kernel and edge reference so that the
// two algorithms evaluate the exact same arithmetic).
// ---------------------------------------------------------------------------

Vec2 transformPoint(const Pose& pose, const Vec2& local);
std::vector<Vec2> transformedPiece(const Piece& p, const Pose& pose);

// Squared distance from point p to segment a-b (mm^2).
double pointSegDist2(const Vec2& p, const Vec2& a, const Vec2& b);
// Minimum distance between two closed segments; 0 when they intersect/touch.
double segSegDist(const Vec2& a, const Vec2& b, const Vec2& c, const Vec2& d);
double segSegDist2(const Vec2& a, const Vec2& b, const Vec2& c, const Vec2& d);
bool segmentsIntersect(const Vec2& a, const Vec2& b, const Vec2& c, const Vec2& d);

// Classic ray-cast point-in-closed-polygon. Boundary points count as inside.
bool pointInPolygon(const Vec2& p, const std::vector<Vec2>& poly);
bool pointInContour(const Vec2& p, const Contour& c);

double polygonArea(const std::vector<Vec2>& poly);

// Distance from point to axis-aligned rectangle [x0,x1]x[y0,y1] (0 inside).
double pointAabbDist(const Vec2& p, double x0, double y0, double x1, double y1);

// RSS in MiB from getrusage (Linux).
double peakRssMib();
uint64_t peakRssKb();

}  // namespace nest
