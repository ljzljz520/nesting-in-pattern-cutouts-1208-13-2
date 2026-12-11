#pragma once

#include "nest/model.h"
#include <cstdint>
#include <vector>

namespace nest {

// Per-pattern bounding-volume hierarchy over all contour edges.
// Edge ids are laid out contiguously per contour: edge e belongs to contour c
// with offset[c] <= e < offset[c+1], and its local index is e - offset[c].
class PatternIndex {
public:
    const Pattern* pattern = nullptr;
    uint32_t edgeCount = 0;
    std::vector<uint32_t> contourOffset;   // size nContours + 1
    std::vector<uint8_t> edgeContour;      // contour index per edge

    struct Node {
        double minx = 0, miny = 0, maxx = 0, maxy = 0;
        int32_t c0 = -1;  // internal: left child; leaf: -(firstOrder+1)
        int32_t c1 = -1;  // internal: right child; leaf: count
    };
    std::vector<Node> nodes;
    std::vector<uint32_t> order;           // leaf blocks reference ranges here
    uint64_t buildBytes = 0;

    void build(const Pattern& p);
    Vec2 edgeA(uint32_t edge) const;
    Vec2 edgeB(uint32_t edge) const;
    uint32_t contourOfEdge(uint32_t edge) const;
    uint32_t localIndexOfEdge(uint32_t edge) const;

    // Exact minimum squared distance from segment a-b to every pattern edge,
    // plus the winning global edge id. Branch-and-bound over the BVH.
    void nearestSegment(const Vec2& a, const Vec2& b,
                        double& bestD2, uint32_t& bestEdge) const;

    // Exact ray-cast crossing count for a horizontal ray from p toward +x,
    // restricted to one contour (accelerated by the BVH).
    bool pointInContourIndexed(const Vec2& p, uint32_t contour) const;
};

class NativeIndexSet {
public:
    std::vector<PatternIndex> byPattern;
    void build(const Dataset& ds);
    uint64_t indexBytes() const;
};

}  // namespace nest
