#include "nest/bvh.h"

#include <algorithm>
#include <climits>
#include <cmath>
#include <functional>
#include <limits>

namespace nest {

static constexpr int LEAF_SIZE = 12;

void PatternIndex::build(const Pattern& p) {
    pattern = &p;
    contourOffset.assign(p.contours.size() + 1, 0);
    for (size_t c = 0; c < p.contours.size(); ++c)
        contourOffset[c + 1] = contourOffset[c] + static_cast<uint32_t>(p.contours[c].pointCount());
    edgeCount = contourOffset.back();
    edgeContour.resize(edgeCount);
    for (uint32_t c = 0; c < p.contours.size(); ++c) {
        uint32_t n = static_cast<uint32_t>(p.contours[c].pointCount());
        for (uint32_t i = 0; i < n; ++i) edgeContour[contourOffset[c] + i] = static_cast<uint8_t>(c);
    }

    order.resize(edgeCount);
    for (uint32_t i = 0; i < edgeCount; ++i) order[i] = i;
    nodes.reserve(2 * (edgeCount / LEAF_SIZE + 1) + 16);

    auto edgeQ = [&](uint32_t e, int& x1, int& y1, int& x2, int& y2) {
        uint32_t c = edgeContour[e];
        uint32_t li = e - contourOffset[c];
        const Contour& co = p.contours[c];
        int n = co.pointCount();
        int i2 = static_cast<int>(li) + 1;
        if (i2 >= n) i2 = 0;
        x1 = co.q[2 * li]; y1 = co.q[2 * li + 1];
        x2 = co.q[2 * i2]; y2 = co.q[2 * i2 + 1];
    };

    std::function<int32_t(int, int)> buildRange = [&](int lo, int hi) -> int32_t {
        int qx0 = INT32_MAX, qy0 = INT32_MAX, qx1 = INT32_MIN, qy1 = INT32_MIN;
        for (int k = lo; k < hi; ++k) {
            int x1, y1, x2, y2;
            edgeQ(order[k], x1, y1, x2, y2);
            qx0 = std::min(qx0, std::min(x1, x2));
            qx1 = std::max(qx1, std::max(x1, x2));
            qy0 = std::min(qy0, std::min(y1, y2));
            qy1 = std::max(qy1, std::max(y1, y2));
        }
        Node node;
        node.minx = qx0 / QSCALE; node.miny = qy0 / QSCALE;
        node.maxx = qx1 / QSCALE; node.maxy = qy1 / QSCALE;
        int32_t idx = static_cast<int32_t>(nodes.size());
        nodes.push_back(node);

        if (hi - lo <= LEAF_SIZE) {
            nodes[idx].c0 = -static_cast<int32_t>(lo + 1);
            nodes[idx].c1 = static_cast<int32_t>(hi - lo);
            return idx;
        }

        bool splitX = (qx1 - qx0) >= (qy1 - qy0);
        auto center = [&](uint32_t e) -> int {
            int x1, y1, x2, y2;
            edgeQ(e, x1, y1, x2, y2);
            return splitX ? (x1 + x2) / 2 : (y1 + y2) / 2;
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

    if (edgeCount > 0) buildRange(0, static_cast<int>(edgeCount));

    buildBytes = nodes.capacity() * sizeof(Node) + order.capacity() * sizeof(uint32_t) +
                 contourOffset.size() * sizeof(uint32_t) + edgeContour.size();
}

uint32_t PatternIndex::contourOfEdge(uint32_t edge) const { return edgeContour[edge]; }

uint32_t PatternIndex::localIndexOfEdge(uint32_t edge) const {
    return edge - contourOffset[edgeContour[edge]];
}

Vec2 PatternIndex::edgeA(uint32_t edge) const {
    uint32_t c = edgeContour[edge];
    return pattern->contours[c].at(static_cast<int>(edge - contourOffset[c]));
}

Vec2 PatternIndex::edgeB(uint32_t edge) const {
    uint32_t c = edgeContour[edge];
    uint32_t li = edge - contourOffset[c];
    const Contour& co = pattern->contours[c];
    int n = co.pointCount();
    int i2 = static_cast<int>(li) + 1;
    if (i2 >= n) i2 = 0;
    return co.at(i2);
}

void PatternIndex::nearestSegment(const Vec2& a, const Vec2& b,
                                 double& bestD2, uint32_t& bestEdge) const {
    double qx0 = std::min(a.x, b.x), qx1 = std::max(a.x, b.x);
    double qy0 = std::min(a.y, b.y), qy1 = std::max(a.y, b.y);
    thread_local std::vector<int32_t> stk;
    stk.clear();
    stk.reserve(256);
    stk.push_back(0);
    while (!stk.empty()) {
        int32_t ni = stk.back();
        stk.pop_back();
        const Node& nd = nodes[ni];
        double gx = std::max({nd.minx - qx1, qx0 - nd.maxx, 0.0});
        double gy = std::max({nd.miny - qy1, qy0 - nd.maxy, 0.0});
        double lb2 = gx * gx + gy * gy;
        if (lb2 >= bestD2) continue;
        if (nd.c0 < 0) {
            int start = -nd.c0 - 1;
            int count = nd.c1;
            for (int k = 0; k < count; ++k) {
                uint32_t eid = order[start + k];
                Vec2 ea = edgeA(eid), eb = edgeB(eid);
                double d2 = segSegDist2(a, b, ea, eb);
                if (d2 < bestD2) { bestD2 = d2; bestEdge = eid; }
            }
        } else {
            stk.push_back(nd.c0);
            stk.push_back(nd.c1);
        }
    }
}

bool PatternIndex::pointInContourIndexed(const Vec2& p, uint32_t contour) const {
    bool inside = false;
    double px = p.x, py = p.y;
    thread_local std::vector<int32_t> st;
    st.clear();
    st.reserve(256);
    st.push_back(0);
    while (!st.empty()) {
        int32_t ni = st.back();
        st.pop_back();
        const Node& nd = nodes[ni];
        if (py < nd.miny || py > nd.maxy || nd.maxx < px) continue;
        if (nd.c0 < 0) {
            int start = -nd.c0 - 1;
            int count = nd.c1;
            for (int k = 0; k < count; ++k) {
                uint32_t eid = order[start + k];
                if (edgeContour[eid] != contour) continue;
                Vec2 a = edgeA(eid), b = edgeB(eid);
                if ((a.y > py) != (b.y > py)) {
                    double xint = a.x + (py - a.y) * (b.x - a.x) / (b.y - a.y);
                    if (xint > px) inside = !inside;
                }
            }
        } else {
            st.push_back(nd.c0);
            st.push_back(nd.c1);
        }
    }
    return inside;
}

void NativeIndexSet::build(const Dataset& ds) {
    byPattern.resize(ds.patterns.size());
    for (size_t i = 0; i < ds.patterns.size(); ++i) byPattern[i].build(ds.patterns[i]);
}

uint64_t NativeIndexSet::indexBytes() const {
    uint64_t total = 0;
    for (const auto& pi : byPattern) total += pi.buildBytes;
    return total;
}

}  // namespace nest
