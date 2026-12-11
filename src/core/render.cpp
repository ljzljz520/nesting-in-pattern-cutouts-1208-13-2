#include "nest/render.h"

#include "nest/font5x7.h"
#include "nest/solver.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <unordered_map>

namespace nest {

namespace {

std::string fmtNum(double v, int decimals) {
    char buf[64];
    std::snprintf(buf, sizeof(buf), "%.*f", decimals, v);
    return std::string(buf);
}

const char* featureShort(uint32_t kind) {
    switch (kind) {
        case FEAT_TANGENT_WEB: return "TANGENT-WEB";
        case FEAT_ISLAND: return "ISLAND";
        case FEAT_NARROW_GAP: return "NARROW-GAP";
        case FEAT_MULTI_HOLE: return "MULTI-HOLE";
        case FEAT_CONCAVE: return "CONCAVE";
        case FEAT_TANGENT_PAIR: return "TANGENT-PAIR";
        default: return "BASE";
    }
}

std::vector<Vec2> worldPolygon(const Piece& piece, const Pose& pose) {
    return transformedPiece(piece, pose);
}

}  // namespace

// ---------------------------------------------------------------------------
// Camera
// ---------------------------------------------------------------------------

void Camera::fitRect(double x0, double y0, double x1, double y1, double marginPx) {
    double rw = std::max(1.0, x1 - x0);
    double rh = std::max(1.0, y1 - y0);
    scale = std::min(std::max(1.0, w - 2 * marginPx) / rw,
                     std::max(1.0, h - 2 * marginPx) / rh);
    cx = (x0 + x1) * 0.5;
    cy = (y0 + y1) * 0.5;
}

void Camera::fitPattern(const Pattern& p, double marginPx) {
    fitRect(p.minx, p.miny, p.maxx, p.maxy, marginPx);
}

void Camera::zoomAt(double px, double py, double factor) {
    Vec2 before = p2w(px, py);
    scale = std::max(0.5, std::min(4000.0, scale * factor));
    cx = before.x - (px - w * 0.5) / scale;
    cy = before.y + (py - h * 0.5) / scale;
}

void Camera::panPixels(double dx, double dy) {
    cx -= dx / scale;
    cy -= dy / scale;
}

// ---------------------------------------------------------------------------
// Canvas primitives
// ---------------------------------------------------------------------------

Canvas::Canvas(int w, int h, Color bg) : Image(w, h, bg.r, bg.g, bg.b) {}

void Canvas::clear(Color c) { fill(c.r, c.g, c.b); }

void Canvas::fillRectPx(double x0, double y0, double x1, double y1, Color c, double alpha) {
    int ix0 = std::max(0, static_cast<int>(std::floor(x0)));
    int iy0 = std::max(0, static_cast<int>(std::floor(y0)));
    int ix1 = std::min(width - 1, static_cast<int>(std::ceil(x1)) - 1);
    int iy1 = std::min(height - 1, static_cast<int>(std::ceil(y1)) - 1);
    for (int y = iy0; y <= iy1; ++y)
        for (int x = ix0; x <= ix1; ++x)
            blendPixel(x, y, c.r, c.g, c.b, alpha);
}

void Canvas::linePx(double x0, double y0, double x1, double y1, Color c,
                    int width, double alpha) {
    if (width <= 1) {
        int X0 = static_cast<int>(std::lround(x0)), Y0 = static_cast<int>(std::lround(y0));
        int X1 = static_cast<int>(std::lround(x1)), Y1 = static_cast<int>(std::lround(y1));
        int dx = std::abs(X1 - X0), dy = std::abs(Y1 - Y0);
        int sx = X0 < X1 ? 1 : -1, sy = Y0 < Y1 ? 1 : -1;
        int err = dx - dy;
        for (;;) {
            blendPixel(X0, Y0, c.r, c.g, c.b, alpha);
            if (X0 == X1 && Y0 == Y1) break;
            int e2 = 2 * err;
            if (e2 > -dy) { err -= dy; X0 += sx; }
            if (e2 < dx) { err += dx; Y0 += sy; }
        }
        return;
    }
    double len = std::hypot(x1 - x0, y1 - y0);
    int steps = std::max(1, static_cast<int>(std::ceil(len)));
    double rad = width * 0.5;
    for (int i = 0; i <= steps; ++i) {
        double t = static_cast<double>(i) / steps;
        discPx(x0 + (x1 - x0) * t, y0 + (y1 - y0) * t, rad, c, alpha);
    }
}

void Canvas::discPx(double ccx, double ccy, double rad, Color c, double alpha) {
    if (rad <= 0.0) return;
    int x0 = std::max(0, static_cast<int>(std::floor(ccx - rad)));
    int x1 = std::min(width - 1, static_cast<int>(std::ceil(ccx + rad)));
    int y0 = std::max(0, static_cast<int>(std::floor(ccy - rad)));
    int y1 = std::min(height - 1, static_cast<int>(std::ceil(ccy + rad)));
    double r2 = rad * rad;
    for (int y = y0; y <= y1; ++y) {
        for (int x = x0; x <= x1; ++x) {
            double dx = (x + 0.5) - ccx, dy = (y + 0.5) - ccy;
            if (dx * dx + dy * dy <= r2) blendPixel(x, y, c.r, c.g, c.b, alpha);
        }
    }
}

void Canvas::ringPx(double ccx, double ccy, double rad, Color c, int width) {
    int steps = std::max(24, static_cast<int>(2 * M_PI * rad));
    for (int i = 0; i < steps; ++i) {
        double a0 = 2 * M_PI * i / steps;
        double a1 = 2 * M_PI * (i + 1) / steps;
        linePx(ccx + rad * std::cos(a0), ccy + rad * std::sin(a0),
               ccx + rad * std::cos(a1), ccy + rad * std::sin(a1), c, width);
    }
}

void Canvas::fillPolygonPx(const std::vector<Vec2>& pts, Color c, double alpha) {
    int n = static_cast<int>(pts.size());
    if (n < 3) return;
    double minY = 1e300, maxY = -1e300;
    for (const Vec2& p : pts) { minY = std::min(minY, p.y); maxY = std::max(maxY, p.y); }
    int y0 = std::max(0, static_cast<int>(std::floor(minY)));
    int y1 = std::min(height - 1, static_cast<int>(std::ceil(maxY)) - 1);
    if (y1 < y0) return;
    std::vector<double> xs;
    xs.reserve(n);
    for (int y = y0; y <= y1; ++y) {
        double sy = y + 0.5;
        xs.clear();
        for (int i = 0; i < n; ++i) {
            const Vec2& a = pts[i];
            const Vec2& b = pts[(i + 1) % n];
            if ((a.y <= sy && b.y > sy) || (b.y <= sy && a.y > sy)) {
                double t = (sy - a.y) / (b.y - a.y);
                xs.push_back(a.x + t * (b.x - a.x));
            }
        }
        std::sort(xs.begin(), xs.end());
        for (size_t k = 0; k + 1 < xs.size(); k += 2) {
            int xa = static_cast<int>(std::ceil(xs[k] - 0.5));
            int xb = static_cast<int>(std::floor(xs[k + 1] - 0.5));
            xa = std::max(0, xa);
            xb = std::min(width - 1, xb);
            for (int x = xa; x <= xb; ++x)
                blendPixel(x, y, c.r, c.g, c.b, alpha);
        }
    }
}

void Canvas::strokePolygonPx(const std::vector<Vec2>& pts, bool closed, Color c,
                            int width, double alpha) {
    int n = static_cast<int>(pts.size());
    int last = closed ? n : n - 1;
    for (int i = 0; i < last; ++i) {
        const Vec2& a = pts[i];
        const Vec2& b = pts[(i + 1) % n];
        linePx(a.x, a.y, b.x, b.y, c, width, alpha);
    }
}

int Canvas::textWidth(const std::string& s, int scale) const {
    if (s.empty()) return 0;
    return static_cast<int>(s.size()) * 6 * scale - scale;
}

void Canvas::textPx(double x, double y, const std::string& s, Color c,
                    int scale, double alpha) {
    int cx = static_cast<int>(std::lround(x));
    int cy = static_cast<int>(std::lround(y));
    for (char ch : s) {
        FontGlyph g = fontGlyph(ch);
        for (int row = 0; row < 7; ++row) {
            uint8_t bits = g.row[row];
            for (int col = 0; col < 5; ++col) {
                if ((bits >> (4 - col)) & 1u) {
                    int bx = cx + col * scale;
                    int by = cy + row * scale;
                    for (int dy = 0; dy < scale; ++dy)
                        for (int dx = 0; dx < scale; ++dx)
                            blendPixel(bx + dx, by + dy, c.r, c.g, c.b, alpha);
                }
            }
        }
        cx += 6 * scale;
    }
}

void Canvas::labelPill(double x, double y, const std::string& s, Color fg,
                       int scale, Color bg, double bgAlpha) {
    int tw = textWidth(s, scale);
    int th = 7 * scale;
    fillRectPx(x - 3, y - 2, x + tw + 3, y + th + 2, bg, bgAlpha);
    textPx(x, y, s, fg, scale);
}

// ---------------------------------------------------------------------------
// Placement views
// ---------------------------------------------------------------------------

const Trial* findTrial(const Dataset& ds, uint32_t slot, uint32_t piece) {
    for (const Trial& t : ds.trials)
        if (t.slot == slot && t.piece == piece) return &t;
    return nullptr;
}

std::vector<PlacementView> makePlacementViews(const Dataset& ds,
                                              const std::vector<Selection>& selections) {
    std::vector<PlacementView> views;
    views.reserve(selections.size());
    for (const Selection& s : selections) {
        if (!s.selected || s.piece >= ds.pieces.size()) continue;
        const Trial* t = findTrial(ds, s.slot, s.piece);
        if (!t) continue;
        PlacementView pv;
        pv.slot = s.slot;
        pv.pattern = s.pattern;
        pv.pieceIndex = s.piece;
        pv.pieceId = s.pieceId;
        pv.clearance = s.clearance;
        pv.piece = &ds.pieces[s.piece];
        pv.pose = t->pose;
        views.push_back(pv);
    }
    return views;
}

// ---------------------------------------------------------------------------
// Scene drawing
// ---------------------------------------------------------------------------

static std::vector<Vec2> toPixels(const Camera& cam, const std::vector<Vec2>& world) {
    std::vector<Vec2> px;
    px.reserve(world.size());
    for (const Vec2& w : world) px.push_back(cam.w2p(w));
    return px;
}

void drawPattern(Canvas& cv, const Dataset& ds, uint32_t pi, Camera& cam,
                  const RenderStyle& st, const std::vector<PlacementView>* overlays,
                  int focusSlot) {
    if (pi >= ds.patterns.size()) return;
    const Pattern& p = ds.patterns[pi];
    cam.w = cv.width;
    cam.h = cv.height;

    cv.clear(st.bg);

    if (st.drawGrid && cam.scale > 1.2) {
        double step = cam.scale > 12 ? 5.0 : 25.0;
        Vec2 tl = cam.p2w(0, 0), br = cam.p2w(cv.width, cv.height);
        double gx0 = std::floor(std::min(tl.x, br.x) / step) * step;
        double gx1 = std::ceil(std::max(tl.x, br.x) / step) * step;
        double gy0 = std::floor(std::min(tl.y, br.y) / step) * step;
        double gy1 = std::ceil(std::max(tl.y, br.y) / step) * step;
        for (double x = gx0; x <= gx1 + 1e-9; x += step) {
            Vec2 a = cam.w2p({x, gy0}), b = cam.w2p({x, gy1});
            cv.linePx(a.x, a.y, b.x, b.y, st.grid, 1);
        }
        for (double y = gy0; y <= gy1 + 1e-9; y += step) {
            Vec2 a = cam.w2p({gx0, y}), b = cam.w2p({gx1, y});
            cv.linePx(a.x, a.y, b.x, b.y, st.grid, 1);
        }
    }

    // Material fills: outer sheet, then hollow holes, then islands.
    for (const Contour& c : p.contours) {
        if (c.role != ROLE_OUTER) continue;
        cv.fillPolygonPx(toPixels(cam, [&] {
            std::vector<Vec2> v;
            v.reserve(c.pointCount());
            for (int i = 0; i < c.pointCount(); ++i) v.push_back(c.at(i));
            return v;
        }()), st.outerFill, 1.0);
    }
    for (const Contour& c : p.contours) {
        if (c.role == ROLE_OUTER) continue;
        Color fill = c.role == ROLE_ISLAND ? st.islandFill : st.holeFill;
        std::vector<Vec2> v;
        v.reserve(c.pointCount());
        for (int i = 0; i < c.pointCount(); ++i) v.push_back(c.at(i));
        cv.fillPolygonPx(toPixels(cam, v), fill, 1.0);
    }

    // Contour edges. Dense polylines are drawn as-is; sub-pixel segments cost
    // little and at zoom the same loop reveals the sampled edge structure.
    int strokeW = std::max(1, static_cast<int>(std::lround(st.strokeMm * cam.scale)));
    strokeW = std::min(4, strokeW);
    for (const Contour& c : p.contours) {
        Color col = c.role == ROLE_OUTER ? st.outerStroke
                    : c.role == ROLE_ISLAND ? st.islandStroke : st.holeStroke;
        std::vector<Vec2> v;
        v.reserve(c.pointCount());
        for (int i = 0; i < c.pointCount(); ++i) v.push_back(c.at(i));
        cv.strokePolygonPx(toPixels(cam, v), true, col, strokeW);
    }

    // Feature markers + ASCII tags (bitmap font has no CJK glyphs; the SVG
    // previews carry the original Chinese descriptions).
    if (st.drawFeatures) {
        int fscale = cam.scale >= 10 ? 2 : 1;
        for (const Feature& f : p.features) {
            Vec2 q = cam.w2p({f.x, f.y});
            double rad = std::max(3.0, 0.55 * cam.scale);
            cv.discPx(q.x, q.y, rad, st.feature, 0.85);
            cv.ringPx(q.x, q.y, rad + 2.0, st.feature, 1);
            std::string label = std::string(featureShort(f.kind));
            if (f.width > 0.01) label += " W=" + fmtNum(f.width, 1);
            cv.labelPill(q.x + rad + 5, q.y - 6, label, Color(255, 255, 255),
                         fscale, Color(127, 0, 0), 0.8);
        }
    }

    // Slot anchor markers.
    if (st.drawSlotMarkers) {
        for (const Slot& s : ds.slots) {
            if (s.pattern != pi) continue;
            Vec2 q = cam.w2p(s.anchor);
            bool focus = static_cast<int>(s.id) == focusSlot;
            Color mc = focus ? st.focusStroke : st.slotMarker;
            double r = focus ? 7.0 : 4.0;
            cv.linePx(q.x - r, q.y, q.x + r, q.y, mc, focus ? 2 : 1);
            cv.linePx(q.x, q.y - r, q.x, q.y + r, mc, focus ? 2 : 1);
            if (focus) cv.ringPx(q.x, q.y, r + 5, st.focusStroke, 2);
            if (cam.scale >= 6 || focus) {
                int sc = focus ? 2 : 1;
                cv.labelPill(q.x + 8, q.y + 6, "S" + std::to_string(s.id),
                             Color(40, 40, 40), sc, Color(255, 255, 255), 0.75);
            }
        }
    }

    // Selected placements (alternative winners at their canonical edge seats).
    const PlacementView* focusView = nullptr;
    if (overlays) {
        for (const PlacementView& pv : *overlays) {
            if (pv.pattern != pi || !pv.piece) continue;
            bool focus = static_cast<int>(pv.slot) == focusSlot;
            if (focus) focusView = &pv;
            std::vector<Vec2> w = worldPolygon(*pv.piece, pv.pose);
            std::vector<Vec2> q = toPixels(cam, w);
            Color fill = focus ? st.focusFill : st.pieceFill;
            Color stroke = focus ? st.focusStroke : st.pieceStroke;
            cv.fillPolygonPx(q, fill, focus ? 0.42 : 0.26);
            cv.strokePolygonPx(q, true, stroke, focus ? 3 : 2);
            if (st.drawOverlayLabels) {
                Vec2 cen{0, 0};
                for (const Vec2& wp : w) cen = cen + wp;
                cen = cen * (1.0 / w.size());
                Vec2 cq = cam.w2p(cen);
                // Skip labels for pieces mostly outside the current view;
                // clamping them to the edge would produce floating tags.
                if (cq.x < -80.0 || cq.x > cv.width + 80.0 ||
                    cq.y < -40.0 || cq.y > cv.height + 40.0) {
                    continue;
                }
                int tscale = cam.scale >= 10 ? 2 : 1;
                std::string label = pv.pieceId + " C=" + fmtNum(pv.clearance, cam.scale >= 10 ? 3 : 2);
                int tw = cv.textWidth(label, tscale);
                double lx = std::max(4.0, std::min(static_cast<double>(cv.width - tw - 10), cq.x - tw * 0.5));
                double ly = std::max(4.0, std::min(static_cast<double>(cv.height - 20), cq.y - 8));
                cv.labelPill(lx, ly, label, Color(255, 255, 255), tscale,
                             focus ? Color(120, 50, 0) : Color(10, 30, 80), 0.82);
            }
        }
    }

    // Focus slot: nominal required-clearance dimension along the seat normal.
    if (focusSlot >= 0) {
        const Slot* fs = nullptr;
        for (const Slot& s : ds.slots)
            if (s.id == static_cast<uint32_t>(focusSlot) && s.pattern == pi) { fs = &s; break; }
        if (fs) {
            Vec2 a = cam.w2p(fs->anchor);
            Vec2 b = cam.w2p(fs->anchor + fs->normal * fs->required);
            cv.linePx(a.x, a.y, b.x, b.y, st.dimension, 2);
            Vec2 tScreen = cam.w2p(fs->anchor + fs->tangent * 0.8) -
                           cam.w2p(fs->anchor - fs->tangent * 0.8);
            double tl = std::hypot(tScreen.x, tScreen.y);
            if (tl > 1e-6) {
                double ux = tScreen.x / tl * 7.0, uy = tScreen.y / tl * 7.0;
                cv.linePx(a.x - ux, a.y - uy, a.x + ux, a.y + uy, st.dimension, 2);
                cv.linePx(b.x - ux, b.y - uy, b.x + ux, b.y + uy, st.dimension, 2);
            }
            std::string dlabel = "REQ " + fmtNum(fs->required, 2) + " MM";
            int dw = cv.textWidth(dlabel, 2);
            double mx = (a.x + b.x) * 0.5;
            double my = (a.y + b.y) * 0.5;
            cv.labelPill(mx - 12 - dw, my - 26, dlabel,
                         Color(255, 255, 255), 2, Color(127, 0, 0), 0.85);
            if (!focusView) {
                cv.labelPill(a.x + 10, a.y + 14, "NO CATALOG PIECE FITS THIS SEAT",
                             Color(255, 255, 255), 2, Color(120, 0, 0), 0.9);
            }
        }
    }

    // HUD.
    std::string hud = p.id + " " + p.name + "  edges=" + std::to_string(p.edgeCount()) +
                      "  zoom=" + fmtNum(cam.scale, 2) + " PX/MM";
    cv.labelPill(12, 10, hud, Color(30, 30, 30), 2, Color(255, 255, 255), 0.8);
    std::string hint = "WHEEL ZOOM  DRAG PAN  N/P PATTERN  [/] SLOT  F FIT  S SNAP  Q QUIT";
    int hw = cv.textWidth(hint, 1);
    cv.labelPill(cv.width - hw - 12, cv.height - 26, hint,
                 Color(40, 40, 40), 1, Color(255, 255, 255), 0.7);
}

bool renderPatternPng(const std::string& path, const Dataset& ds, uint32_t pi,
                      int width, int height, const Camera* camIn, const RenderStyle& style,
                      const std::vector<PlacementView>* overlays, int focusSlot) {
    if (pi >= ds.patterns.size() || width <= 0 || height <= 0) return false;
    Canvas cv(width, height, style.bg);
    Camera cam;
    if (camIn) {
        cam = *camIn;
        cam.w = width;
        cam.h = height;
    } else {
        cam.w = width;
        cam.h = height;
        cam.fitPattern(ds.patterns[pi], 40.0);
    }
    drawPattern(cv, ds, pi, cam, style, overlays, focusSlot);
    return writePng(path, cv);
}

bool renderSlotCropPng(const std::string& path, const Dataset& ds,
                        const PlacementView& pv, int width, int height, double pxPerMm) {
    if (pv.pattern >= ds.patterns.size() || !pv.piece) return false;
    const Slot* fs = nullptr;
    for (const Slot& s : ds.slots)
        if (s.id == pv.slot && s.pattern == pv.pattern) { fs = &s; break; }

    std::vector<Vec2> w = worldPolygon(*pv.piece, pv.pose);
    double x0 = 1e300, y0 = 1e300, x1 = -1e300, y1 = -1e300;
    for (const Vec2& q : w) {
        x0 = std::min(x0, q.x); x1 = std::max(x1, q.x);
        y0 = std::min(y0, q.y); y1 = std::max(y1, q.y);
    }
    if (fs) {
        x0 = std::min(x0, fs->anchor.x); x1 = std::max(x1, fs->anchor.x);
        y0 = std::min(y0, fs->anchor.y); y1 = std::max(y1, fs->anchor.y);
        double reach = fs->required + 8.0;
        Vec2 far = fs->anchor + fs->normal * reach;
        x0 = std::min(x0, far.x); x1 = std::max(x1, far.x);
        y0 = std::min(y0, far.y); y1 = std::max(y1, far.y);
    }
    double pad = std::max(6.0, pv.clearance + 5.0);
    x0 -= pad; y0 -= pad; x1 += pad; y1 += pad;

    Camera cam;
    cam.w = width;
    cam.h = height;
    if (pxPerMm > 0.0) {
        cam.scale = pxPerMm;
        cam.cx = (x0 + x1) * 0.5;
        cam.cy = (y0 + y1) * 0.5;
        // Keep the requested scale but centre on the rect.
    } else {
        cam.fitRect(x0, y0, x1, y1, 40.0);
    }
    RenderStyle st;
    st.drawGrid = true;
    st.drawOverlayLabels = true;
    Canvas cv(width, height, st.bg);
    std::vector<PlacementView> one = {pv};
    drawPattern(cv, ds, pv.pattern, cam, st, &one, static_cast<int>(pv.slot));
    return writePng(path, cv);
}

// ---------------------------------------------------------------------------
// SVG export
// ---------------------------------------------------------------------------

static std::string svgPath(const Contour& c, int stride) {
    std::string d;
    int n = c.pointCount();
    bool first = true;
    for (int i = 0; i < n; i += stride) {
        Vec2 q = c.at(i);
        d += (first ? "M" : "L") + fmtNum(q.x, 3) + " " + fmtNum(-q.y, 3);
        first = false;
    }
    d += "Z";
    return d;
}

std::string patternToSvg(const Dataset& ds, uint32_t pi,
                         const std::vector<PlacementView>* overlays,
                         int width, int focusSlot) {
    if (pi >= ds.patterns.size()) return "";
    const Pattern& p = ds.patterns[pi];
    double pad = 10.0;
    double x0 = p.minx - pad, yTop = p.maxy + pad;
    double W = (p.maxx - p.minx) + 2 * pad;
    double H = (p.maxy - p.miny) + 2 * pad;
    int height = static_cast<int>(width * H / W);
    std::string s;
    s += "<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"" + std::to_string(width) +
         "\" height=\"" + std::to_string(height) + "\" viewBox=\"" + fmtNum(x0, 3) + " " +
         fmtNum(-yTop, 3) + " " + fmtNum(W, 3) + " " + fmtNum(H, 3) + "\">\n";
    s += "<rect x=\"" + fmtNum(x0, 3) + "\" y=\"" + fmtNum(-yTop, 3) +
         "\" width=\"" + fmtNum(W, 3) + "\" height=\"" + fmtNum(H, 3) + "\" fill=\"#f8f6f1\"/>\n";

    int stride = std::max(1, [&] { int n = 0; for (const auto& c : p.contours) n = std::max(n, c.pointCount()); return n; }() / 3000);

    for (const Contour& c : p.contours)
        if (c.role == ROLE_OUTER)
            s += "<path d=\"" + svgPath(c, stride) + "\" fill=\"#f3e2c7\"/>\n";
    for (const Contour& c : p.contours) {
        if (c.role == ROLE_OUTER) continue;
        s += "<path d=\"" + svgPath(c, stride) + "\" fill=\"" +
             std::string(c.role == ROLE_ISLAND ? "#d9ead3" : "#ffffff") + "\"/>\n";
    }
    for (const Contour& c : p.contours) {
        std::string col = c.role == ROLE_OUTER ? "#8a6d3b"
                        : c.role == ROLE_ISLAND ? "#2e7d32" : "#1f4e79";
        double sw = std::max(0.2, W / width * 1.6);
        s += "<path d=\"" + svgPath(c, stride) + "\" fill=\"none\" stroke=\"" + col +
             "\" stroke-width=\"" + fmtNum(sw, 3) + "\" stroke-linejoin=\"round\"/>\n";
    }
    for (const Feature& f : p.features) {
        s += "<circle cx=\"" + fmtNum(f.x, 3) + "\" cy=\"" + fmtNum(-f.y, 3) +
             "\" r=\"2.6\" fill=\"#d32f2f\"/>\n";
    }
    for (const Slot& sl : ds.slots) {
        if (sl.pattern != pi) continue;
        bool focus = static_cast<int>(sl.id) == focusSlot;
        s += "<circle cx=\"" + fmtNum(sl.anchor.x, 3) + "\" cy=\"" + fmtNum(-sl.anchor.y, 3) +
             "\" r=\"" + fmtNum(focus ? 4.5 : 2.2, 2) + "\" fill=\"none\" stroke=\"" +
             (focus ? "#e65100" : "#555") + "\" stroke-width=\"" + (focus ? "1.2" : "0.7") + "\"/>\n";
    }
    if (overlays) {
        for (const PlacementView& pv : *overlays) {
            if (pv.pattern != pi || !pv.piece) continue;
            bool focus = static_cast<int>(pv.slot) == focusSlot;
            std::vector<Vec2> w = worldPolygon(*pv.piece, pv.pose);
            std::string d;
            for (size_t i = 0; i < w.size(); ++i)
                d += (i ? "L" : "M") + fmtNum(w[i].x, 3) + " " + fmtNum(-w[i].y, 3);
            d += "Z";
            s += "<path d=\"" + d + "\" fill=\"" + (focus ? "#ff9800" : "#4285f4") +
                 "\" fill-opacity=\"" + (focus ? "0.45" : "0.22") + "\" stroke=\"" +
                 (focus ? "#e65100" : "#0d47a1") + "\" stroke-width=\"" +
                 fmtNum(focus ? 0.5 : 0.3, 2) + "\"/>\n";
            Vec2 cen{0, 0};
            for (const Vec2& q : w) cen = cen + q;
            cen = cen * (1.0 / w.size());
            s += "<text x=\"" + fmtNum(cen.x, 3) + "\" y=\"" + fmtNum(-cen.y, 3) +
                 "\" font-family=\"monospace\" font-size=\"5\" fill=\"#0d47a1\">" +
                 pv.pieceId + " c=" + fmtNum(pv.clearance, 2) + "</text>\n";
        }
    }
    s += "<text x=\"" + fmtNum(x0 + 2, 3) + "\" y=\"" + fmtNum(-yTop + 14, 3) +
         "\" font-family=\"monospace\" font-size=\"11\" fill=\"#222\">" +
         p.id + " " + p.name + " edges=" + std::to_string(p.edgeCount()) + "</text>\n";
    s += "</svg>\n";
    return s;
}

// ---------------------------------------------------------------------------
// Liner fitting verification rendering
// ---------------------------------------------------------------------------

namespace {

const Color kLinerFillOk(213, 232, 205);
const Color kLinerFillBad(246, 214, 210);
const Color kLinerFillMute(231, 231, 228);
const Color kLinerStrokeOk(46, 125, 50);
const Color kLinerStrokeBad(183, 28, 28);
const Color kHoleStroke(31, 78, 121);
const Color kDimRed(211, 47, 47);

std::vector<Vec2> linerWorldPoints(const LinerCorpus& corpus, uint32_t holeIdx,
                                   uint32_t linerIdx) {
    std::vector<Vec2> w = decodeContour(corpus.liners[linerIdx].outline);
    const Pose& j = corpus.holes[holeIdx].jitter;
    for (Vec2& p : w) p = transformPoint(j, p);
    return w;
}

}  // namespace

void drawLinerCombo(Canvas& cv, const LinerCorpus& corpus, uint32_t holeIdx,
                    uint32_t linerIdx, const ComboResult* res, const std::string& tagId,
                    Camera& cam) {
    const LinerHole& h = corpus.holes[holeIdx];
    const Liner& ln = corpus.liners[linerIdx];
    cam.w = cv.width;
    cam.h = cv.height;
    cv.clear(Color(248, 246, 241));

    std::vector<Vec2> lw = linerWorldPoints(corpus, holeIdx, linerIdx);
    std::vector<Vec2> hw = decodeContour(h.outline);
    std::vector<Vec2> lp = toPixels(cam, lw);
    std::vector<Vec2> hp = toPixels(cam, hw);

    bool exposed = res && res->verdict == VERDICT_EXPOSED;
    bool mismatch = res && res->verdict == VERDICT_GRADE_MISMATCH;
    Color linerFill = exposed ? kLinerFillBad : mismatch ? kLinerFillMute : kLinerFillOk;
    Color linerStroke = exposed ? kLinerStrokeBad : kLinerStrokeOk;
    cv.fillPolygonPx(lp, linerFill, 1.0);
    cv.strokePolygonPx(lp, true, linerStroke, 2);
    cv.fillPolygonPx(hp, Color(255, 255, 255), 1.0);
    cv.strokePolygonPx(hp, true, kHoleStroke, 2);

    if (res && !mismatch) {
        // Narrowest overlap dimension between the hole edge and the liner edge.
        Vec2 a = cam.w2p({res->hx, res->hy});
        Vec2 b = cam.w2p({res->lx, res->ly});
        cv.linePx(a.x, a.y, b.x, b.y, kDimRed, 2);
        cv.ringPx(a.x, a.y, 5.0, kDimRed, 2);
        cv.ringPx(b.x, b.y, 4.0, kDimRed, 1);
        std::string dl = "MIN " + fmtNum(res->overlap, 3) + " MM";
        cv.labelPill((a.x + b.x) * 0.5 + 8, (a.y + b.y) * 0.5 - 18, dl,
                     Color(255, 255, 255), 2, Color(127, 0, 0), 0.85);
        if (res->hasExposure) {
            Vec2 e = cam.w2p({res->exposedX, res->exposedY});
            cv.discPx(e.x, e.y, 6.0, kLinerStrokeBad, 0.9);
            cv.ringPx(e.x, e.y, 10.0, kLinerStrokeBad, 2);
            cv.labelPill(e.x + 12, e.y - 8,
                         "EXPOSED " + fmtNum(res->exposedDepth, 2) + " MM",
                         Color(255, 255, 255), 2, Color(150, 0, 0), 0.9);
        }
    }

    std::string hud = h.id + " G" + std::to_string(h.grade) + "  " + ln.id +
                      "  " + linerVerdictName(res ? res->verdict : VERDICT_GRADE_MISMATCH);
    if (res && !mismatch)
        hud += "  OVL " + fmtNum(res->overlap, 3) + " / REQ " + fmtNum(h.required, 2);
    cv.labelPill(12, 10, hud, Color(30, 30, 30), 2, Color(255, 255, 255), 0.85);
    if (!tagId.empty())
        cv.labelPill(12, 34, tagId + "  SIGNED", Color(255, 255, 255), 2,
                     Color(0, 90, 40), 0.88);
    if (exposed)
        cv.labelPill(12, 34, "REJECT - RETURN TO VENDOR", Color(255, 255, 255), 2,
                     Color(150, 0, 0), 0.9);
}

bool renderLinerDetailPng(const std::string& path, const LinerCorpus& corpus,
                          uint32_t holeIdx, uint32_t linerIdx, const ComboResult& res,
                          const std::string& tagId, int w, int h,
                          double cx, double cy, double scale) {
    if (holeIdx >= corpus.holes.size() || linerIdx >= corpus.liners.size()) return false;
    Canvas cv(w, h, Color(248, 246, 241));
    Camera cam;
    cam.w = w;
    cam.h = h;
    if (scale > 0.0) {
        cam.scale = scale;
        cam.cx = cx;
        cam.cy = cy;
    } else {
        // Auto-fit the whole combo so the recalled tag shows full context.
        std::vector<Vec2> lw = linerWorldPoints(corpus, holeIdx, linerIdx);
        std::vector<Vec2> hw = decodeContour(corpus.holes[holeIdx].outline);
        double x0 = 1e300, y0 = 1e300, x1 = -1e300, y1 = -1e300;
        for (const Vec2& p : lw) {
            x0 = std::min(x0, p.x); x1 = std::max(x1, p.x);
            y0 = std::min(y0, p.y); y1 = std::max(y1, p.y);
        }
        for (const Vec2& p : hw) {
            x0 = std::min(x0, p.x); x1 = std::max(x1, p.x);
            y0 = std::min(y0, p.y); y1 = std::max(y1, p.y);
        }
        cam.fitRect(x0, y0, x1, y1, 60.0);
    }
    drawLinerCombo(cv, corpus, holeIdx, linerIdx, &res, tagId, cam);
    return writePng(path, cv);
}

bool renderLinerCatalogPng(const std::string& path, const LinerCorpus& corpus, int cellPx) {
    int cols = static_cast<int>(LINER_GRADE_COUNT);
    int rows = 2;
    Canvas cv(cols * cellPx, rows * (cellPx + 26), Color(248, 246, 241));
    for (const Liner& ln : corpus.liners) {
        int col = static_cast<int>(ln.grade) - 1;
        int row = ln.side == SIDE_L ? 0 : 1;
        std::vector<Vec2> pts = decodeContour(ln.outline);
        Camera cam;
        cam.w = cellPx;
        cam.h = cellPx;
        double x0 = 1e300, y0 = 1e300, x1 = -1e300, y1 = -1e300;
        for (const Vec2& p : pts) {
            x0 = std::min(x0, p.x); x1 = std::max(x1, p.x);
            y0 = std::min(y0, p.y); y1 = std::max(y1, p.y);
        }
        cam.fitRect(x0, y0, x1, y1, 16.0);
        // Translate the cell-local camera into the sheet.
        Camera cellCam = cam;
        std::vector<Vec2> px;
        px.reserve(pts.size());
        for (const Vec2& p : pts) {
            Vec2 q = cellCam.w2p(p);
            px.push_back({q.x + col * cellPx, q.y + row * (cellPx + 26)});
        }
        cv.fillPolygonPx(px, ln.side == SIDE_L ? Color(222, 235, 247) : Color(235, 226, 240), 1.0);
        cv.strokePolygonPx(px, true, Color(31, 78, 121), 2);
        std::string lab = ln.id + "  G" + std::to_string(ln.grade) +
                          (ln.side == SIDE_L ? " LEFT" : " RIGHT");
        cv.labelPill(col * cellPx + 8, row * (cellPx + 26) + cellPx + 6, lab,
                     Color(30, 30, 30), 2, Color(255, 255, 255), 0.85);
    }
    return writePng(path, cv);
}

bool renderLinerHoleGridPng(const std::string& path, const LinerCorpus& corpus,
                            const std::vector<uint8_t>& defectFlags, int maxCells,
                            const std::vector<uint32_t>* indices) {
    int cols = 8;
    int cellPx = 170;
    int count = indices ? std::min<int>(maxCells, static_cast<int>(indices->size()))
                        : std::min<int>(maxCells, static_cast<int>(corpus.holes.size()));
    int rows = (count + cols - 1) / cols;
    Canvas cv(cols * cellPx, rows * (cellPx + 18), Color(248, 246, 241));
    for (int i = 0; i < count; ++i) {
        uint32_t hi = indices ? (*indices)[i] : static_cast<uint32_t>(i);
        if (hi >= corpus.holes.size()) continue;
        const LinerHole& h = corpus.holes[hi];
        int col = i % cols, row = i / cols;
        std::vector<Vec2> pts = decodeContour(h.outline);
        Camera cam;
        cam.w = cellPx;
        cam.h = cellPx;
        double x0 = 1e300, y0 = 1e300, x1 = -1e300, y1 = -1e300;
        for (const Vec2& p : pts) {
            x0 = std::min(x0, p.x); x1 = std::max(x1, p.x);
            y0 = std::min(y0, p.y); y1 = std::max(y1, p.y);
        }
        cam.fitRect(x0, y0, x1, y1, 12.0);
        bool defect = hi < defectFlags.size() && defectFlags[hi];
        std::vector<Vec2> px;
        px.reserve(pts.size());
        for (const Vec2& p : pts) {
            Vec2 q = cam.w2p(p);
            px.push_back({q.x + col * cellPx, q.y + row * (cellPx + 18)});
        }
        cv.fillPolygonPx(px, Color(255, 255, 255), 1.0);
        cv.strokePolygonPx(px, true, defect ? kLinerStrokeBad : kHoleStroke, defect ? 3 : 1);
        cv.labelPill(col * cellPx + 6, row * (cellPx + 18) + cellPx + 3,
                     h.id + " G" + std::to_string(h.grade),
                     defect ? Color(150, 0, 0) : Color(40, 40, 40), 1,
                     Color(255, 255, 255), 0.8);
    }
    return writePng(path, cv);
}

}  // namespace nest
