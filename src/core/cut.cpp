#include "nest/cut.h"

#include "nest/json_writer.h"
#include "nest/render.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <vector>

namespace nest {

namespace {

struct RasterGrid {
    int w = 0, h = 0;
    std::vector<uint8_t> m;
    void resize(int W, int H) {
        w = W; h = H;
        m.assign(static_cast<size_t>(W) * H, 0);
    }
    uint8_t& at(int x, int y) { return m[static_cast<size_t>(y) * w + x]; }
    uint8_t get(int x, int y) const {
        if (x < 0 || y < 0 || x >= w || y >= h) return 0;
        return m[static_cast<size_t>(y) * w + x];
    }
};

struct CropRect {
    double x0, y1;  // world coords of top-left corner (y1 = max world y)
    double scale;   // pixels per mm
    int w, h;
    double px(double x) const { return (x - x0) * scale; }
    double py(double y) const { return (y1 - y) * scale; }
};

// Scanline polygon fill into a binary grid using pixel-center sampling.
void rasterPolygon(RasterGrid& g, const std::vector<Vec2>& world, const CropRect& cr) {
    int n = static_cast<int>(world.size());
    if (n < 3) return;
    std::vector<Vec2> p(n);
    double minY = 1e300, maxY = -1e300;
    for (int i = 0; i < n; ++i) {
        p[i] = {cr.px(world[i].x), cr.py(world[i].y)};
        minY = std::min(minY, p[i].y);
        maxY = std::max(maxY, p[i].y);
    }
    int y0 = std::max(0, static_cast<int>(std::floor(minY)));
    int y1 = std::min(g.h - 1, static_cast<int>(std::ceil(maxY)) - 1);
    if (y1 < y0) return;
    std::vector<double> xs;
    xs.reserve(n);
    for (int y = y0; y <= y1; ++y) {
        double sy = y + 0.5;
        xs.clear();
        for (int i = 0; i < n; ++i) {
            const Vec2& a = p[i];
            const Vec2& b = p[(i + 1) % n];
            if ((a.y <= sy && b.y > sy) || (b.y <= sy && a.y > sy)) {
                double t = (sy - a.y) / (b.y - a.y);
                xs.push_back(a.x + t * (b.x - a.x));
            }
        }
        std::sort(xs.begin(), xs.end());
        for (size_t k = 0; k + 1 < xs.size(); k += 2) {
            int xa = std::max(0, static_cast<int>(std::ceil(xs[k] - 0.5)));
            int xb = std::min(g.w - 1, static_cast<int>(std::floor(xs[k + 1] - 0.5)));
            for (int x = xa; x <= xb; ++x) g.at(x, y) = 1;
        }
    }
}

// Bresenham line plot into a binary source grid.
void plotLine(RasterGrid& g, double x0, double y0, double x1, double y1) {
    int X0 = static_cast<int>(std::lround(x0)), Y0 = static_cast<int>(std::lround(y0));
    int X1 = static_cast<int>(std::lround(x1)), Y1 = static_cast<int>(std::lround(y1));
    int dx = std::abs(X1 - X0), dy = std::abs(Y1 - Y0);
    int sx = X0 < X1 ? 1 : -1, sy = Y0 < Y1 ? 1 : -1;
    int err = dx - dy;
    for (;;) {
        if (X0 >= 0 && Y0 >= 0 && X0 < g.w && Y0 < g.h) g.at(X0, Y0) = 1;
        if (X0 == X1 && Y0 == Y1) break;
        int e2 = 2 * err;
        if (e2 > -dy) { err -= dy; X0 += sx; }
        if (e2 < dx) { err += dx; Y0 += sy; }
    }
}

// Exact squared Euclidean distance transform (Felzenszwalb parabolic 1D).
// src=1 marks zero-distance source pixels. Returns squared pixel distances.
std::vector<double> edtToSources(const RasterGrid& src) {
    const int W = src.w, H = src.h;
    const double BIG = 1e12;
    std::vector<double> f(static_cast<size_t>(W) * H);
    for (size_t i = 0; i < f.size(); ++i) f[i] = src.m[i] ? 0.0 : BIG;

    std::vector<double> d(std::max(W, H));
    std::vector<double> z(std::max(W, H) + 1);
    std::vector<int> v(std::max(W, H));

    auto dt1d = [&](const double* in, int n, double* out) {
        int k = 0;
        v[0] = 0;
        z[0] = -1e300;
        z[1] = 1e300;
        for (int q = 1; q < n; ++q) {
            double fq = in[q] + static_cast<double>(q) * q;
            double fv = in[v[k]] + static_cast<double>(v[k]) * v[k];
            double s = (fq - fv) / (2.0 * q - 2.0 * v[k]);
            while (k > 0 && s <= z[k]) {
                --k;
                fv = in[v[k]] + static_cast<double>(v[k]) * v[k];
                s = (fq - fv) / (2.0 * q - 2.0 * v[k]);
            }
            ++k;
            v[k] = q;
            z[k] = s;
            z[k + 1] = 1e300;
        }
        int kk = 0;
        for (int q = 0; q < n; ++q) {
            while (z[kk + 1] < q) ++kk;
            double dq = q - v[kk];
            out[q] = dq * dq + in[v[kk]];
        }
    };

    // Transform along X (rows).
    std::vector<double> tmp(static_cast<size_t>(W) * H);
    for (int y = 0; y < H; ++y)
        dt1d(f.data() + static_cast<size_t>(y) * W, W,
             tmp.data() + static_cast<size_t>(y) * W);
    // Transform along Y (columns), in place into f.
    std::vector<double> colIn(H), colOut(H);
    for (int x = 0; x < W; ++x) {
        for (int y = 0; y < H; ++y) colIn[y] = tmp[static_cast<size_t>(y) * W + x];
        dt1d(colIn.data(), H, colOut.data());
        for (int y = 0; y < H; ++y) f[static_cast<size_t>(y) * W + x] = colOut[y];
    }
    return f;
}

bool isBoundary(const RasterGrid& g, int x, int y) {
    if (!g.get(x, y)) return false;
    return !g.get(x - 1, y) || !g.get(x + 1, y) || !g.get(x, y - 1) || !g.get(x, y + 1);
}

std::string formatDouble(double v, int d = 3) {
    char buf[64];
    std::snprintf(buf, sizeof(buf), "%.*f", d, v);
    return std::string(buf);
}

std::string escapeXml(const std::string& s) {
    std::string o;
    for (char c : s) {
        if (c == '&') o += "&amp;";
        else if (c == '<') o += "&lt;";
        else if (c == '>') o += "&gt;";
        else o += c;
    }
    return o;
}

}  // namespace

CutReport runCutVerification(const Dataset& ds, const std::vector<CutSelectionRef>& refs,
                            const CutOptions& opt, const std::string& jsonPath,
                            const std::string& svgPath, const std::string& shotDir) {
    CutReport report;
    std::error_code ec;
    if (opt.writeShots && !shotDir.empty())
        std::filesystem::create_directories(shotDir, ec);
    if (!jsonPath.empty())
        std::filesystem::create_directories(
            std::filesystem::path(jsonPath).parent_path(), ec);
    if (!svgPath.empty())
        std::filesystem::create_directories(
            std::filesystem::path(svgPath).parent_path(), ec);

    const double k = opt.kerfMm * 0.5;

    for (const CutSelectionRef& ref : refs) {
        CutItem item;
        item.slot = ref.slot;
        item.pattern = ref.pattern;
        item.piece = ref.piece;
        item.selectedId = ref.pieceId;
        item.kernelClearance = ref.clearance;
        if (ref.pattern >= ds.patterns.size() || ref.piece >= ds.pieces.size()) {
            item.recognizedId = "?";
            report.items.push_back(item);
            continue;
        }
        const Pattern& pat = ds.patterns[ref.pattern];
        const Piece& selPiece = ds.pieces[ref.piece];
        item.patternId = pat.id;
        const Trial* selTrial = findTrial(ds, ref.slot, ref.piece);
        if (!selTrial) {
            item.recognizedId = "?";
            report.items.push_back(item);
            continue;
        }
        std::vector<Vec2> selWorld = transformedPiece(selPiece, selTrial->pose);

        // Crop rectangle covering the sample, the anchor and the seat reach.
        double x0 = 1e300, y0 = 1e300, x1 = -1e300, y1 = -1e300;
        for (const Vec2& q : selWorld) {
            x0 = std::min(x0, q.x); x1 = std::max(x1, q.x);
            y0 = std::min(y0, q.y); y1 = std::max(y1, q.y);
        }
        for (const Slot& s : ds.slots) {
            if (s.id == ref.slot && s.pattern == ref.pattern) {
                x0 = std::min(x0, s.anchor.x); x1 = std::max(x1, s.anchor.x);
                y0 = std::min(y0, s.anchor.y); y1 = std::max(y1, s.anchor.y);
                Vec2 far = s.anchor + s.normal * (s.required + opt.kerfMm + 6.0);
                x0 = std::min(x0, far.x); x1 = std::max(x1, far.x);
                y0 = std::min(y0, far.y); y1 = std::max(y1, far.y);
                break;
            }
        }
        double pad = std::max(5.0, ref.clearance + 4.0);
        x0 -= pad; y0 -= pad; x1 += pad; y1 += pad;

        CropRect cr;
        cr.scale = opt.pxPerMm;
        cr.w = std::max(64, static_cast<int>(std::ceil((x1 - x0) * cr.scale)));
        cr.h = std::max(64, static_cast<int>(std::ceil((y1 - y0) * cr.scale)));
        cr.x0 = x0;
        cr.y1 = y1;  // top = max world y
        // Recompute the actual covered world height from integer pixels.
        double coveredH = cr.h / cr.scale;
        cr.y1 = y0 + coveredH;  // keep bottom (y0) fixed: top = y0 + H_px/S

        RasterGrid sample;
        sample.resize(cr.w, cr.h);
        rasterPolygon(sample, selWorld, cr);

        // Wall curve sources: every pattern edge in (or near) the crop.
        RasterGrid wall;
        wall.resize(cr.w, cr.h);
        double wx0 = cr.x0 - 1.0, wy1 = cr.y1 + 1.0;
        double wx1 = cr.x0 + cr.w / cr.scale + 1.0;
        double wy0 = cr.y1 - cr.h / cr.scale - 1.0;
        for (const Contour& c : pat.contours) {
            int n = c.pointCount();
            for (int i = 0; i < n; ++i) {
                Vec2 a = c.at(i), b = c.at((i + 1) % n);
                if (std::max(a.x, b.x) < wx0 || std::min(a.x, b.x) > wx1 ||
                    std::max(a.y, b.y) < wy0 || std::min(a.y, b.y) > wy1)
                    continue;
                plotLine(wall, cr.px(a.x), cr.py(a.y), cr.px(b.x), cr.py(b.y));
            }
        }
        std::vector<double> wallEdt2 = edtToSources(wall);

        auto wallDistMm = [&](int x, int y) {
            return std::sqrt(wallEdt2[static_cast<size_t>(y) * cr.w + x]) / cr.scale;
        };

        // Independent nominal raster clearance: min boundary-pixel distance
        // from the rendered sample outline to the rasterised pattern edges.
        double rasterGap = 1e300;
        for (int y = 0; y < cr.h; ++y)
            for (int x = 0; x < cr.w; ++x)
                if (isBoundary(sample, x, y))
                    rasterGap = std::min(rasterGap, wallDistMm(x, y));
        item.rasterClearance = rasterGap;

        // Kerfed sample: erode the nominal sample by half-kerf k via EDT to
        // the outside background, then measure its outline to the nominal wall.
        RasterGrid outsideSrc;
        outsideSrc.resize(cr.w, cr.h);
        for (size_t i = 0; i < sample.m.size(); ++i) outsideSrc.m[i] = sample.m[i] ? 0 : 1;
        std::vector<double> outEdt2 = edtToSources(outsideSrc);
        double kPx = k * cr.scale;
        RasterGrid kerfed;
        kerfed.resize(cr.w, cr.h);
        for (int y = 0; y < cr.h; ++y)
            for (int x = 0; x < cr.w; ++x) {
                size_t idx = static_cast<size_t>(y) * cr.w + x;
                if (sample.m[idx] && std::sqrt(outEdt2[idx]) >= kPx) kerfed.m[idx] = 1;
            }
        double cutRaw = 1e300;
        for (int y = 0; y < cr.h; ++y)
            for (int x = 0; x < cr.w; ++x)
                if (isBoundary(kerfed, x, y))
                    cutRaw = std::min(cutRaw, wallDistMm(x, y));
        item.cutGapRaw = cutRaw;
        item.cutClearance = cutRaw - k;
        item.clearanceError = std::fabs(item.cutClearance - ref.clearance);
        item.clearanceOk = std::fabs(item.rasterClearance - ref.clearance) <= opt.rasterTolMm &&
                           item.clearanceError <= opt.cutTolMm;

        // Piece recognition by raster template IoU across the whole catalog,
        // each candidate at its own canonical seat pose for this slot.
        RasterGrid tmpl;
        tmpl.resize(cr.w, cr.h);
        double bestIou = -1.0, secondIou = -1.0;
        uint32_t bestPi = UINT32_MAX, secondPi = UINT32_MAX;
        uint64_t inter = 0, unionCnt = 0;
        for (uint32_t pi = 0; pi < ds.pieces.size(); ++pi) {
            const Trial* tt = findTrial(ds, ref.slot, pi);
            if (!tt) continue;
            std::vector<Vec2> pw = transformedPiece(ds.pieces[pi], tt->pose);
            std::fill(tmpl.m.begin(), tmpl.m.end(), 0);
            rasterPolygon(tmpl, pw, cr);
            uint64_t interCnt = 0, unionCntPi = 0;
            for (size_t i = 0; i < tmpl.m.size(); ++i) {
                int s = sample.m[i], t = tmpl.m[i];
                if (s && t) ++interCnt;
                if (s || t) ++unionCntPi;
            }
            double iou = unionCntPi ? static_cast<double>(interCnt) / unionCntPi : 0.0;
            if (iou > bestIou) {
                secondIou = bestIou; secondPi = bestPi;
                bestIou = iou; bestPi = pi;
            } else if (iou > secondIou) {
                secondIou = iou; secondPi = pi;
            }
            if (pi == ref.piece) { inter = interCnt; unionCnt = unionCntPi; }
        }
        item.iou = bestIou;
        item.recognizedId = bestPi < ds.pieces.size() ? ds.pieces[bestPi].id : "?";
        item.secondId = secondPi < ds.pieces.size() ? ds.pieces[secondPi].id : "-";
        item.secondIou = secondIou;
        item.idMatch = item.recognizedId == ref.pieceId;
        (void)inter; (void)unionCnt;

        // Annotated crop PNG via the shared software renderer.
        if (opt.writeShots && !shotDir.empty()) {
            PlacementView pv;
            pv.slot = ref.slot;
            pv.pattern = ref.pattern;
            pv.pieceIndex = ref.piece;
            pv.pieceId = ref.pieceId;
            pv.clearance = ref.clearance;
            pv.piece = &selPiece;
            pv.pose = selTrial->pose;
            char fname[160];
            std::snprintf(fname, sizeof(fname), "slot%03u_%s_%s.png",
                          ref.slot, pat.id.c_str(), ref.pieceId.c_str());
            item.shotFile = fname;
            std::string full = shotDir + "/" + fname;
            renderSlotCropPng(full, ds, pv, opt.shotSize, opt.shotSize, 0.0);
        }

        report.items.push_back(item);
    }

    report.itemCount = report.items.size();
    for (const CutItem& it : report.items) {
        if (it.idMatch) ++report.idMatches;
        if (it.clearanceOk) ++report.clearancePass;
        report.maxClearanceError = std::max(report.maxClearanceError, it.clearanceError);
        report.meanClearanceError += it.clearanceError;
    }
    if (report.itemCount)
        report.meanClearanceError /= static_cast<double>(report.itemCount);
    report.pass = report.idMatches == report.itemCount &&
                  report.clearancePass == report.itemCount;

    // ---- JSON report ----
    if (!jsonPath.empty()) {
        JsonWriter j;
        j.beginObject();
        j.key("schema").string("nest-cut-oracle/1");
        j.key("kerf_mm").number(opt.kerfMm, 4);
        j.key("half_kerf_mm").number(k, 4);
        j.key("px_per_mm").number(opt.pxPerMm, 2);
        j.key("raster_tol_mm").number(opt.rasterTolMm, 4);
        j.key("cut_tol_mm").number(opt.cutTolMm, 4);
        j.key("summary").beginObject();
        j.key("items").integer(static_cast<int64_t>(report.itemCount));
        j.key("id_matches").integer(static_cast<int64_t>(report.idMatches));
        j.key("id_match_rate").number(report.itemCount ?
              static_cast<double>(report.idMatches) / report.itemCount : 0.0, 6);
        j.key("clearance_pass").integer(static_cast<int64_t>(report.clearancePass));
        j.key("max_clearance_error_mm").number(report.maxClearanceError, 6);
        j.key("mean_clearance_error_mm").number(report.meanClearanceError, 6);
        j.key("pass").boolean(report.pass);
        j.endObject();
        j.key("items").beginArray();
        for (const CutItem& it : report.items) {
            j.beginObject();
            j.key("slot").integer(it.slot);
            j.key("pattern").integer(it.pattern);
            j.key("pattern_id").string(it.patternId);
            j.key("selected_piece").integer(it.piece);
            j.key("selected_piece_id").string(it.selectedId);
            j.key("recognized_piece_id").string(it.recognizedId);
            j.key("second_piece_id").string(it.secondId);
            j.key("template_iou").number(it.iou, 6);
            j.key("second_iou").number(it.secondIou, 6);
            j.key("id_match").boolean(it.idMatch);
            j.key("kernel_clearance_mm").number(it.kernelClearance, 12);
            j.key("raster_clearance_mm").number(it.rasterClearance, 6);
            j.key("cut_gap_raw_mm").number(it.cutGapRaw, 6);
            j.key("cut_clearance_nom_mm").number(it.cutClearance, 6);
            j.key("clearance_error_mm").number(it.clearanceError, 6);
            j.key("clearance_ok").boolean(it.clearanceOk);
            j.key("shot").string(it.shotFile);
            j.endObject();
        }
        j.endArray();
        j.endObject();
        writeTextFile(jsonPath, j.take());
    }

    // ---- SVG contact sheet referencing the per-item PNG crops ----
    if (!svgPath.empty()) {
        const int cols = 5;
        const int panelW = 520, panelH = 500, margin = 18, headerH = 46;
        int rows = static_cast<int>((report.items.size() + cols - 1) / cols);
        int W = margin * 2 + cols * panelW;
        int H = margin * 2 + rows * panelH;
        std::string svg;
        svg += "<svg xmlns=\"http://www.w3.org/2000/svg\" xmlns:xlink=\"http://www.w3.org/1999/xlink\""
               " width=\"" + std::to_string(W) + "\" height=\"" + std::to_string(H) +
               "\" viewBox=\"0 0 " + std::to_string(W) + " " + std::to_string(H) + "\">\n";
        svg += "<rect width=\"100%\" height=\"100%\" fill=\"#f4f1ea\"/>\n";
        svg += "<text x=\"" + std::to_string(margin) + "\" y=\"30\" font-family=\"monospace\""
               " font-size=\"22\" font-weight=\"bold\" fill=\"#222\">NestRing cut oracle - " +
               std::to_string(report.itemCount) + " verified samples (kerf " +
               formatDouble(opt.kerfMm, 2) + " mm, " + formatDouble(opt.pxPerMm, 0) +
               " px/mm)</text>\n";
        for (size_t i = 0; i < report.items.size(); ++i) {
            const CutItem& it = report.items[i];
            int c = static_cast<int>(i % cols), r = static_cast<int>(i / cols);
            int x = margin + c * panelW;
            int y = margin + 40 + r * panelH;
            svg += "<g>\n";
            svg += "<rect x=\"" + std::to_string(x) + "\" y=\"" + std::to_string(y) +
                   "\" width=\"" + std::to_string(panelW - 12) + "\" height=\"" +
                   std::to_string(panelH - 12) + "\" fill=\"#ffffff\" stroke=\"#b9b2a4\"/>\n";
            std::string head = "S" + std::to_string(it.slot) + " " + it.patternId + " " +
                               it.selectedId + " -> " + it.recognizedId +
                               " IoU=" + formatDouble(it.iou, 3) +
                               " cK=" + formatDouble(it.kernelClearance, 2) +
                               " cCut=" + formatDouble(it.cutClearance, 3) +
                               (it.idMatch && it.clearanceOk ? " OK" : " FAIL");
            svg += "<text x=\"" + std::to_string(x + 10) + "\" y=\"" + std::to_string(y + 24) +
                   "\" font-family=\"monospace\" font-size=\"15\" fill=\"" +
                   (it.idMatch && it.clearanceOk ? "#1b5e20" : "#b71c1c") + "\">" +
                   escapeXml(head) + "</text>\n";
            if (!it.shotFile.empty()) {
                std::string href = it.shotFile;
                if (!shotDir.empty()) {
                    std::filesystem::path sd(shotDir);
                    href = sd.filename().string() + "/" + it.shotFile;
                }
                int imgW = panelW - 32, imgH = panelH - headerH - 24;
                svg += "<image x=\"" + std::to_string(x + 10) + "\" y=\"" +
                       std::to_string(y + headerH - 6) + "\" width=\"" + std::to_string(imgW) +
                       "\" height=\"" + std::to_string(imgH) +
                       "\" preserveAspectRatio=\"xMidYMid meet\" href=\"" +
                       escapeXml(href) + "\"/>\n";
            }
            svg += "</g>\n";
        }
        svg += "</svg>\n";
        writeTextFile(svgPath, svg);
    }

    return report;
}

}  // namespace nest
