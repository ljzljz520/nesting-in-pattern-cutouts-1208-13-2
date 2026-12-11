#include "nest/generate.h"
#include "nest/io.h"
#include "nest/json_writer.h"
#include "nest/model.h"

#include <cmath>
#include <filesystem>
#include <iostream>
#include <string>

using namespace nest;

namespace {

std::string svgColor(uint32_t role) {
    if (role == ROLE_OUTER) return "#8a6d3b";
    if (role == ROLE_ISLAND) return "#2e7d32";
    return "#1f4e79";
}

void writePreviewSvg(const Pattern& p, const std::string& path) {
    double pad = 6.0;
    double minx = p.minx - pad, miny = p.miny - pad;
    double w = (p.maxx - p.minx) + 2 * pad;
    double h = (p.maxy - p.miny) + 2 * pad;
    std::string s;
    s += "<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"900\" height=\"" +
         std::to_string(static_cast<int>(900 * h / w)) + "\" viewBox=\"" +
         std::to_string(minx) + " " + std::to_string(-miny - h) + " " +
         std::to_string(w) + " " + std::to_string(h) + "\">\n";
    s += "<rect x=\"" + std::to_string(minx) + "\" y=\"" + std::to_string(-miny - h) +
         "\" width=\"" + std::to_string(w) + "\" height=\"" + std::to_string(h) +
         "\" fill=\"#ffffff\"/>\n";
    // Material fills first (outer tan, holes white, islands green) so touches layer correctly.
    for (const Contour& c : p.contours) {
        if (c.role == ROLE_OUTER) {
            s += "<path d=\"";
            int n = c.pointCount();
            int stride = std::max(1, n / 2400);
            bool first = true;
            for (int i = 0; i < n; i += stride) {
                Vec2 q = c.at(i);
                s += (first ? "M" : "L") + std::to_string(q.x) + " " + std::to_string(-q.y);
                first = false;
            }
            s += "Z\" fill=\"#f3e2c7\" stroke=\"none\"/>\n";
        }
    }
    for (const Contour& c : p.contours) {
        if (c.role != ROLE_OUTER) {
            std::string fill = c.role == ROLE_HOLE ? "#ffffff" : "#d9ead3";
            s += "<path d=\"";
            int n = c.pointCount();
            int stride = std::max(1, n / 2400);
            bool first = true;
            for (int i = 0; i < n; i += stride) {
                Vec2 q = c.at(i);
                s += (first ? "M" : "L") + std::to_string(q.x) + " " + std::to_string(-q.y);
                first = false;
            }
            s += "Z\" fill=\"" + fill + "\" stroke=\"none\"/>\n";
        }
    }
    for (const Contour& c : p.contours) {
        int n = c.pointCount();
        int stride = std::max(1, n / 2400);
        std::string d;
        bool first = true;
        for (int i = 0; i < n; i += stride) {
            Vec2 q = c.at(i);
            d += (first ? "M" : "L") + std::to_string(q.x) + " " + std::to_string(-q.y);
            first = false;
        }
        d += "Z";
        double sw = std::max(0.25, (p.maxx - p.minx) / 900.0 * 1.4);
        s += "<path d=\"" + d + "\" fill=\"none\" stroke=\"" + svgColor(c.role) +
             "\" stroke-width=\"" + std::to_string(sw) + "\" stroke-linejoin=\"round\"/>\n";
    }
    for (const Feature& f : p.features) {
        double sy = -f.y;
        s += "<circle cx=\"" + std::to_string(f.x) + "\" cy=\"" + std::to_string(sy) +
             "\" r=\"3.2\" fill=\"#d32f2f\" stroke=\"#7f0000\" stroke-width=\"0.6\"/>\n";
        s += "<text x=\"" + std::to_string(f.x + 4) + "\" y=\"" + std::to_string(sy - 4) +
             "\" font-family=\"sans-serif\" font-size=\"7\" fill=\"#7f0000\">" +
             f.desc + "</text>\n";
    }
    s += "<text x=\"" + std::to_string(minx + 4) + "\" y=\"" + std::to_string(-miny - h + 12) +
         "\" font-family=\"monospace\" font-size=\"9\" fill=\"#222\">" +
         p.id + " " + p.name + "  edges=" + std::to_string(p.edgeCount()) + "</text>\n";
    s += "</svg>\n";
    writeTextFile(path, s);
}

}  // namespace

int main(int argc, char** argv) {
    GenOptions opt;
    LinerGenOptions linerOpt;
    std::string dir = "data";
    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        auto next = [&](const char* name) -> std::string {
            if (i + 1 >= argc) { std::cerr << "missing value for " << name << "\n"; std::exit(2); }
            return argv[++i];
        };
        if (a == "--dir") dir = next("--dir");
        else if (a == "--edge-total") opt.edgeTotal = std::stoull(next("--edge-total"));
        else if (a == "--patterns") opt.patternCount = static_cast<uint32_t>(std::stoul(next("--patterns")));
        else if (a == "--slots") opt.slotCount = static_cast<uint32_t>(std::stoul(next("--slots")));
        else if (a == "--seed") opt.seed = std::stoull(next("--seed"));
        else if (a == "--liner-holes") linerOpt.holeCount = static_cast<uint32_t>(std::stoul(next("--liner-holes")));
        else if (a == "--liner-defects") linerOpt.defectCount = static_cast<uint32_t>(std::stoul(next("--liner-defects")));
        else if (a == "-h" || a == "--help") {
            std::cout << "ringgen --dir DIR [--edge-total N] [--patterns 30] [--slots 250] [--seed S]\n"
                         "          [--liner-holes 8000] [--liner-defects 8]\n";
            return 0;
        } else {
            std::cerr << "ringgen: unknown argument " << a << "\n";
            return 2;
        }
    }

    std::filesystem::create_directories(dir);
    std::filesystem::create_directories(dir + "/preview");

    std::cout << "ringgen: generating " << opt.patternCount << " patterns, target "
              << opt.edgeTotal << " edges, " << opt.slotCount << " slots...\n";
    Dataset ds = generateDataset(opt);
    saveDataset(dir, ds);

    std::cout << "ringgen: generating liner corpus (" << linerOpt.holeCount << " holes, "
              << linerOpt.defectCount << " defects)...\n";
    std::vector<LinerDefect> defects;
    LinerCorpus corpus = generateLinerCorpus(linerOpt, defects);
    saveLinerCorpus(dir, corpus);
    uint64_t linerHoleEdges = 0;
    for (const LinerHole& h : corpus.holes) linerHoleEdges += h.outline.pointCount();

    JsonWriter j;
    j.beginObject();
    j.key("format").string("nest-dataset/1");
    j.key("seed").integer(static_cast<int64_t>(opt.seed));
    j.key("options").beginObject();
    j.key("edge_total_target").integer(static_cast<int64_t>(opt.edgeTotal));
    j.key("pattern_count").integer(opt.patternCount);
    j.key("slot_count").integer(opt.slotCount);
    j.key("piece_count").integer(static_cast<int64_t>(ds.pieces.size()));
    j.endObject();
    j.key("totals").beginObject();
    j.key("edges").integer(static_cast<int64_t>(ds.edgeTotal()));
    j.key("trials").integer(static_cast<int64_t>(ds.trials.size()));
    j.endObject();
    j.key("pieces").beginArray();
    for (const Piece& p : ds.pieces)
        j.beginObject().key("id").string(p.id).key("name").string(p.name)
         .key("area_mm2").number(p.area, 6).key("points").integer(p.pts.size()).endObject();
    j.endArray();
    j.key("patterns").beginArray();
    for (const Pattern& p : ds.patterns) {
        j.beginObject();
        j.key("id").string(p.id);
        j.key("name").string(p.name);
        j.key("archetype").integer(p.archetype);
        j.key("edges").integer(static_cast<int64_t>(p.edgeCount()));
        j.key("bbox_mm").beginArray().number(p.minx, 4).number(p.miny, 4)
         .number(p.maxx, 4).number(p.maxy, 4).endArray();
        j.key("contours").beginArray();
        for (const Contour& c : p.contours)
            j.beginObject().key("role").integer(c.role).key("label").string(c.label)
             .key("points").integer(c.pointCount()).endObject();
        j.endArray();
        j.key("features").beginArray();
        for (const Feature& f : p.features)
            j.beginObject().key("kind").integer(f.kind).key("contour_hint").integer(f.contourHint)
             .key("x_mm").number(f.x, 4).key("y_mm").number(f.y, 4)
             .key("width_mm").number(f.width, 4).key("desc").string(f.desc).endObject();
        j.endArray();
        j.endObject();

        writePreviewSvg(p, dir + "/preview/" + p.id + ".svg");
    }
    j.endArray();
    j.endObject();
    writeTextFile(dir + "/manifest.json", j.take());

    std::string idx = "<!doctype html><meta charset='utf-8'><title>NestRing patterns</title>"
                      "<style>body{font-family:sans-serif;background:#fafafa;margin:24px}"
                      ".grid{display:grid;grid-template-columns:repeat(auto-fill,minmax(420px,1fr));gap:16px}"
                      "figure{background:#fff;border:1px solid #ddd;border-radius:8px;margin:0;padding:8px}"
                      "img{width:100%;height:auto}figcaption{font-size:13px;color:#333}</style>"
                      "<h1>NestRing 30 ring comparison patterns</h1><div class='grid'>";
    for (const Pattern& p : ds.patterns) {
        idx += "<figure><a href='" + p.id + ".svg'><img src='" + p.id + ".svg' alt='" + p.id +
               "'></a><figcaption><b>" + p.id + "</b> " + p.name + " — " +
               std::to_string(p.edgeCount()) + " edges</figcaption></figure>";
    }
    idx += "</div>";
    writeTextFile(dir + "/preview/index.html", idx);

    // Liner corpus manifest: totals for the acceptance gates plus the defect
    // plan (which combos must come back 露底). The verifier never reads this;
    // it re-derives every verdict from the geometry.
    {
        JsonWriter lj;
        lj.beginObject();
        lj.key("format").string("nest-liner-corpus/1");
        lj.key("seed").integer(static_cast<int64_t>(linerOpt.seed));
        lj.key("options").beginObject();
        lj.key("hole_count").integer(linerOpt.holeCount);
        lj.key("defect_count").integer(linerOpt.defectCount);
        lj.key("grades").integer(LINER_GRADE_COUNT);
        lj.endObject();
        lj.key("totals").beginObject();
        lj.key("liners").integer(static_cast<int64_t>(corpus.liners.size()));
        lj.key("holes").integer(static_cast<int64_t>(corpus.holes.size()));
        lj.key("combos").integer(static_cast<int64_t>(corpus.comboCount()));
        lj.key("hole_edges").integer(static_cast<int64_t>(linerHoleEdges));
        lj.endObject();
        lj.key("liners").beginArray();
        for (const Liner& ln : corpus.liners)
            lj.beginObject().key("id").string(ln.id).key("grade").integer(ln.grade)
             .key("side").string(ln.side == SIDE_L ? "L" : "R")
             .key("points").integer(ln.outline.pointCount()).endObject();
        lj.endArray();
        lj.key("defects").beginArray();
        for (const LinerDefect& df : defects) {
            const LinerHole& h = corpus.holes[df.holeIndex];
            lj.beginObject();
            lj.key("hole").integer(df.holeIndex);
            lj.key("hole_id").string(h.id);
            lj.key("grade").integer(h.grade);
            lj.key("side").string(df.side == SIDE_L ? "L" : "R");
            lj.key("liner").integer(df.linerIndex);
            lj.key("liner_id").string(corpus.liners[df.linerIndex].id);
            lj.key("combo").integer(df.comboId);
            lj.key("burr_azimuth_deg").number(df.burrAzimuthDeg, 1);
            lj.endObject();
        }
        lj.endArray();
        lj.endObject();
        writeTextFile(dir + "/liner_manifest.json", lj.take());
    }

    std::cout << "ringgen: wrote " << dir << " (edges=" << ds.edgeTotal()
              << ", slots=" << ds.slots.size() << ", trials=" << ds.trials.size()
              << ", previews=" << ds.patterns.size()
              << ", linerHoles=" << corpus.holes.size()
              << ", linerCombos=" << corpus.comboCount() << ")\n";
    return 0;
}
