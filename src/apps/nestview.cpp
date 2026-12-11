#include "nest/io.h"
#include "nest/json_parse.h"
#include "nest/json_writer.h"
#include "nest/render.h"
#include "nest/solver.h"
#include "nest/x11view.h"

#include <filesystem>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

using namespace nest;

namespace {

std::vector<Selection> solveInProcess(const Dataset& ds) {
    NativeIndexSet index;
    index.build(ds);
    std::vector<TrialResult> results(ds.trials.size());
    for (const Trial& t : ds.trials) results[t.id] = evaluateNative(ds, index, t);
    return buildSelections(ds, results);
}

std::vector<Selection> readSelectionsJson(const std::string& path) {
    JVal root = parseJson(readTextFile(path));
    std::vector<Selection> selections;
    for (const JVal& s : root.at("selections").arr) {
        Selection x;
        x.slot = static_cast<uint32_t>(s.at("slot").asInt());
        x.pattern = static_cast<uint32_t>(s.at("pattern").asInt());
        x.piece = static_cast<uint32_t>(s.at("piece").asInt());
        x.pieceId = s.at("piece_id").asStr();
        x.clearance = s.at("clearance_mm").asNum();
        x.selected = s.at("selected").asBool();
        selections.push_back(x);
    }
    return selections;
}

// "R07" / "r7" -> zero-based pattern index (1-based numbering);
// a bare integer is treated as a zero-based index.
uint32_t resolvePattern(const Dataset& ds, const std::string& arg) {
    std::string s = arg;
    bool oneBased = false;
    if (!s.empty() && (s[0] == 'R' || s[0] == 'r')) {
        s = s.substr(1);
        oneBased = true;
    }
    int v = std::stoi(s);
    if (oneBased) {
        if (v < 1 || static_cast<uint32_t>(v) > ds.patterns.size())
            throw std::runtime_error("pattern number out of range: " + arg);
        return static_cast<uint32_t>(v - 1);
    }
    if (v < 0 || static_cast<uint32_t>(v) >= ds.patterns.size())
        throw std::runtime_error("pattern index out of range: " + arg);
    return static_cast<uint32_t>(v);
}

const Slot* findSlot(const Dataset& ds, uint32_t pattern, int slotId) {
    if (slotId < 0) return nullptr;
    for (const Slot& s : ds.slots) {
        if (s.pattern == pattern && s.id == static_cast<uint32_t>(slotId)) return &s;
    }
    return nullptr;
}

Camera focusCamera(const Slot& s, int W, int H, double scale) {
    Camera cam;
    cam.w = W;
    cam.h = H;
    cam.scale = scale > 0.0 ? scale : 22.0;
    cam.cx = s.anchor.x + s.normal.x * 7.0;
    cam.cy = s.anchor.y + s.normal.y * 7.0;
    return cam;
}

struct ZoomSpec {
    uint32_t pattern;
    const char* file;
    double scale;
};

int runSelftest(const std::string& dataDir, const std::string& outDir,
                const std::string& resultsPath) {
    std::filesystem::create_directories(outDir);
    Dataset ds = loadDataset(dataDir);

    std::vector<Selection> selections;
    if (!resultsPath.empty()) {
        std::cout << "nestview: loading selections from " << resultsPath << "\n";
        selections = readSelectionsJson(resultsPath);
    } else {
        std::cout << "nestview: solving " << ds.trials.size()
                  << " trials in-process for offscreen views\n";
        selections = solveInProcess(ds);
    }
    std::vector<PlacementView> views = makePlacementViews(ds, selections);
    std::cout << "nestview: rendering " << views.size() << " placement overlays\n";

    RenderStyle style;
    int failures = 0;
    int written = 0;

    for (uint32_t pi = 0; pi < ds.patterns.size(); ++pi) {
        char path[512];
        std::snprintf(path, sizeof(path), "%s/overview_R%02u.png",
                      outDir.c_str(), pi + 1);
        if (renderPatternPng(path, ds, pi, 1600, 1000, nullptr, style, &views, -1)) {
            ++written;
        } else {
            std::cerr << "nestview: failed writing " << path << "\n";
            ++failures;
        }
    }

    // Curated tight crops on the deliberately difficult feature seats.
    const ZoomSpec zooms[] = {
        {4,  "zoom_R05_tangent_web.png",      26.0},
        {5,  "zoom_R06_island_tangent.png",   26.0},
        {6,  "zoom_R07_narrow_slit_2p6.png",  26.0},
        {7,  "zoom_R08_multi_web.png",        20.0},
        {8,  "zoom_R09_star_concave.png",     22.0},
        {9,  "zoom_R10_organic_pinch.png",    22.0},
        {15, "zoom_R16_island_gap0p6.png",    26.0},
        {16, "zoom_R17_narrow_slit_3p4.png",  26.0},
        {17, "zoom_R18_multi_web4.png",       20.0},
        {24, "zoom_R25_tangent_web1p6.png",   24.0},
        {25, "zoom_R26_island_gap1p4.png",    24.0},
        {26, "zoom_R27_narrow_slit_4p8.png",  22.0},
        {27, "zoom_R28_multi_web.png",        20.0},
    };
    for (const ZoomSpec& z : zooms) {
        if (z.pattern >= ds.patterns.size()) continue;
        const Slot* feature = nullptr;
        for (const Slot& s : ds.slots) {
            if (s.pattern == z.pattern && (!feature || s.id > feature->id)) feature = &s;
        }
        if (!feature) {
            std::cerr << "nestview: no feature slot for pattern " << z.pattern << "\n";
            ++failures;
            continue;
        }
        Camera cam = focusCamera(*feature, 1200, 1200, z.scale);
        std::string path = outDir + "/" + z.file;
        // Tight evidence crops show only the focused seat's own winner;
        // blocked seats pass an empty overlay list and get the NO-FIT tag.
        std::vector<PlacementView> focusViews;
        for (const PlacementView& pv : views) {
            if (pv.slot == feature->id) {
                focusViews.push_back(pv);
                break;
            }
        }
        if (renderPatternPng(path, ds, z.pattern, 1200, 1200, &cam, style,
                             &focusViews, static_cast<int>(feature->id))) {
            ++written;
            std::cout << "nestview: " << z.file
                      << " (R" << (z.pattern + 1) << " S" << feature->id
                      << (views.empty() ? "" : "") << ")\n";
        } else {
            std::cerr << "nestview: failed writing " << path << "\n";
            ++failures;
        }
    }

    // Simple browsable gallery for headless inspection.
    std::string indexPath = outDir + "/index.html";
    std::ofstream html(indexPath, std::ios::binary);
    if (html) {
        html << "<!doctype html><html lang='zh'><head><meta charset='utf-8'>"
                "<title>RingNest 视图</title><style>body{font-family:sans-serif;"
                "background:#f4f2ec;margin:24px}img{max-width:100%;border:1px solid #bbb;"
                "margin:8px 0;display:block}h2{margin-top:32px}</style></head><body>"
                "<h1>RingNest 环形对照纸样 — 原生排料视图</h1>"
                "<p>总览 30 张纸样（蓝色=孔边，绿色=孔内孤岛，橙色=选中裁片与净空标注）。"
                "放大图聚焦边缘相切 / 孔中孤岛 / 极窄缝隙等难点槽位。</p>";
        html << "<h2>难点槽位放大</h2>";
        for (const ZoomSpec& z : zooms) html << "<img src='" << z.file << "'>\n";
        html << "<h2>30 张纸样总览</h2>";
        for (uint32_t pi = 0; pi < ds.patterns.size(); ++pi) {
            char name[64];
            std::snprintf(name, sizeof(name), "overview_R%02u.png", pi + 1);
            html << "<h3>" << ds.patterns[pi].id << " " << ds.patterns[pi].name << "</h3>"
                 << "<img src='" << name << "'>\n";
        }
        html << "</body></html>\n";
        html.close();
        if (!html) {
            std::cerr << "nestview: failed writing " << indexPath << "\n";
            ++failures;
        }
    } else {
        std::cerr << "nestview: failed writing " << indexPath << "\n";
        ++failures;
    }

    std::cout << "nestview: selftest wrote " << written << " PNGs + index.html to "
              << outDir << (failures ? " with FAILURES" : " OK") << "\n";
    return failures ? 1 : 0;
}

int runShot(const std::string& dataDir, const std::string& resultsPath,
            const std::string& patternArg, int slotId, const std::string& outPath,
            int W, int H, double scale) {
    Dataset ds = loadDataset(dataDir);
    uint32_t pi = resolvePattern(ds, patternArg);
    std::vector<Selection> selections;
    std::vector<PlacementView> views;
    if (!resultsPath.empty() && std::filesystem::exists(resultsPath)) {
        selections = readSelectionsJson(resultsPath);
        views = makePlacementViews(ds, selections);
    }
    RenderStyle style;
    const Camera* camPtr = nullptr;
    Camera cam;
    int focus = -1;
    const Slot* slot = findSlot(ds, pi, slotId);
    if (slot) {
        cam = focusCamera(*slot, W, H, scale);
        camPtr = &cam;
        focus = static_cast<int>(slot->id);
    }
    if (!renderPatternPng(outPath, ds, pi, W, H, camPtr, style, &views, focus)) {
        std::cerr << "nestview: shot failed -> " << outPath << "\n";
        return 1;
    }
    std::cout << "nestview: shot -> " << outPath << "\n";
    return 0;
}

int runSvg(const std::string& dataDir, const std::string& resultsPath,
           const std::string& patternArg, int slotId, const std::string& outPath) {
    Dataset ds = loadDataset(dataDir);
    uint32_t pi = resolvePattern(ds, patternArg);
    std::vector<PlacementView> views;
    if (!resultsPath.empty() && std::filesystem::exists(resultsPath)) {
        views = makePlacementViews(ds, readSelectionsJson(resultsPath));
    }
    const Slot* slot = findSlot(ds, pi, slotId);
    int focus = slot ? static_cast<int>(slot->id) : -1;
    std::string svg = patternToSvg(ds, pi, &views, 1600, focus);
    if (svg.empty() || !writeTextFile(outPath, svg)) {
        std::cerr << "nestview: svg failed -> " << outPath << "\n";
        return 1;
    }
    std::cout << "nestview: svg -> " << outPath << "\n";
    return 0;
}

// ---------------------------------------------------------------------------
// Liner fitting verification (内衬验配) offscreen gallery
// ---------------------------------------------------------------------------

int runLinerSelftest(const std::string& dataDir, const std::string& outDir,
                     const std::string& resultsPath, const std::string& tagsPath) {
    std::filesystem::create_directories(outDir);
    LinerCorpus corpus = loadLinerCorpus(dataDir);

    std::vector<ComboResult> results;
    if (!resultsPath.empty() && std::filesystem::exists(resultsPath)) {
        std::cout << "nestview: loading liner results from " << resultsPath << "\n";
        results = readLinerResultsJson(resultsPath);
    } else {
        std::cout << "nestview: no liner results file; running native batch in-process\n";
        results = runLinerBatch(corpus, "native", 4).results;
    }
    std::vector<LinerTag> tags;
    if (!tagsPath.empty() && std::filesystem::exists(tagsPath)) {
        tags = readLinerTagsJson(tagsPath);
    } else {
        tags = issueLinerTags(corpus, results);
    }
    std::vector<uint32_t> intercepted = interceptedHoles(corpus, results);
    std::vector<uint8_t> defectFlags(corpus.holes.size(), 0);
    for (uint32_t h : intercepted) defectFlags[h] = 1;

    std::vector<const ComboResult*> byId(results.size(), nullptr);
    for (const ComboResult& r : results) {
        if (r.id < byId.size()) byId[r.id] = &r;
    }

    int failures = 0;
    int written = 0;

    if (renderLinerCatalogPng(outDir + "/liner_catalog.png", corpus, 300)) ++written;
    else { std::cerr << "nestview: liner_catalog.png failed\n"; ++failures; }
    if (renderLinerHoleGridPng(outDir + "/liner_holes.png", corpus, defectFlags, 64)) ++written;
    else { std::cerr << "nestview: liner_holes.png failed\n"; ++failures; }
    if (!intercepted.empty()) {
        std::vector<uint32_t> defectIdx(intercepted.begin(), intercepted.end());
        if (renderLinerHoleGridPng(outDir + "/liner_holes_defects.png", corpus,
                                   defectFlags, 64, &defectIdx)) ++written;
        else { std::cerr << "nestview: liner_holes_defects.png failed\n"; ++failures; }
    }

    // 露底拦截: one tight evidence crop per exposed combo (逐件拦下退回).
    std::vector<std::string> rejectFiles;
    for (const ComboResult& r : results) {
        if (r.verdict != VERDICT_EXPOSED) continue;
        std::string name = "liner_reject_" + corpus.holes[r.hole].id + "_" +
                           corpus.liners[r.liner].id + ".png";
        double fx = r.hasExposure ? r.exposedX : r.hx;
        double fy = r.hasExposure ? r.exposedY : r.hy;
        if (renderLinerDetailPng(outDir + "/" + name, corpus, r.hole, r.liner, r, "",
                                 1100, 1100, fx, fy, 24.0)) {
            ++written;
            rejectFiles.push_back(name);
        } else {
            std::cerr << "nestview: " << name << " failed\n";
            ++failures;
        }
    }

    // 装配签抽检: evenly spaced signed tags recalled with the narrowest overlap.
    std::vector<std::string> tagFiles;
    const int kTagSamples = 24;
    for (int k = 0; k < kTagSamples && !tags.empty(); ++k) {
        const LinerTag& t = tags[tags.size() * static_cast<size_t>(k) / kTagSamples];
        uint32_t cid = t.hole * LINER_CATALOG_SIZE + t.liner;
        const ComboResult* res = cid < byId.size() ? byId[cid] : nullptr;
        if (!res) {
            std::cerr << "nestview: tag " << t.tagId << " combo missing\n";
            ++failures;
            continue;
        }
        std::string name = "liner_tag_" + t.tagId + ".png";
        if (renderLinerDetailPng(outDir + "/" + name, corpus, t.hole, t.liner, *res,
                                 t.tagId, 1100, 1100, 0.0, 0.0, 0.0)) {
            ++written;
            tagFiles.push_back(name);
        } else {
            std::cerr << "nestview: " << name << " failed\n";
            ++failures;
        }
    }

    std::string indexPath = outDir + "/index.html";
    std::ofstream html(indexPath, std::ios::binary);
    if (html) {
        html << "<!doctype html><html lang='zh'><head><meta charset='utf-8'>"
                "<title>内衬验配</title><style>body{font-family:sans-serif;"
                "background:#f4f2ec;margin:24px}img{max-width:100%;border:1px solid #bbb;"
                "margin:8px 0;display:block}h2{margin-top:32px}</style></head><body>"
                "<h1>RingNest 内衬验配 — 衬片目录 / 镂空孔 / 装配签</h1>"
             << "<p>镂空孔 " << corpus.holes.size() << " 件，衬片 " << corpus.liners.size()
             << " 片（五档孔径 × 左右对衬），搭配 " << results.size() << " 组；"
             << "装配签 " << tags.size() << " 张，露底拦截 " << intercepted.size()
             << " 件（逐件退回）。</p>"
                "<h2>衬片目录</h2><img src='liner_catalog.png'>"
                "<h2>镂空孔抽检（红框 = 露底拦截）</h2><img src='liner_holes.png'>";
        if (!intercepted.empty())
            html << "<h2>露底缺陷孔（毛刺，逐件退回）</h2><img src='liner_holes_defects.png'>";
        html << "<h2>露底拦截 — 逐件退回（" << rejectFiles.size() << " 件）</h2>\n";
        for (const std::string& f : rejectFiles) html << "<img src='" << f << "'>\n";
        html << "<h2>装配签抽检 — 点回去查最窄搭边（" << tagFiles.size() << " 件）</h2>\n";
        for (const std::string& f : tagFiles) html << "<img src='" << f << "'>\n";
        html << "</body></html>\n";
        html.close();
        if (!html) {
            std::cerr << "nestview: failed writing " << indexPath << "\n";
            ++failures;
        }
    } else {
        std::cerr << "nestview: failed writing " << indexPath << "\n";
        ++failures;
    }

    std::cout << "nestview: liner selftest wrote " << written << " PNGs + index.html to "
              << outDir << (failures ? " with FAILURES" : " OK") << "\n";
    return failures ? 1 : 0;
}

void printHelp() {
    std::cout
        << "nestview - native zoomable ring-pattern nesting window\n"
        << "\n"
        << "GUI (needs X11; q quit, n/p pattern, [/] slot, wheel zoom,\n"
        << "drag pan, click marker to focus, f fit, o overlays, g grid, s PNG):\n"
        << "  nestview [--data data] [--results reports/native_results.json]\n"
        << "           [--pattern R01] [--focus-slot N]\n"
        << "\n"
        << "Liner fitting inspection (内衬验配; 'l' toggles liner mode, n/p hole,\n"
        << "[/] liner, d next reject):\n"
        << "  nestview --liner [--data data] [--liner-hole H00614]\n"
        << "           [--liner-results reports/liner_results.json]\n"
        << "           [--liner-tags reports/liner_tags.json]\n"
        << "\n"
        << "Offscreen verification (no display):\n"
        << "  nestview --selftest --data DIR --outdir DIR [--results JSON]\n"
        << "  nestview --liner-selftest --data DIR --outdir DIR\n"
        << "           [--liner-results JSON] [--liner-tags JSON]\n"
        << "  nestview --shot R07 --out x.png [--slot N] [--w 1600] [--h 1200]\n"
        << "           [--scale 22] [--data DIR] [--results JSON]\n"
        << "  nestview --svg R01 --out x.svg [--slot N] [--data DIR] [--results JSON]\n";
}

}  // namespace

int main(int argc, char** argv) {
    std::string dataDir = "data";
    std::string resultsPath = "reports/native_results.json";
    std::string outDir;
    std::string patternArg = "R01";
    std::string outPath;
    std::string linerResultsPath = "reports/liner_results.json";
    std::string linerTagsPath = "reports/liner_tags.json";
    std::string linerHoleArg;
    int slotId = -1;
    int W = 1600, H = 1200;
    double scale = 0.0;
    bool selftest = false, shot = false, svg = false;
    bool linerMode = false, linerSelftest = false;
    bool resultsExplicit = false;

    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        auto need = [&](const char* name) -> std::string {
            if (i + 1 >= argc) {
                std::cerr << "nestview: missing value for " << name << "\n";
                std::exit(2);
            }
            return argv[++i];
        };
        if (a == "-h" || a == "--help") {
            printHelp();
            return 0;
        } else if (a == "--data") dataDir = need("--data");
        else if (a == "--results") { resultsPath = need("--results"); resultsExplicit = true; }
        else if (a == "--outdir") outDir = need("--outdir");
        else if (a == "--out") outPath = need("--out");
        else if (a == "--pattern") patternArg = need("--pattern");
        else if (a == "--shot") { shot = true; patternArg = need("--shot"); }
        else if (a == "--svg") { svg = true; patternArg = need("--svg"); }
        else if (a == "--slot") slotId = std::stoi(need("--slot"));
        else if (a == "--focus-slot") slotId = std::stoi(need("--focus-slot"));
        else if (a == "--w" || a == "--width") W = std::stoi(need(a.c_str()));
        else if (a == "--h" || a == "--height") H = std::stoi(need(a.c_str()));
        else if (a == "--scale") scale = std::stod(need("--scale"));
        else if (a == "--selftest") selftest = true;
        else if (a == "--liner") linerMode = true;
        else if (a == "--liner-selftest") linerSelftest = true;
        else if (a == "--liner-results") linerResultsPath = need("--liner-results");
        else if (a == "--liner-tags") linerTagsPath = need("--liner-tags");
        else if (a == "--liner-hole") linerHoleArg = need("--liner-hole");
        else {
            std::cerr << "nestview: unknown argument " << a << "\n";
            printHelp();
            return 2;
        }
    }

    try {
        if (selftest) {
            std::string rp = resultsExplicit ? resultsPath : std::string();
            return runSelftest(dataDir, outDir.empty() ? "reports/views" : outDir, rp);
        }
        if (linerSelftest) {
            return runLinerSelftest(dataDir,
                                    outDir.empty() ? "reports/liner_views" : outDir,
                                    linerResultsPath, linerTagsPath);
        }
        if (shot) return runShot(dataDir, resultsPath, patternArg, slotId, outPath, W, H, scale);
        if (svg) return runSvg(dataDir, resultsPath, patternArg, slotId, outPath);

        // Interactive GUI. If the default results file is absent, solve in-process.
        Dataset ds = loadDataset(dataDir);
        std::vector<PlacementView> views;
        if (resultsExplicit || std::filesystem::exists(resultsPath)) {
            std::cout << "nestview: loading selections from " << resultsPath << "\n";
            views = makePlacementViews(ds, readSelectionsJson(resultsPath));
        } else {
            std::cout << "nestview: no " << resultsPath
                      << " found; solving in-process\n";
            views = makePlacementViews(ds, solveInProcess(ds));
        }
        uint32_t pi = resolvePattern(ds, patternArg);

        LinerCorpus linerCorpus;
        std::vector<ComboResult> linerResults;
        std::vector<LinerTag> linerTags;
        LinerViewData linerData;
        if (linerMode) {
            linerCorpus = loadLinerCorpus(dataDir);
            if (std::filesystem::exists(linerResultsPath)) {
                std::cout << "nestview: loading liner results from "
                          << linerResultsPath << "\n";
                linerResults = readLinerResultsJson(linerResultsPath);
            } else {
                std::cout << "nestview: no " << linerResultsPath
                          << " found; running native liner batch in-process\n";
                linerResults = runLinerBatch(linerCorpus, "native", 4).results;
            }
            if (std::filesystem::exists(linerTagsPath)) {
                linerTags = readLinerTagsJson(linerTagsPath);
            } else {
                linerTags = issueLinerTags(linerCorpus, linerResults);
            }
            if (!linerHoleArg.empty()) {
                std::string s = linerHoleArg;
                if (s[0] == 'H' || s[0] == 'h') s = s.substr(1);
                int n = std::stoi(s);
                if (n < 1 || static_cast<size_t>(n) > linerCorpus.holes.size())
                    throw std::runtime_error("liner hole out of range: " + linerHoleArg);
                linerData.initialHole = n - 1;
            }
            linerData.corpus = &linerCorpus;
            linerData.results = &linerResults;
            linerData.tags = &linerTags;
            linerData.startInLinerMode = true;
            std::cout << "nestview: liner mode — " << linerCorpus.holes.size()
                      << " holes, " << linerResults.size() << " combos, "
                      << linerTags.size() << " tags\n";
        }
        std::cout << "nestview: opening window for " << ds.patterns[pi].id
                  << " with " << views.size() << " placements\n";
        return runX11Viewer(ds, views, static_cast<int>(pi), slotId,
                            linerMode ? &linerData : nullptr);
    } catch (const std::exception& e) {
        std::cerr << "nestview: error: " << e.what() << "\n";
        return 1;
    }
}
