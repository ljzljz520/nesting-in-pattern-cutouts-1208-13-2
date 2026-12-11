#include "nest/io.h"
#include "nest/json_writer.h"
#include "nest/liner.h"
#include "nest/render.h"

#include <chrono>
#include <cmath>
#include <iostream>
#include <map>
#include <string>
#include <vector>

using namespace nest;

namespace {

double nowMs() {
    using namespace std::chrono;
    return duration<double, std::milli>(steady_clock::now().time_since_epoch()).count();
}

void printHelp() {
    std::cout
        << "nestliner - liner fitting verification (内衬验配)\n"
        << "\n"
        << "Batch verification:\n"
        << "  nestliner --data DIR --out RESULTS.json [--tags TAGS.json]\n"
        << "            [--engine native|ref] [--threads N]\n"
        << "\n"
        << "Dual-engine cross-check:\n"
        << "  nestliner --cross --native A.json --ref B.json --out CROSS.json\n"
        << "\n"
        << "Recall one signed tag / hole / combo (点回去查):\n"
        << "  nestliner --data DIR --results R.json [--tags T.json]\n"
        << "            --detail AT000001|H00001|COMBOID --shot x.png\n";
}

// ---------------------------------------------------------------------------
// Modes
// ---------------------------------------------------------------------------

int runBatch(const std::string& dataDir, const std::string& outPath,
             const std::string& tagsPath, const std::string& engine, uint32_t threads) {
    double t0 = nowMs();
    LinerCorpus corpus = loadLinerCorpus(dataDir);
    double t1 = nowMs();

    LinerBatchOutput out = runLinerBatch(corpus, engine, threads);
    out.perf.loadMs = t1 - t0;
    out.perf.totalMs += out.perf.loadMs;

    double tj0 = nowMs();
    std::string json = linerResultsToJson(corpus, out.results, engine, out.perf);
    if (!writeTextFile(outPath, json)) {
        std::cerr << "nestliner: cannot write " << outPath << "\n";
        return 1;
    }
    out.perf.jsonMs = nowMs() - tj0;

    if (!tagsPath.empty()) {
        std::vector<LinerTag> tags = issueLinerTags(corpus, out.results);
        std::vector<uint32_t> intercepted = interceptedHoles(corpus, out.results);
        if (!writeTextFile(tagsPath, linerTagsToJson(corpus, tags, intercepted))) {
            std::cerr << "nestliner: cannot write " << tagsPath << "\n";
            return 1;
        }
        std::cout << "nestliner: tags=" << tags.size() << " intercepted=" << intercepted.size()
                  << " -> " << tagsPath << "\n";
    }

    uint64_t exposed = 0, ok = 0;
    for (const ComboResult& r : out.results) {
        if (r.verdict == VERDICT_EXPOSED) ++exposed;
        if (r.verdict == VERDICT_OK) ++ok;
    }
    std::cout << "nestliner: engine=" << engine << " holes=" << corpus.holes.size()
              << " combos=" << out.results.size() << " ok=" << ok << " exposed=" << exposed
              << " eval=" << out.perf.evalMs << "ms";
    if (engine == "native") std::cout << " (1t " << out.perf.eval1tMs << "ms)";
    std::cout << " threads=" << out.perf.threads << " total=" << out.perf.totalMs
              << "ms -> " << outPath << "\n";
    return 0;
}

int runCross(const std::string& natPath, const std::string& refPath, const std::string& outPath) {
    std::vector<ComboResult> nat = readLinerResultsJson(natPath);
    std::vector<ComboResult> ref = readLinerResultsJson(refPath);
    std::map<uint32_t, const ComboResult*> refById;
    for (const ComboResult& r : ref) refById[r.id] = &r;

    uint64_t verdictMismatch = 0, locationMismatch = 0, compared = 0;
    double maxOverlapDiff = 0.0, maxLocDiff = 0.0;
    std::vector<std::string> examples;
    for (const ComboResult& n : nat) {
        auto it = refById.find(n.id);
        if (it == refById.end()) {
            ++verdictMismatch;
            continue;
        }
        const ComboResult& r = *it->second;
        ++compared;
        bool bad = false;
        if (n.verdict != r.verdict) { ++verdictMismatch; bad = true; }
        double dovl = std::fabs(n.overlap - r.overlap);
        maxOverlapDiff = std::max(maxOverlapDiff, dovl);
        double dloc = std::hypot(n.hx - r.hx, n.hy - r.hy);
        maxLocDiff = std::max(maxLocDiff, dloc);
        if (n.holeEdge != r.holeEdge || dloc > 0.05) { ++locationMismatch; bad = true; }
        if (bad && examples.size() < 20) {
            examples.push_back("combo " + std::to_string(n.id) + " native(v=" +
                               std::string(linerVerdictName(n.verdict)) + " ovl=" +
                               std::to_string(n.overlap) + ") ref(v=" +
                               std::string(linerVerdictName(r.verdict)) + " ovl=" +
                               std::to_string(r.overlap) + ")");
        }
    }

    bool pass = verdictMismatch == 0 && locationMismatch == 0 && maxOverlapDiff <= 0.05;
    JsonWriter j;
    j.beginObject();
    j.key("schema").string("nest-liner-cross/1");
    j.key("native_path").string(natPath);
    j.key("ref_path").string(refPath);
    j.key("combos").integer(static_cast<int64_t>(nat.size()));
    j.key("compared").integer(static_cast<int64_t>(compared));
    j.key("verdict_mismatches").integer(static_cast<int64_t>(verdictMismatch));
    j.key("location_mismatches").integer(static_cast<int64_t>(locationMismatch));
    j.key("max_overlap_diff_mm").number(maxOverlapDiff, 15);
    j.key("max_location_diff_mm").number(maxLocDiff, 15);
    j.key("pass").boolean(pass);
    j.key("examples").beginArray();
    for (const auto& e : examples) j.string(e);
    j.endArray();
    j.endObject();
    writeTextFile(outPath, j.take());

    std::cout << "nestliner cross: combos=" << nat.size()
              << " verdictMismatch=" << verdictMismatch
              << " locMismatch=" << locationMismatch
              << " maxOvlDiff=" << maxOverlapDiff << "mm"
              << " maxLocDiff=" << maxLocDiff << "mm"
              << " => " << (pass ? "PASS" : "FAIL") << " -> " << outPath << "\n";
    return pass ? 0 : 1;
}

int runDetail(const std::string& dataDir, const std::string& resultsPath,
              const std::string& tagsPath, const std::string& idArg,
              const std::string& shotPath) {
    if (shotPath.empty()) {
        std::cerr << "nestliner: --detail needs --shot PATH\n";
        return 2;
    }
    LinerCorpus corpus = loadLinerCorpus(dataDir);
    std::vector<ComboResult> results = readLinerResultsJson(resultsPath);
    std::map<uint32_t, const ComboResult*> byId;
    for (const ComboResult& r : results) byId[r.id] = &r;

    uint32_t holeIdx = UINT32_MAX, linerIdx = UINT32_MAX;
    std::string tagId;
    if (!idArg.empty() && (idArg[0] == 'A' || idArg[0] == 'a')) {
        std::vector<LinerTag> tags = readLinerTagsJson(tagsPath);
        bool found = false;
        for (const LinerTag& t : tags) {
            if (t.tagId == idArg) {
                holeIdx = t.hole;
                linerIdx = t.liner;
                tagId = t.tagId;
                found = true;
                break;
            }
        }
        if (!found) {
            std::cerr << "nestliner: tag not found: " << idArg << "\n";
            return 1;
        }
    } else if (!idArg.empty() && (idArg[0] == 'H' || idArg[0] == 'h')) {
        uint32_t n = static_cast<uint32_t>(std::stoul(idArg.substr(1)));
        if (n < 1 || n > corpus.holes.size()) {
            std::cerr << "nestliner: hole out of range: " << idArg << "\n";
            return 1;
        }
        holeIdx = n - 1;
        linerIdx = (corpus.holes[holeIdx].grade - 1) * 2 + corpus.holes[holeIdx].plannedSide;
    } else {
        uint32_t cid = static_cast<uint32_t>(std::stoul(idArg));
        if (cid >= results.size()) {
            std::cerr << "nestliner: combo out of range: " << idArg << "\n";
            return 1;
        }
        holeIdx = cid / LINER_CATALOG_SIZE;
        linerIdx = cid % LINER_CATALOG_SIZE;
    }

    uint32_t comboId = holeIdx * LINER_CATALOG_SIZE + linerIdx;
    auto it = byId.find(comboId);
    if (it == byId.end()) {
        std::cerr << "nestliner: combo " << comboId << " not in results\n";
        return 1;
    }
    const ComboResult& res = *it->second;

    double fx = res.hx, fy = res.hy;
    double scale = 24.0;
    if (res.verdict == VERDICT_EXPOSED && res.hasExposure) {
        // Tight crop on the exposure spot: the evidence view for a reject.
        fx = res.exposedX;
        fy = res.exposedY;
    } else {
        // Signed tags recall the whole combo with the narrowest dimension.
        scale = 0.0;
    }
    if (res.verdict == VERDICT_GRADE_MISMATCH) {
        fx = corpus.holes[holeIdx].jitter.x;
        fy = corpus.holes[holeIdx].jitter.y;
        scale = 0.0;
    }
    if (!renderLinerDetailPng(shotPath, corpus, holeIdx, linerIdx, res, tagId,
                              1100, 1100, fx, fy, scale)) {
        std::cerr << "nestliner: cannot write " << shotPath << "\n";
        return 1;
    }
    std::cout << "nestliner: " << idArg << " -> combo " << comboId << " ("
              << corpus.holes[holeIdx].id << " x " << corpus.liners[linerIdx].id << ") "
              << linerVerdictName(res.verdict);
    if (res.verdict != VERDICT_GRADE_MISMATCH)
        std::cout << " overlap=" << res.overlap << "mm narrowest@(" << res.hx << ", "
                  << res.hy << ")";
    std::cout << " -> " << shotPath << "\n";
    return 0;
}

}  // namespace

int main(int argc, char** argv) {
    std::string dataDir = "data";
    std::string outPath = "reports/liner_results.json";
    std::string tagsPath;
    std::string engine = "native";
    std::string natPath, refPath;
    std::string resultsPath = "reports/liner_results.json";
    std::string detailId, shotPath;
    uint32_t threads = 4;
    bool cross = false;

    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        auto need = [&](const char* name) -> std::string {
            if (i + 1 >= argc) {
                std::cerr << "nestliner: missing value for " << name << "\n";
                std::exit(2);
            }
            return argv[++i];
        };
        if (a == "-h" || a == "--help") {
            printHelp();
            return 0;
        } else if (a == "--data") dataDir = need("--data");
        else if (a == "--out") outPath = need("--out");
        else if (a == "--tags") tagsPath = need("--tags");
        else if (a == "--engine") engine = need("--engine");
        else if (a == "--threads") threads = static_cast<uint32_t>(std::stoul(need("--threads")));
        else if (a == "--cross") cross = true;
        else if (a == "--native") natPath = need("--native");
        else if (a == "--ref") refPath = need("--ref");
        else if (a == "--results") resultsPath = need("--results");
        else if (a == "--detail") detailId = need("--detail");
        else if (a == "--shot") shotPath = need("--shot");
        else {
            std::cerr << "nestliner: unknown argument " << a << "\n";
            printHelp();
            return 2;
        }
    }

    try {
        if (cross) {
            if (natPath.empty() || refPath.empty()) {
                std::cerr << "nestliner: --cross needs --native and --ref\n";
                return 2;
            }
            return runCross(natPath, refPath, outPath);
        }
        if (!detailId.empty())
            return runDetail(dataDir, resultsPath, tagsPath, detailId, shotPath);
        if (engine != "native" && engine != "ref") {
            std::cerr << "nestliner: engine must be native|ref\n";
            return 2;
        }
        return runBatch(dataDir, outPath, tagsPath, engine, threads);
    } catch (const std::exception& e) {
        std::cerr << "nestliner: error: " << e.what() << "\n";
        return 1;
    }
}
