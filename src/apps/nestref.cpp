#include "nest/io.h"
#include "nest/json_writer.h"
#include "nest/solver.h"

#include <chrono>
#include <iostream>
#include <string>

using namespace nest;

static double nowMs() {
    using namespace std::chrono;
    return duration<double, std::milli>(steady_clock::now().time_since_epoch()).count();
}

// Edge-by-edge reference program: for every trial it walks every contour edge
// of the trial's pattern and evaluates the exact segment-pair distance with
// no spatial acceleration. The driver traverses all 30 patterns end to end.
int main(int argc, char** argv) {
    std::string dataDir = "data";
    std::string outPath = "reports/ref_results.json";
    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        if (a == "--data" && i + 1 < argc) dataDir = argv[++i];
        else if (a == "--out" && i + 1 < argc) outPath = argv[++i];
        else if (a == "-h" || a == "--help") {
            std::cout << "nestref --data DIR --out results.json\n";
            return 0;
        } else {
            std::cerr << "nestref: unknown/invalid argument: " << a << "\n";
            return 2;
        }
    }

    double tStart = nowMs();
    Dataset ds = loadDataset(dataDir);
    double tLoad = nowMs();

    SolveOutput out;
    out.engine = "edge-reference";
    out.results.resize(ds.trials.size());
    for (const Trial& t : ds.trials) out.results[t.id] = evaluateReference(ds, t);
    double tEval = nowMs();

    out.selections = buildSelections(ds, out.results);

    PerfBlock& pf = out.perf;
    pf.loadMs = tLoad - tStart;
    pf.indexBuildMs = 0.0;
    pf.evalMs = tEval - tLoad;  // reference has no index phase
    pf.totalMs = nowMs() - tStart;
    pf.peakRssMib = peakRssMib();
    pf.indexBytes = 0;
    pf.threads = 1;

    std::string json = resultsToJson(ds, out);
    if (!writeTextFile(outPath, json)) {
        std::cerr << "nestref: cannot write " << outPath << "\n";
        return 1;
    }

    uint32_t fits = 0, selected = 0;
    for (const auto& r : out.results) fits += r.fit ? 1 : 0;
    for (const auto& s : out.selections) selected += s.selected ? 1 : 0;
    std::cout << "nestref: edges=" << ds.edgeTotal() << " trials=" << ds.trials.size()
              << " fit=" << fits << " slotsSelected=" << selected << "/" << ds.slots.size()
              << " load=" << pf.loadMs << "ms scan=" << pf.evalMs
              << "ms total=" << pf.totalMs << "ms rss=" << pf.peakRssMib
              << "MiB -> " << outPath << "\n";
    return 0;
}
