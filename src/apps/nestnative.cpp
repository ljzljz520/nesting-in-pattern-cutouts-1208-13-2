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

int main(int argc, char** argv) {
    std::string dataDir = "data";
    std::string outPath = "reports/native_results.json";
    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        if (a == "--data" && i + 1 < argc) dataDir = argv[++i];
        else if (a == "--out" && i + 1 < argc) outPath = argv[++i];
        else if (a == "-h" || a == "--help") {
            std::cout << "nestnative --data DIR --out results.json\n";
            return 0;
        } else {
            std::cerr << "nestnative: unknown/invalid argument: " << a << "\n";
            return 2;
        }
    }

    double tStart = nowMs();
    Dataset ds = loadDataset(dataDir);
    double tLoad = nowMs();

    NativeIndexSet index;
    index.build(ds);
    double tIndex = nowMs();

    SolveOutput out;
    out.engine = "native-bvh";
    out.results.resize(ds.trials.size());
    for (const Trial& t : ds.trials) out.results[t.id] = evaluateNative(ds, index, t);
    double tEval = nowMs();

    out.selections = buildSelections(ds, out.results);

    PerfBlock& pf = out.perf;
    pf.loadMs = tLoad - tStart;
    pf.indexBuildMs = tIndex - tLoad;
    pf.evalMs = tEval - tIndex;
    pf.totalMs = nowMs() - tStart;
    pf.peakRssMib = peakRssMib();
    pf.indexBytes = index.indexBytes();
    pf.threads = 1;

    std::string json = resultsToJson(ds, out);
    if (!writeTextFile(outPath, json)) {
        std::cerr << "nestnative: cannot write " << outPath << "\n";
        return 1;
    }

    uint32_t fits = 0, selected = 0;
    for (const auto& r : out.results) fits += r.fit ? 1 : 0;
    for (const auto& s : out.selections) selected += s.selected ? 1 : 0;
    std::cout << "nestnative: edges=" << ds.edgeTotal() << " trials=" << ds.trials.size()
              << " fit=" << fits << " slotsSelected=" << selected << "/" << ds.slots.size()
              << " load=" << pf.loadMs << "ms index=" << pf.indexBuildMs
              << "ms eval=" << pf.evalMs << "ms total=" << pf.totalMs
              << "ms rss=" << pf.peakRssMib << "MiB index=" << pf.indexBytes / 1048576
              << "MiB -> " << outPath << "\n";
    return 0;
}
