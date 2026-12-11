#include "nest/cut.h"
#include "nest/io.h"
#include "nest/json_parse.h"
#include "nest/json_writer.h"

#include <iostream>
#include <string>

using namespace nest;

int main(int argc, char** argv) {
    std::string dataDir = "data";
    std::string nativePath = "reports/native_results.json";
    std::string outPath = "reports/cut_report.json";
    std::string svgPath = "reports/cut_samples.svg";
    std::string shotDir = "reports/cut_views";
    CutOptions opt;
    bool haveSvg = true, haveShots = true;

    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        auto next = [&](const char* name) -> std::string {
            if (i + 1 >= argc) { std::cerr << "nestcut: missing value for " << name << "\n"; std::exit(2); }
            return argv[++i];
        };
        if (a == "--data") dataDir = next("--data");
        else if (a == "--native") nativePath = next("--native");
        else if (a == "--out") outPath = next("--out");
        else if (a == "--svg") svgPath = next("--svg");
        else if (a == "--shotdir") shotDir = next("--shotdir");
        else if (a == "--px-per-mm") opt.pxPerMm = std::stod(next("--px-per-mm"));
        else if (a == "--kerf-mm") opt.kerfMm = std::stod(next("--kerf-mm"));
        else if (a == "--cut-tol") opt.cutTolMm = std::stod(next("--cut-tol"));
        else if (a == "--raster-tol") opt.rasterTolMm = std::stod(next("--raster-tol"));
        else if (a == "--shot-size") opt.shotSize = std::stoi(next("--shot-size"));
        else if (a == "--no-svg") haveSvg = false;
        else if (a == "--no-shots") haveShots = false;
        else if (a == "-h" || a == "--help") {
            std::cout << "nestcut --data DIR --native native.json --out cut_report.json"
                         " [--svg cut_samples.svg] [--shotdir views] [--px-per-mm 20]"
                         " [--kerf-mm 0.2] [--cut-tol 0.14] [--no-shots]\n";
            return 0;
        } else {
            std::cerr << "nestcut: unknown argument " << a << "\n";
            return 2;
        }
    }
    if (!haveSvg) svgPath.clear();
    opt.writeShots = haveShots;
    if (!haveShots) shotDir.clear();

    Dataset ds = loadDataset(dataDir);
    JVal nat = parseJson(readTextFile(nativePath));
    const std::vector<JVal>& sels = nat.at("selections").arr;

    std::vector<CutSelectionRef> refs;
    for (const JVal& s : sels) {
        if (!s.at("selected").asBool()) continue;
        CutSelectionRef r;
        r.slot = static_cast<uint32_t>(s.at("slot").asInt());
        r.pattern = static_cast<uint32_t>(s.at("pattern").asInt());
        r.piece = static_cast<uint32_t>(s.at("piece").asInt());
        r.pieceId = s.at("piece_id").asStr();
        r.clearance = s.at("clearance_mm").asNum();
        refs.push_back(r);
    }

    std::cout << "nestcut: verifying " << refs.size() << " selections on "
              << ds.patterns.size() << " patterns at " << opt.pxPerMm
              << " px/mm, kerf=" << opt.kerfMm << "mm...\n";

    CutReport rep = runCutVerification(ds, refs, opt, outPath, svgPath, shotDir);

    double worst = 0.0;
    for (const CutItem& it : rep.items)
        worst = std::max(worst, it.clearanceError);
    std::cout << "nestcut: items=" << rep.itemCount
              << " idMatches=" << rep.idMatches
              << " clearancePass=" << rep.clearancePass
              << " maxErr=" << rep.maxClearanceError << "mm"
              << " meanErr=" << rep.meanClearanceError << "mm"
              << " worst=" << worst
              << " => " << (rep.pass ? "PASS" : "FAIL")
              << " -> " << outPath;
    if (!svgPath.empty()) std::cout << " svg=" << svgPath;
    if (!shotDir.empty()) std::cout << " shots=" << shotDir;
    std::cout << "\n";

    if (!rep.pass) {
        int shown = 0;
        for (const CutItem& it : rep.items) {
            if ((!it.idMatch || !it.clearanceOk) && shown < 15) {
                std::cerr << "  mismatch S" << it.slot << " " << it.patternId
                          << " sel=" << it.selectedId << " rec=" << it.recognizedId
                          << " iou=" << it.iou
                          << " cK=" << it.kernelClearance
                          << " cRaster=" << it.rasterClearance
                          << " cCut=" << it.cutClearance
                          << " err=" << it.clearanceError << "\n";
                ++shown;
            }
        }
    }
    return rep.pass ? 0 : 1;
}
