#include "nest/json_parse.h"
#include "nest/json_writer.h"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <map>
#include <string>
#include <vector>

using namespace nest;

namespace {

struct TrialCmp {
    uint32_t id;
    double natClear, refClear;
    bool natFit, refFit, natContained, refContained;
    double dClear;
};

}  // namespace

int main(int argc, char** argv) {
    std::string natPath = "reports/native_results.json";
    std::string refPath = "reports/ref_results.json";
    std::string outPath = "reports/crosscheck.json";
    double tol = 1e-6;
    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        if (a == "--native" && i + 1 < argc) natPath = argv[++i];
        else if (a == "--ref" && i + 1 < argc) refPath = argv[++i];
        else if (a == "--out" && i + 1 < argc) outPath = argv[++i];
        else if (a == "--tol" && i + 1 < argc) tol = std::stod(argv[++i]);
        else if (a == "-h" || a == "--help") {
            std::cout << "nestcrosscheck --native N.json --ref R.json --out C.json [--tol 1e-6]\n";
            return 0;
        } else {
            std::cerr << "nestcrosscheck: bad argument " << a << "\n";
            return 2;
        }
    }

    JVal nat = parseJson(readTextFile(natPath));
    JVal ref = parseJson(readTextFile(refPath));

    const std::vector<JVal>& nTrials = nat.at("trials").arr;
    const std::vector<JVal>& rTrials = ref.at("trials").arr;
    if (nTrials.size() != rTrials.size()) {
        std::cerr << "trial count mismatch: " << nTrials.size() << " vs " << rTrials.size() << "\n";
        return 1;
    }

    std::map<uint32_t, const JVal*> refById;
    for (const JVal& t : rTrials) refById[static_cast<uint32_t>(t.at("id").asInt())] = &t;

    std::vector<TrialCmp> cmps;
    uint64_t fitMismatch = 0, containMismatch = 0;
    double maxDiff = 0.0;
    uint32_t maxDiffId = 0;
    std::vector<std::string> examples;

    for (const JVal& nt : nTrials) {
        uint32_t id = static_cast<uint32_t>(nt.at("id").asInt());
        auto it = refById.find(id);
        if (it == refById.end()) { ++fitMismatch; continue; }
        const JVal& rt = *it->second;
        double nc = nt.at("clearance_mm").asNum();
        double rc = rt.at("clearance_mm").asNum();
        double d = std::fabs(nc - rc);
        bool nf = nt.at("fit").asBool(), rf = rt.at("fit").asBool();
        bool nct = nt.at("contained").asBool(), rct = rt.at("contained").asBool();
        if (d > maxDiff) { maxDiff = d; maxDiffId = id; }
        if (nf != rf) ++fitMismatch;
        if (nct != rct) ++containMismatch;
        if (d > tol || nf != rf || nct != rct) {
            cmps.push_back({id, nc, rc, nf, rf, nct, rct, d});
            if (examples.size() < 20) {
                examples.push_back("trial " + std::to_string(id) +
                                   " native c=" + std::to_string(nc) +
                                   " fit=" + (nf ? "1" : "0") +
                                   " | ref c=" + std::to_string(rc) +
                                   " fit=" + (rf ? "1" : "0"));
            }
        }
    }

    // Selection comparison.
    const std::vector<JVal>& nSel = nat.at("selections").arr;
    const std::vector<JVal>& rSel = ref.at("selections").arr;
    uint64_t selMismatch = 0;
    double selMaxDiff = 0.0;
    std::vector<std::string> selExamples;
    if (nSel.size() != rSel.size()) {
        selMismatch = std::max<uint64_t>(selMismatch, std::llabs(static_cast<long long>(nSel.size()) -
                                                                 static_cast<long long>(rSel.size())));
    }
    for (size_t i = 0; i < std::min(nSel.size(), rSel.size()); ++i) {
        const JVal& ns = nSel[i];
        const JVal& rs = rSel[i];
        std::string nid = ns.at("piece_id").asStr();
        std::string rid = rs.at("piece_id").asStr();
        bool nsel = ns.at("selected").asBool(), rsel = rs.at("selected").asBool();
        double nd = ns.at("clearance_mm").asNum(), rd = rs.at("clearance_mm").asNum();
        selMaxDiff = std::max(selMaxDiff, std::fabs(nd - rd));
        if (nid != rid || nsel != rsel || std::fabs(nd - rd) > tol) {
            ++selMismatch;
            if (selExamples.size() < 20)
                selExamples.push_back("slot " + std::to_string(ns.at("slot").asInt()) +
                                      " native=" + nid + "(" + std::to_string(nd) + ")" +
                                      " ref=" + rid + "(" + std::to_string(rd) + ")");
        }
    }

    bool pass = cmps.empty() && selMismatch == 0;

    JsonWriter j;
    j.beginObject();
    j.key("schema").string("nest-crosscheck/1");
    j.key("native_path").string(natPath);
    j.key("ref_path").string(refPath);
    j.key("tolerance_mm").number(tol, 6);
    j.key("trial_count").integer(static_cast<int64_t>(nTrials.size()));
    j.key("selection_count").integer(static_cast<int64_t>(nSel.size()));
    j.key("max_clearance_diff_mm").number(maxDiff, 15);
    j.key("max_clearance_diff_trial").integer(maxDiffId);
    j.key("fit_mismatches").integer(static_cast<int64_t>(fitMismatch));
    j.key("contained_mismatches").integer(static_cast<int64_t>(containMismatch));
    j.key("selection_mismatches").integer(static_cast<int64_t>(selMismatch));
    j.key("selection_max_clearance_diff_mm").number(selMaxDiff, 15);
    j.key("pass").boolean(pass);
    j.key("trial_examples").beginArray();
    for (const auto& e : examples) j.string(e);
    j.endArray();
    j.key("selection_examples").beginArray();
    for (const auto& e : selExamples) j.string(e);
    j.endArray();
    j.endObject();
    writeTextFile(outPath, j.take());

    std::cout << "crosscheck: trials=" << nTrials.size()
              << " maxClearDiff=" << maxDiff << "mm (trial " << maxDiffId << ")"
              << " fitMismatch=" << fitMismatch
              << " containMismatch=" << containMismatch
              << " selMismatch=" << selMismatch
              << " selMaxDiff=" << selMaxDiff
              << " => " << (pass ? "PASS" : "FAIL") << " -> " << outPath << "\n";
    return pass ? 0 : 1;
}
