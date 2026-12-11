#pragma once

#include "nest/model.h"

#include <cstdint>
#include <string>
#include <vector>

namespace nest {

// One selected placement as read from the native result JSON.
struct CutSelectionRef {
    uint32_t slot = 0;
    uint32_t pattern = 0;
    uint32_t piece = UINT32_MAX;
    std::string pieceId;
    double clearance = 0.0;  // native kernel clearance (mm)
};

struct CutOptions {
    double kerfMm = KERF_MM;     // total saw/knife kerf width
    double pxPerMm = 20.0;       // raster resolution (0.05 mm / px)
    double rasterTolMm = 0.09;   // nominal raster vs vector kernel
    double cutTolMm = 0.14;      // kerf-corrected cut vs vector kernel
    bool writeShots = true;
    int shotSize = 1100;
};

struct CutItem {
    uint32_t slot = 0;
    uint32_t pattern = 0;
    uint32_t piece = UINT32_MAX;
    std::string patternId;
    std::string selectedId;
    std::string recognizedId;
    std::string secondId;
    double iou = 0.0;
    double secondIou = 0.0;
    bool idMatch = false;
    double kernelClearance = 0.0;
    double rasterClearance = 0.0;  // independent nominal raster gap
    double cutGapRaw = 0.0;        // kerfed sample -> nominal wall
    double cutClearance = 0.0;     // kerf-corrected nominal clearance
    double clearanceError = 0.0;
    bool clearanceOk = false;
    std::string shotFile;
};

struct CutReport {
    bool pass = false;
    uint64_t itemCount = 0;
    uint64_t idMatches = 0;
    uint64_t clearancePass = 0;
    double maxClearanceError = 0.0;
    double meanClearanceError = 0.0;
    std::vector<CutItem> items;
};

// Runs the raster cut oracle for every reference selection, writes
// jsonPath (cut_report.json), svgPath (contact sheet) and per-item PNG shots
// into shotDir. Returns the aggregate report (also used for process exit code).
CutReport runCutVerification(const Dataset& ds,
                              const std::vector<CutSelectionRef>& refs,
                              const CutOptions& opt,
                              const std::string& jsonPath,
                              const std::string& svgPath,
                              const std::string& shotDir);

}  // namespace nest
