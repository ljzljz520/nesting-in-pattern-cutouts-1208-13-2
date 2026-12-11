#pragma once

#include "nest/liner.h"
#include "nest/model.h"
#include "nest/png.h"

#include <cstdint>
#include <string>
#include <vector>

namespace nest {

struct Selection;

struct Color {
    uint8_t r = 0, g = 0, b = 0;
    Color() = default;
    constexpr Color(uint8_t R, uint8_t G, uint8_t B) : r(R), g(G), b(B) {}
};

struct Camera {
    double scale = 1.0;  // pixels per millimetre
    double cx = 0.0;    // world millimetres at canvas centre
    double cy = 0.0;
    int w = 1;
    int h = 1;

    Vec2 w2p(const Vec2& world) const {
        return {w * 0.5 + (world.x - cx) * scale,
                h * 0.5 - (world.y - cy) * scale};
    }
    Vec2 p2w(double px, double py) const {
        return {cx + (px - w * 0.5) / scale,
                cy - (py - h * 0.5) / scale};
    }
    void fitRect(double x0, double y0, double x1, double y1, double marginPx = 28.0);
    void fitPattern(const Pattern& p, double marginPx = 28.0);
    void zoomAt(double px, double py, double factor);
    void panPixels(double dx, double dy);
};

class Canvas : public Image {
public:
    Canvas() = default;
    Canvas(int w, int h, Color bg);

    void clear(Color c);
    void fillRectPx(double x0, double y0, double x1, double y1, Color c, double alpha = 1.0);
    void linePx(double x0, double y0, double x1, double y1, Color c,
                int width = 1, double alpha = 1.0);
    void discPx(double cx, double cy, double rad, Color c, double alpha = 1.0);
    void ringPx(double cx, double cy, double rad, Color c, int width = 1);
    void fillPolygonPx(const std::vector<Vec2>& pts, Color c, double alpha = 1.0);
    void strokePolygonPx(const std::vector<Vec2>& pts, bool closed, Color c,
                         int width = 1, double alpha = 1.0);

    int textWidth(const std::string& s, int scale = 1) const;
    void textPx(double x, double y, const std::string& s, Color c,
                int scale = 1, double alpha = 1.0);
    // Text with a translucent dark pill behind it; returns the pill rect.
    void labelPill(double x, double y, const std::string& s, Color fg,
                    int scale = 1, Color bg = Color(20, 24, 32), double bgAlpha = 0.72);
};

struct PlacementView {
    uint32_t slot = 0;
    uint32_t pattern = 0;
    uint32_t pieceIndex = UINT32_MAX;
    std::string pieceId;
    double clearance = 0.0;
    const Piece* piece = nullptr;
    Pose pose{};
};

struct RenderStyle {
    Color bg{248, 246, 241};
    Color grid{228, 226, 220};
    Color outerFill{243, 226, 199};
    Color holeFill{255, 255, 255};
    Color islandFill{217, 234, 211};
    Color outerStroke{138, 109, 59};
    Color holeStroke{31, 78, 121};
    Color islandStroke{46, 125, 50};
    Color feature{211, 47, 47};
    Color slotMarker{90, 90, 90};
    Color pieceFill{66, 133, 244};
    Color pieceStroke{13, 71, 161};
    Color focusFill{255, 152, 0};
    Color focusStroke{230, 81, 0};
    Color dimension{211, 47, 47};
    bool drawGrid = true;
    bool drawFeatures = true;
    bool drawSlotMarkers = true;
    bool drawOverlayLabels = true;
    double strokeMm = 0.10;
};

// Draw one pattern into an existing canvas using the supplied camera.
void drawPattern(Canvas& cv, const Dataset& ds, uint32_t patternIndex,
                 Camera& cam, const RenderStyle& style,
                 const std::vector<PlacementView>* overlays = nullptr,
                 int focusSlot = -1);

// Offscreen full-pattern PNG (camera auto-fits when cam is null).
bool renderPatternPng(const std::string& path, const Dataset& ds, uint32_t patternIndex,
                      int width, int height, const Camera* cam, const RenderStyle& style,
                      const std::vector<PlacementView>* overlays, int focusSlot = -1);

// Tight annotated crop around one selected placement (used by cut report shots).
bool renderSlotCropPng(const std::string& path, const Dataset& ds,
                        const PlacementView& pv, int width = 1100, int height = 1100,
                        double pxPerMm = 22.0);

// Annotated vector SVG of one pattern with its selected placements.
std::string patternToSvg(const Dataset& ds, uint32_t patternIndex,
                         const std::vector<PlacementView>* overlays,
                         int width = 1600, int focusSlot = -1);

// Resolve selections to renderable placement views using dataset trials.
std::vector<PlacementView> makePlacementViews(const Dataset& ds,
                                              const std::vector<Selection>& selections);

// Find the trial for a slot+piece pair (nullptr if absent).
const Trial* findTrial(const Dataset& ds, uint32_t slot, uint32_t piece);

// ---------------------------------------------------------------------------
// Liner fitting verification (内衬验配) rendering
// ---------------------------------------------------------------------------

// Draw one hole+liner combo with the measured narrowest overlap (and the
// exposure marker when the hole pokes out). res may be null (no verdict yet).
void drawLinerCombo(Canvas& cv, const LinerCorpus& corpus, uint32_t holeIdx,
                    uint32_t linerIdx, const ComboResult* res, const std::string& tagId,
                    Camera& cam);

// Annotated crop centered on (cx, cy) — the "点回去查" detail view.
bool renderLinerDetailPng(const std::string& path, const LinerCorpus& corpus,
                          uint32_t holeIdx, uint32_t linerIdx, const ComboResult& res,
                          const std::string& tagId, int w, int h,
                          double cx, double cy, double scale);

// Contact sheet of the whole liner catalog (5 grades x left/right).
bool renderLinerCatalogPng(const std::string& path, const LinerCorpus& corpus, int cellPx);

// Grid of the first inspection holes; defect holes are ringed in red.
// When indices is given, those holes are drawn instead of the first maxCells.
bool renderLinerHoleGridPng(const std::string& path, const LinerCorpus& corpus,
                            const std::vector<uint8_t>& defectFlags, int maxCells,
                            const std::vector<uint32_t>* indices = nullptr);

}  // namespace nest
