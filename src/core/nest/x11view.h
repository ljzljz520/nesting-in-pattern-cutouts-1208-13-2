#pragma once

#include "nest/liner.h"
#include "nest/model.h"
#include "nest/render.h"

#include <vector>

namespace nest {

// Optional liner inspection payload (内衬验配). When attached, the window
// gains a liner mode: 'l' toggles between the nesting pattern and the liner
// fitting view (n/p cycle holes, [/] cycle catalog liners, d next reject).
struct LinerViewData {
    const LinerCorpus* corpus = nullptr;
    const std::vector<ComboResult>* results = nullptr;
    const std::vector<LinerTag>* tags = nullptr;
    int initialHole = 0;          // 0-based hole index
    bool startInLinerMode = false;
};

// Opens the native X11 zoom/pan window. Returns 0 on clean quit,
// 2 when no X display is available (callers should use the offscreen
// --selftest / --shot modes instead).
int runX11Viewer(const Dataset& ds,
                 const std::vector<PlacementView>& overlays,
                 int initialPattern = 0,
                 int initialFocusSlot = -1,
                 const LinerViewData* liner = nullptr);

}  // namespace nest
