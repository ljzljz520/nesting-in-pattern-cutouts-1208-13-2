#pragma once

#include "nest/model.h"
#include "nest/render.h"

#include <vector>

namespace nest {

// Opens the native X11 zoom/pan window. Returns 0 on clean quit,
// 2 when no X display is available (callers should use the offscreen
// --selftest / --shot modes instead).
int runX11Viewer(const Dataset& ds,
                 const std::vector<PlacementView>& overlays,
                 int initialPattern = 0,
                 int initialFocusSlot = -1);

}  // namespace nest
