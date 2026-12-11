#include "nest/x11view.h"

#include "nest/png.h"

#include <X11/Xlib.h>
#include <X11/Xutil.h>
#include <X11/cursorfont.h>
#include <X11/keysym.h>

#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <string>
#include <utility>
#include <vector>

namespace nest {
namespace {

struct Viewer {
    Display* dpy = nullptr;
    Window win = 0;
    GC gc = nullptr;
    Cursor cursor = 0;
    int screen = 0;
    int depth = 24;
    Visual* visual = nullptr;
    Atom wmDelete = 0;

    int W = 1500;
    int H = 950;
    XImage* xi = nullptr;
    uint32_t* fb = nullptr;  // malloc'd buffer wrapped by xi

    Canvas canvas;
    Camera cam;
    RenderStyle style;

    const Dataset* ds = nullptr;
    const std::vector<PlacementView>* views = nullptr;

    int pi = 0;
    int focusSlot = -1;
    bool showOverlays = true;

    // Liner inspection mode (内衬验配)
    const LinerCorpus* lcorpus = nullptr;
    const std::vector<ComboResult>* lresults = nullptr;
    const std::vector<LinerTag>* ltags = nullptr;
    std::vector<const ComboResult*> lbyId;                 // combo id -> result
    std::vector<int> ltagByHole;                           // hole -> tag index, -1 none
    std::vector<std::pair<uint32_t, uint32_t>> ldefects;   // (hole, failing liner)
    bool linerMode = false;
    int lHole = 0;
    int lLiner = 0;

    bool dragging = false;
    int lastX = 0, lastY = 0;
    int pressX = 0, pressY = 0;
    bool clickMoved = false;

    std::string snapDir = "reports/views";
};

void rebuildImage(Viewer& v) {
    if (v.xi) {
        XDestroyImage(v.xi);  // Xlib releases the wrapped buffer
        v.xi = nullptr;
        v.fb = nullptr;
    }
    size_t bytes = static_cast<size_t>(v.W) * v.H * 4;
    v.fb = static_cast<uint32_t*>(std::malloc(bytes));
    if (!v.fb) {
        std::fprintf(stderr, "nestview: out of framebuffer memory (%zu bytes)\n", bytes);
        std::exit(3);
    }
    v.xi = XCreateImage(v.dpy, v.visual, v.depth, ZPixmap, 0,
                        reinterpret_cast<char*>(v.fb), v.W, v.H, 32, v.W * 4);
    if (!v.xi) {
        std::fprintf(stderr, "nestview: XCreateImage failed\n");
        std::exit(3);
    }
    v.xi->red_mask = 0xff0000u;
    v.xi->green_mask = 0x00ff00u;
    v.xi->blue_mask = 0x0000ffu;
}

void renderFrame(Viewer& v) {
    v.cam.w = v.W;
    v.cam.h = v.H;
    if (v.linerMode) {
        size_t id = static_cast<size_t>(v.lHole) * LINER_CATALOG_SIZE + v.lLiner;
        const ComboResult* res = id < v.lbyId.size() ? v.lbyId[id] : nullptr;
        std::string tag;
        if (v.ltags && v.lHole < static_cast<int>(v.ltagByHole.size())) {
            int ti = v.ltagByHole[v.lHole];
            if (ti >= 0 && static_cast<int>((*v.ltags)[ti].liner) == v.lLiner)
                tag = (*v.ltags)[ti].tagId;
        }
        drawLinerCombo(v.canvas, *v.lcorpus, static_cast<uint32_t>(v.lHole),
                       static_cast<uint32_t>(v.lLiner), res, tag, v.cam);
        char hint[192];
        std::snprintf(hint, sizeof(hint),
                      "LINER %d/%zu  n/p hole  [/] liner  d reject  f fit  s png  "
                      "l patterns  q quit",
                      v.lHole + 1, v.lcorpus->holes.size());
        v.canvas.labelPill(12, v.H - 30, hint, Color(30, 30, 30), 1,
                           Color(255, 255, 255), 0.8);
    } else {
        drawPattern(v.canvas, *v.ds, static_cast<uint32_t>(v.pi), v.cam, v.style,
                    v.showOverlays ? v.views : nullptr, v.focusSlot);
    }
    const std::vector<uint8_t>& rgb = v.canvas.rgb;
    size_t n = static_cast<size_t>(v.W) * v.H;
    for (size_t i = 0; i < n; ++i) {
        v.fb[i] = (static_cast<uint32_t>(rgb[3 * i]) << 16) |
                  (static_cast<uint32_t>(rgb[3 * i + 1]) << 8) |
                  static_cast<uint32_t>(rgb[3 * i + 2]);
    }
    XPutImage(v.dpy, v.win, v.gc, v.xi, 0, 0, 0, 0, v.W, v.H);
    XFlush(v.dpy);
}

void fitLinerComboCamera(Viewer& v) {
    const LinerHole& h = v.lcorpus->holes[v.lHole];
    std::vector<Vec2> lw = decodeContour(v.lcorpus->liners[v.lLiner].outline);
    for (Vec2& p : lw) p = transformPoint(h.jitter, p);
    std::vector<Vec2> hw = decodeContour(h.outline);
    double x0 = 1e300, y0 = 1e300, x1 = -1e300, y1 = -1e300;
    for (const Vec2& p : lw) {
        x0 = std::min(x0, p.x); x1 = std::max(x1, p.x);
        y0 = std::min(y0, p.y); y1 = std::max(y1, p.y);
    }
    for (const Vec2& p : hw) {
        x0 = std::min(x0, p.x); x1 = std::max(x1, p.x);
        y0 = std::min(y0, p.y); y1 = std::max(y1, p.y);
    }
    v.cam.w = v.W;
    v.cam.h = v.H;
    v.cam.fitRect(x0, y0, x1, y1, 60.0);
}

void cycleLinerHole(Viewer& v, int dir) {
    int n = static_cast<int>(v.lcorpus->holes.size());
    if (n == 0) return;
    v.lHole = ((v.lHole + dir) % n + n) % n;
    const LinerHole& h = v.lcorpus->holes[v.lHole];
    v.lLiner = static_cast<int>((h.grade - 1) * 2 + h.plannedSide);
    fitLinerComboCamera(v);
}

void cycleLinerLiner(Viewer& v, int dir) {
    int n = static_cast<int>(LINER_CATALOG_SIZE);
    v.lLiner = ((v.lLiner + dir) % n + n) % n;
    fitLinerComboCamera(v);
}

void jumpLinerDefect(Viewer& v, int dir) {
    int n = static_cast<int>(v.ldefects.size());
    if (n == 0) return;
    int cur = -1;
    for (int i = 0; i < n; ++i) {
        if (static_cast<int>(v.ldefects[i].first) == v.lHole) { cur = i; break; }
    }
    int ni = cur < 0 ? (dir > 0 ? 0 : n - 1) : (cur + dir + n) % n;
    v.lHole = static_cast<int>(v.ldefects[ni].first);
    v.lLiner = static_cast<int>(v.ldefects[ni].second);
    fitLinerComboCamera(v);
}

void focusOnSlot(Viewer& v, uint32_t slotId) {
    const Slot* s = nullptr;
    for (const Slot& sl : v.ds->slots) {
        if (sl.id == slotId && sl.pattern == static_cast<uint32_t>(v.pi)) {
            s = &sl;
            break;
        }
    }
    if (!s) return;
    v.focusSlot = static_cast<int>(slotId);
    v.cam.w = v.W;
    v.cam.h = v.H;
    v.cam.scale = 20.0;  // 0.05 mm per pixel: enough to read the clearance band
    v.cam.cx = s->anchor.x + s->normal.x * 7.0;
    v.cam.cy = s->anchor.y + s->normal.y * 7.0;
}

void selectPattern(Viewer& v, int pi) {
    int n = static_cast<int>(v.ds->patterns.size());
    if (n == 0) return;
    v.pi = ((pi % n) + n) % n;
    v.focusSlot = -1;
    v.cam.w = v.W;
    v.cam.h = v.H;
    v.cam.fitPattern(v.ds->patterns[v.pi], 46.0);
}

void cycleSlot(Viewer& v, int dir) {
    std::vector<uint32_t> ids;
    for (const Slot& s : v.ds->slots) {
        if (s.pattern == static_cast<uint32_t>(v.pi)) ids.push_back(s.id);
    }
    std::sort(ids.begin(), ids.end());
    if (ids.empty()) return;
    int cur = -1;
    for (int i = 0; i < static_cast<int>(ids.size()); ++i) {
        if (static_cast<int>(ids[i]) == v.focusSlot) cur = i;
    }
    int ni;
    if (cur < 0) ni = dir > 0 ? 0 : static_cast<int>(ids.size()) - 1;
    else ni = (cur + dir + static_cast<int>(ids.size())) % static_cast<int>(ids.size());
    focusOnSlot(v, ids[ni]);
}

void takeSnapshot(Viewer& v) {
    std::error_code ec;
    std::filesystem::create_directories(v.snapDir, ec);
    char path[300];
    if (v.linerMode) {
        std::snprintf(path, sizeof(path), "%s/liner_snap_%s_%s.png", v.snapDir.c_str(),
                      v.lcorpus->holes[v.lHole].id.c_str(),
                      v.lcorpus->liners[v.lLiner].id.c_str());
    } else {
        std::snprintf(path, sizeof(path), "%s/snapshot_R%02d_S%d.png",
                      v.snapDir.c_str(), v.pi + 1, v.focusSlot);
    }
    if (writePng(path, v.canvas)) {
        std::printf("nestview: snapshot -> %s\n", path);
        std::fflush(stdout);
    } else {
        std::fprintf(stderr, "nestview: snapshot write failed: %s\n", path);
    }
}

}  // namespace

int runX11Viewer(const Dataset& ds,
                 const std::vector<PlacementView>& overlays,
                 int initialPattern,
                 int initialFocusSlot,
                 const LinerViewData* liner) {
    Display* dpy = XOpenDisplay(nullptr);
    if (!dpy) {
        const char* disp = std::getenv("DISPLAY");
        std::fprintf(stderr,
                     "nestview: cannot open X display (DISPLAY=%s). "
                     "Use 'nestview --selftest' or '--shot' for offscreen PNG output.\n",
                     disp ? disp : "<unset>");
        return 2;
    }

    Viewer v;
    v.dpy = dpy;
    v.ds = &ds;
    v.views = &overlays;
    v.screen = DefaultScreen(dpy);
    v.visual = DefaultVisual(dpy, v.screen);
    v.depth = DefaultDepth(dpy, v.screen);
    v.canvas.resize(v.W, v.H, v.style.bg.r, v.style.bg.g, v.style.bg.b);
    v.cam.w = v.W;
    v.cam.h = v.H;
    selectPattern(v, initialPattern);
    if (initialFocusSlot >= 0) focusOnSlot(v, static_cast<uint32_t>(initialFocusSlot));

    if (liner && liner->corpus && liner->results) {
        v.lcorpus = liner->corpus;
        v.lresults = liner->results;
        v.ltags = liner->tags;
        v.lbyId.assign(v.lresults->size(), nullptr);
        for (const ComboResult& r : *v.lresults) {
            if (r.id < v.lbyId.size()) v.lbyId[r.id] = &r;
        }
        if (v.ltags) {
            v.ltagByHole.assign(v.lcorpus->holes.size(), -1);
            for (size_t i = 0; i < v.ltags->size(); ++i) {
                uint32_t h = (*v.ltags)[i].hole;
                if (h < v.ltagByHole.size()) v.ltagByHole[h] = static_cast<int>(i);
            }
        }
        for (const ComboResult& r : *v.lresults) {
            if (r.verdict == VERDICT_EXPOSED) v.ldefects.push_back({r.hole, r.liner});
        }
        int nh = static_cast<int>(v.lcorpus->holes.size());
        v.lHole = std::min(std::max(0, liner->initialHole), std::max(0, nh - 1));
        if (nh > 0) {
            const LinerHole& h = v.lcorpus->holes[v.lHole];
            v.lLiner = static_cast<int>((h.grade - 1) * 2 + h.plannedSide);
        }
        if (liner->startInLinerMode && nh > 0) {
            v.linerMode = true;
            fitLinerComboCamera(v);
        }
    }

    v.win = XCreateSimpleWindow(dpy, RootWindow(dpy, v.screen), 120, 80,
                                v.W, v.H, 0,
                                BlackPixel(dpy, v.screen),
                                WhitePixel(dpy, v.screen));
    XStoreName(dpy, v.win, "RingNest - native ring-pattern nesting workbench");
    XSetIconName(dpy, v.win, "RingNest");
    v.wmDelete = XInternAtom(dpy, "WM_DELETE_WINDOW", False);
    XSetWMProtocols(dpy, v.win, &v.wmDelete, 1);

    v.gc = XCreateGC(dpy, v.win, 0, nullptr);
    v.cursor = XCreateFontCursor(dpy, XC_crosshair);
    XDefineCursor(dpy, v.win, v.cursor);

    const long eventMask = ExposureMask | KeyPressMask | ButtonPressMask |
                           ButtonReleaseMask | PointerMotionMask | StructureNotifyMask;
    XSelectInput(dpy, v.win, eventMask);

    rebuildImage(v);
    XMapWindow(dpy, v.win);
    XFlush(dpy);

    bool running = true;
    while (running) {
        XEvent ev;
        XNextEvent(dpy, &ev);

        switch (ev.type) {
            case ClientMessage:
                if (static_cast<Atom>(ev.xclient.data.l[0]) == v.wmDelete) running = false;
                break;

            case ConfigureNotify: {
                int nw = ev.xconfigure.width;
                int nh = ev.xconfigure.height;
                if (nw >= 240 && nh >= 180 && (nw != v.W || nh != v.H)) {
                    v.W = nw;
                    v.H = nh;
                    v.canvas.resize(v.W, v.H, v.style.bg.r, v.style.bg.g, v.style.bg.b);
                    rebuildImage(v);
                    renderFrame(v);
                }
                break;
            }

            case Expose:
                if (ev.xexpose.count == 0) renderFrame(v);
                break;

            case KeyPress: {
                KeySym ks = XLookupKeysym(&ev.xkey, 0);
                if (v.linerMode) {
                    switch (ks) {
                        case XK_q:
                        case XK_Escape:
                            running = false;
                            break;
                        case XK_l:
                        case XK_L:
                            v.linerMode = false;
                            selectPattern(v, v.pi);
                            renderFrame(v);
                            break;
                        case XK_n:
                        case XK_N:
                        case XK_Right:
                        case XK_space:
                            cycleLinerHole(v, +1);
                            renderFrame(v);
                            break;
                        case XK_p:
                        case XK_P:
                        case XK_Left:
                            cycleLinerHole(v, -1);
                            renderFrame(v);
                            break;
                        case XK_bracketright:
                            cycleLinerLiner(v, +1);
                            renderFrame(v);
                            break;
                        case XK_bracketleft:
                            cycleLinerLiner(v, -1);
                            renderFrame(v);
                            break;
                        case XK_d:
                        case XK_D:
                            jumpLinerDefect(v, +1);
                            renderFrame(v);
                            break;
                        case XK_f:
                        case XK_F:
                            fitLinerComboCamera(v);
                            renderFrame(v);
                            break;
                        case XK_s:
                        case XK_S:
                            takeSnapshot(v);
                            break;
                        case XK_plus:
                        case XK_equal:
                        case XK_KP_Add:
                            v.cam.zoomAt(v.W * 0.5, v.H * 0.5, 1.25);
                            renderFrame(v);
                            break;
                        case XK_minus:
                        case XK_KP_Subtract:
                            v.cam.zoomAt(v.W * 0.5, v.H * 0.5, 1.0 / 1.25);
                            renderFrame(v);
                            break;
                        default:
                            break;
                    }
                    break;
                }
                switch (ks) {
                    case XK_q:
                    case XK_Escape:
                        running = false;
                        break;
                    case XK_n:
                    case XK_N:
                    case XK_Right:
                    case XK_Page_Down:
                    case XK_space:
                        selectPattern(v, v.pi + 1);
                        renderFrame(v);
                        break;
                    case XK_p:
                    case XK_P:
                    case XK_Left:
                    case XK_Page_Up:
                        selectPattern(v, v.pi - 1);
                        renderFrame(v);
                        break;
                    case XK_f:
                    case XK_F:
                        v.cam.fitPattern(ds.patterns[v.pi], 46.0);
                        renderFrame(v);
                        break;
                    case XK_r:
                    case XK_R:
                        renderFrame(v);
                        break;
                    case XK_o:
                    case XK_O:
                        v.showOverlays = !v.showOverlays;
                        renderFrame(v);
                        break;
                    case XK_g:
                    case XK_G:
                        v.style.drawGrid = !v.style.drawGrid;
                        renderFrame(v);
                        break;
                    case XK_l:
                    case XK_L:
                        if (v.lcorpus) {
                            v.linerMode = true;
                            fitLinerComboCamera(v);
                            renderFrame(v);
                        }
                        break;
                    case XK_s:
                    case XK_S:
                        takeSnapshot(v);
                        break;
                    case XK_bracketright:
                        cycleSlot(v, +1);
                        renderFrame(v);
                        break;
                    case XK_bracketleft:
                        cycleSlot(v, -1);
                        renderFrame(v);
                        break;
                    case XK_plus:
                    case XK_equal:
                    case XK_KP_Add:
                        v.cam.zoomAt(v.W * 0.5, v.H * 0.5, 1.25);
                        renderFrame(v);
                        break;
                    case XK_minus:
                    case XK_KP_Subtract:
                        v.cam.zoomAt(v.W * 0.5, v.H * 0.5, 1.0 / 1.25);
                        renderFrame(v);
                        break;
                    default:
                        break;
                }
                break;
            }

            case ButtonPress: {
                int button = ev.xbutton.button;
                int mx = ev.xbutton.x;
                int my = ev.xbutton.y;
                if (button == Button1) {
                    v.dragging = true;
                    v.clickMoved = false;
                    v.lastX = v.pressX = mx;
                    v.lastY = v.pressY = my;
                } else if (button == Button4) {
                    v.cam.zoomAt(mx, my, 1.18);
                    renderFrame(v);
                } else if (button == Button5) {
                    v.cam.zoomAt(mx, my, 1.0 / 1.18);
                    renderFrame(v);
                } else if (button == 6) {  // horizontal wheel left
                    v.cam.panPixels(-28, 0);
                    renderFrame(v);
                } else if (button == 7) {  // horizontal wheel right
                    v.cam.panPixels(28, 0);
                    renderFrame(v);
                }
                break;
            }

            case MotionNotify:
                if (v.dragging) {
                    int dx = ev.xmotion.x - v.lastX;
                    int dy = ev.xmotion.y - v.lastY;
                    if (std::abs(ev.xmotion.x - v.pressX) +
                                std::abs(ev.xmotion.y - v.pressY) >
                        5) {
                        v.clickMoved = true;
                    }
                    v.cam.panPixels(dx, dy);
                    v.lastX = ev.xmotion.x;
                    v.lastY = ev.xmotion.y;
                    renderFrame(v);
                }
                break;

            case ButtonRelease:
                if (ev.xbutton.button == Button1 && v.dragging) {
                    v.dragging = false;
                    if (!v.clickMoved) {
                        int mx = ev.xbutton.x;
                        int my = ev.xbutton.y;
                        uint32_t hit = UINT32_MAX;
                        double best = 18.0;
                        for (const Slot& s : ds.slots) {
                            if (s.pattern != static_cast<uint32_t>(v.pi)) continue;
                            Vec2 q = v.cam.w2p(s.anchor);
                            double d = std::hypot(q.x - mx, q.y - my);
                            if (d < best) {
                                best = d;
                                hit = s.id;
                            }
                        }
                        if (hit != UINT32_MAX) {
                            focusOnSlot(v, hit);
                            renderFrame(v);
                        }
                    }
                }
                break;

            default:
                break;
        }
    }

    if (v.xi) XDestroyImage(v.xi);
    if (v.cursor) XFreeCursor(dpy, v.cursor);
    if (v.gc) XFreeGC(dpy, v.gc);
    XDestroyWindow(dpy, v.win);
    XCloseDisplay(dpy);
    return 0;
}

}  // namespace nest
