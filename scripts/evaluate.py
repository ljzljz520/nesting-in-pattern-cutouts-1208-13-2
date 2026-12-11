#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
RingNest acceptance evaluator (stdlib only).

Run exactly as required by the project contract:
    python3 -I scripts/evaluate.py

It independently loads every produced artifact and gates the full requirement:
  * deterministic corpus totals (30 patterns / 3,000,000 edges / 5,000 trials /
    20 catalog pieces / 250 slots);
  * native BVH kernel vs edge-by-edge reference: identical fit flags, selections,
    piece ids and clearance values (exact, diff == 0);
  * independent raster cut oracle vs the real selected poses: recognized piece
    ids match 100% and kerf-corrected clearances agree within the gate;
  * performance contract on one host/trial set:
        native 5000-trial eval < 2000 ms (single core)
        native end-to-end <= 1/4 of reference end-to-end
        native peak RSS overhead <= 140 MiB;
  * liner fitting verification (内衬验配): 10 catalog liners / 8,000 holes /
    80,000 combos, exactly 8 exposed (露底) combos all intercepted and returned,
    7,992 assembly tags (装配签) with recallable narrowest-overlap positions;
    native BVH vs edge-by-edge reference agree exactly (<= 0.05 mm on the
    narrowest position, zero verdict mismatches); an independent pure-Python
    oracle recomputes every exposed combo plus a deterministic OK sample from
    the binary corpus; native 4-core batch eval < 1000 ms and >= 4x faster
    than the reference on the same machine;
  * visual artifacts for zoom inspection (30 overviews, difficulty zooms,
    236 per-selection cut shots, contact sheet SVG, preview gallery,
    liner catalog / hole grids / reject crops / tag recall shots).

Writes reports/acceptance_report.json and exits 0 only when every gate passes.
"""

import json
import math
import os
import platform
import sys
import time
from datetime import datetime, timezone
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
DATA = ROOT / "data"
REPORTS = ROOT / "reports"
BUILD = ROOT / "build"

# ---- Contract thresholds ---------------------------------------------------
TRIAL_EVAL_BUDGET_MS = 2000.0   # 5000 local placement trials, 3M-edge corpus
NATIVE_VS_REF_RATIO = 0.25      # native end-to-end must be <= 1/4 of reference
RSS_LIMIT_MIB = 140.0
CLEARANCE_DTOL_MM = 1e-9        # dual engines share one math core: exact match
CUT_CLEARANCE_LIMIT_MM = 0.10   # cut oracle at 32 px/mm (0.03125 mm/px);
                                # measured worst kerf-corrected error 0.0463 mm
CUT_IOU_MIN = 0.999
EXPECTED_PATTERNS = 30
EXPECTED_EDGES = 3_000_000
EXPECTED_TRIALS = 5000
EXPECTED_PIECES = 20
EXPECTED_SLOTS = 250
EXPECTED_ZOOMS = 13

# ---- Liner fitting verification contract (内衬验配) ------------------------
LINER_HOLES = 8000
LINER_LINERS = 10
LINER_COMBOS = 80000
LINER_GEOMETRIC_COMBOS = 16000
LINER_OK = 15992
LINER_EXPOSED = 8
LINER_TAGS = 7992
LINER_EVAL_BUDGET_MS = 1000.0   # 4-core batch verification of 80,000 combos
LINER_SPEEDUP_MIN = 4.0         # native single-thread vs edge-by-edge reference
LINER_TOL_MM = 0.05             # narrowest-position measurement tolerance
LINER_ORACLE_OK_SAMPLES = 24    # deterministic OK sample re-checked by the oracle


class Gate:
    def __init__(self):
        self.checks = []
        self.metrics = {}

    def add(self, name, ok, detail, **metrics):
        self.checks.append({"name": name, "pass": bool(ok), "detail": str(detail)})
        for k, v in metrics.items():
            self.metrics[k] = v
        return ok

    @property
    def passed(self):
        return all(c["pass"] for c in self.checks)


def load_json(path):
    with open(path, "r", encoding="utf-8") as f:
        return json.load(f)


def is_png(path):
    try:
        with open(path, "rb") as f:
            return f.read(8) == b"\x89PNG\r\n\x1a\n"
    except OSError:
        return False


# ---- Independent liner oracle (pure Python, reads the binary corpus) -------
# Mirrors the C++ geometry primitives exactly (same doubles, same tie-breaks)
# so the recomputed verdicts/overlaps are an independent check of both engines.

def _read_liner_corpus():
    import struct

    liners = []
    with open(DATA / "liners.lnr", "rb") as f:
        if f.read(8) != b"NESTLNR1":
            raise ValueError("bad liner magic")
        _ver, n = struct.unpack("<II", f.read(8))
        for _ in range(n):
            lid = f.read(16).split(b"\0", 1)[0].decode("ascii")
            grade, side, npts = struct.unpack("<III", f.read(12))
            q = struct.unpack("<%di" % (npts * 2), f.read(npts * 8))
            liners.append({
                "id": lid, "grade": grade, "side": side,
                "pts": [(q[2 * i] / 1000.0, q[2 * i + 1] / 1000.0)
                        for i in range(npts)],
            })
    holes = []
    with open(DATA / "liner_jobs.ljb", "rb") as f:
        if f.read(8) != b"NESTLJB1":
            raise ValueError("bad liner job magic")
        _ver, n = struct.unpack("<II", f.read(8))
        for _ in range(n):
            hid = f.read(16).split(b"\0", 1)[0].decode("ascii")
            grade, _family, pside = struct.unpack("<III", f.read(12))
            req, jx, jy, ja = struct.unpack("<dddd", f.read(32))
            (npts,) = struct.unpack("<I", f.read(4))
            q = struct.unpack("<%di" % (npts * 2), f.read(npts * 8))
            holes.append({
                "id": hid, "grade": grade, "planned_side": pside, "required": req,
                "jitter": (jx, jy, ja),
                "pts": [(q[2 * i] / 1000.0, q[2 * i + 1] / 1000.0)
                        for i in range(npts)],
            })
    return liners, holes


def _pt_seg_d2(px, py, ax, ay, bx, by):
    abx = bx - ax
    aby = by - ay
    l2 = abx * abx + aby * aby
    t = 0.0
    if l2 > 1e-24:
        t = ((px - ax) * abx + (py - ay) * aby) / l2
        t = 0.0 if t < 0.0 else (1.0 if t > 1.0 else t)
    qx = ax + abx * t
    qy = ay + aby * t
    dx = px - qx
    dy = py - qy
    return dx * dx + dy * dy


def _on_seg(px, py, ax, ay, bx, by):
    return (min(ax, bx) - 1e-7 <= px <= max(ax, bx) + 1e-7
            and min(ay, by) - 1e-7 <= py <= max(ay, by) + 1e-7)


def _seg_seg_d2(ax, ay, bx, by, cx, cy, dx, dy):
    eps = 1e-9
    o1 = (bx - ax) * (cy - ay) - (by - ay) * (cx - ax)
    o2 = (bx - ax) * (dy - ay) - (by - ay) * (dx - ax)
    o3 = (dx - cx) * (ay - cy) - (dy - cy) * (ax - cx)
    o4 = (dx - cx) * (by - cy) - (dy - cy) * (bx - cx)
    if ((((o1 > eps and o2 < -eps) or (o1 < -eps and o2 > eps))
            and ((o3 > eps and o4 < -eps) or (o3 < -eps and o4 > eps)))
            or (abs(o1) <= eps and _on_seg(cx, cy, ax, ay, bx, by))
            or (abs(o2) <= eps and _on_seg(dx, dy, ax, ay, bx, by))
            or (abs(o3) <= eps and _on_seg(ax, ay, cx, cy, dx, dy))
            or (abs(o4) <= eps and _on_seg(bx, by, cx, cy, dx, dy))):
        return 0.0
    return min(_pt_seg_d2(ax, ay, cx, cy, dx, dy),
               _pt_seg_d2(bx, by, cx, cy, dx, dy),
               _pt_seg_d2(cx, cy, ax, ay, bx, by),
               _pt_seg_d2(dx, dy, ax, ay, bx, by))


def _point_inside(px, py, poly):
    inside = False
    j = len(poly) - 1
    for i in range(len(poly)):
        ax, ay = poly[j]
        bx, by = poly[i]
        if (ay > py) != (by > py):
            xint = ax + (py - ay) * (bx - ax) / (by - ay)
            if xint > px:
                inside = not inside
        j = i
    return inside


def _proj(px, py, ux, uy, vx, vy):
    uvx = vx - ux
    uvy = vy - uy
    l2 = uvx * uvx + uvy * uvy
    t = ((px - ux) * uvx + (py - uy) * uvy) / l2 if l2 > 1e-24 else 0.0
    t = 0.0 if t < 0.0 else (1.0 if t > 1.0 else t)
    return ux + uvx * t, uy + uvy * t


def _closest_pt_on_hole_edge(ax, ay, bx, by, cx, cy, dx, dy):
    # Mirror of segSegClosestPoints: same candidate order, same intersection solve.
    if _seg_seg_d2(ax, ay, bx, by, cx, cy, dx, dy) == 0.0:
        rx, ry = bx - ax, by - ay
        sx, sy = dx - cx, dy - cy
        den = rx * sy - ry * sx
        if abs(den) > 1e-24:
            t = ((cx - ax) * sy - (cy - ay) * sx) / den
            t = 0.0 if t < 0.0 else (1.0 if t > 1.0 else t)
            return ax + rx * t, ay + ry * t
        return ax, ay
    best = float("inf")
    px = py = 0.0
    qx, qy = _proj(ax, ay, cx, cy, dx, dy)
    d2 = (ax - qx) ** 2 + (ay - qy) ** 2
    if d2 < best:
        best, px, py = d2, ax, ay
    qx, qy = _proj(bx, by, cx, cy, dx, dy)
    d2 = (bx - qx) ** 2 + (by - qy) ** 2
    if d2 < best:
        best, px, py = d2, bx, by
    qx, qy = _proj(cx, cy, ax, ay, bx, by)
    d2 = (cx - qx) ** 2 + (cy - qy) ** 2
    if d2 < best:
        best, px, py = d2, qx, qy
    qx, qy = _proj(dx, dy, ax, ay, bx, by)
    d2 = (dx - qx) ** 2 + (dy - qy) ** 2
    if d2 < best:
        best, px, py = d2, qx, qy
    return px, py


def _oracle_combo(liner_pts, hole_frame, required):
    """Recompute one combo edge-by-edge; returns (verdict, overlap, depth, hx, hy)
    with hx/hy the narrowest point on the hole edge (liner frame)."""
    n = len(hole_frame)
    m = len(liner_pts)
    covered = True
    depth2 = -1.0
    for px, py in hole_frame:
        if _point_inside(px, py, liner_pts):
            continue
        covered = False
        d2 = min(_pt_seg_d2(px, py, liner_pts[j][0], liner_pts[j][1],
                            liner_pts[(j + 1) % m][0], liner_pts[(j + 1) % m][1])
                 for j in range(m))
        if d2 > depth2:
            depth2 = d2
    best = float("inf")
    best_he = best_le = -1
    for i in range(n):
        ax, ay = hole_frame[i]
        bx, by = hole_frame[(i + 1) % n]
        x0 = ax if ax < bx else bx
        x1 = bx if ax < bx else ax
        y0 = ay if ay < by else by
        y1 = by if ay < by else ay
        for j in range(m):
            cx, cy = liner_pts[j]
            dx, dy = liner_pts[(j + 1) % m]
            gx = max(min(cx, dx) - x1, x0 - max(cx, dx), 0.0)
            if gx * gx > best:
                continue
            gy = max(min(cy, dy) - y1, y0 - max(cy, dy), 0.0)
            if gx * gx + gy * gy > best:
                continue
            d2 = _seg_seg_d2(ax, ay, bx, by, cx, cy, dx, dy)
            if d2 < best or (d2 == best
                             and (i < best_he or (i == best_he and j < best_le))):
                best = d2
                best_he = i
                best_le = j
    overlap = math.sqrt(best)
    if not covered or best <= 1e-12:
        verdict = "exposed"
    elif overlap + 2e-3 >= required:
        verdict = "ok"
    else:
        verdict = "overlap-short"
    depth = math.sqrt(depth2) if depth2 > 0.0 else 0.0
    hx = hy = 0.0
    if best_he >= 0:
        ax, ay = hole_frame[best_he]
        bx, by = hole_frame[(best_he + 1) % n]
        cx, cy = liner_pts[best_le]
        dx, dy = liner_pts[(best_le + 1) % m]
        hx, hy = _closest_pt_on_hole_edge(ax, ay, bx, by, cx, cy, dx, dy)
    return verdict, overlap, depth, hx, hy


def run_liner_oracle(liner_native):
    """Recompute all exposed combos plus a deterministic OK sample straight from
    the binary corpus; compare verdicts, overlaps and narrowest positions."""
    liners, holes = _read_liner_corpus()
    rec_by_id = {int(c["id"]): c for c in liner_native.get("combos", [])}
    exposed_ids = sorted(cid for cid, c in rec_by_id.items()
                         if c.get("verdict") == "exposed")
    ok_ids = sorted(cid for cid, c in rec_by_id.items() if c.get("verdict") == "ok")
    if not exposed_ids or not ok_ids:
        raise ValueError("results file has no exposed/ok combos to recompute")
    sample_ids = exposed_ids + [
        ok_ids[k * len(ok_ids) // LINER_ORACLE_OK_SAMPLES]
        for k in range(LINER_ORACLE_OK_SAMPLES)
    ]
    mismatches = []
    max_ovl = max_loc = max_depth = 0.0
    for cid in sample_ids:
        rec = rec_by_id[cid]
        hi, li = divmod(cid, LINER_LINERS)
        hole = holes[hi]
        jx, jy, ja = hole["jitter"]
        c = math.cos(ja)
        s = math.sin(ja)
        ix = -c * jx - s * jy
        iy = s * jx - c * jy
        ca = math.cos(-ja)
        sa = math.sin(-ja)
        frame = [(ix + ca * px - sa * py, iy + sa * px + ca * py)
                 for px, py in hole["pts"]]
        verdict, overlap, depth, hx, hy = _oracle_combo(
            liners[li]["pts"], frame, hole["required"])
        if verdict != rec.get("verdict"):
            mismatches.append(f"combo {cid} verdict {verdict} != {rec.get('verdict')}")
            continue
        dov = abs(overlap - float(rec.get("overlap_mm", -1)))
        max_ovl = max(max_ovl, dov)
        if dov > LINER_TOL_MM:
            mismatches.append(f"combo {cid} overlap diff {dov:.5f}mm")
        if verdict == "exposed":
            dd = abs(depth - float(rec.get("exposed_depth_mm", -1)))
            max_depth = max(max_depth, dd)
            if dd > LINER_TOL_MM:
                mismatches.append(f"combo {cid} depth diff {dd:.5f}mm")
        else:
            whx = jx + c * hx - s * hy
            why = jy + s * hx + c * hy
            dl = math.hypot(whx - float(rec.get("hx", 1e9)),
                            why - float(rec.get("hy", 1e9)))
            max_loc = max(max_loc, dl)
            if dl > LINER_TOL_MM:
                mismatches.append(f"combo {cid} location diff {dl:.5f}mm")
    return {
        "ok": not mismatches,
        "combos": len(sample_ids),
        "exposed": len(exposed_ids),
        "max_overlap_diff_mm": max_ovl,
        "max_location_diff_mm": max_loc,
        "max_depth_diff_mm": max_depth,
        "mismatches": mismatches,
    }


def main():
    g = Gate()
    failures = []

    # ---- 1. deterministic dataset -----------------------------------------
    try:
        manifest = load_json(DATA / "manifest.json")
        totals = manifest.get("totals", {})
        data_ok = (
            totals.get("edges") == EXPECTED_EDGES
            and totals.get("trials") == EXPECTED_TRIALS
            and manifest.get("options", {}).get("pattern_count") == EXPECTED_PATTERNS
            and manifest.get("options", {}).get("slot_count") == EXPECTED_SLOTS
            and len(manifest.get("pieces", [])) == EXPECTED_PIECES
            and len(manifest.get("patterns", [])) == EXPECTED_PATTERNS
        )
        g.add(
            "dataset-exact-totals", data_ok,
            f"edges={totals.get('edges')} trials={totals.get('trials')} "
            f"patterns={len(manifest.get('patterns', []))} "
            f"pieces={len(manifest.get('pieces', []))} slots="
            f"{manifest.get('options', {}).get('slot_count')}",
            dataset_edges=totals.get("edges"),
            dataset_trials=totals.get("trials"),
        )
        if not data_ok:
            failures.append("dataset totals")
    except Exception as exc:  # noqa: BLE001
        g.add("dataset-exact-totals", False, f"cannot load manifest: {exc}")
        failures.append("dataset manifest")
        manifest = None

    for rel, min_bytes in [
        ("data/ring30.rng", 20_000_000),
        ("data/catalog.pie", 1_000),
        ("data/trials.trl", 100_000),
    ]:
        p = ROOT / rel
        ok = p.is_file() and p.stat().st_size >= min_bytes
        g.add(f"artifact-{rel.split('/')[-1]}", ok,
              f"{rel} size={p.stat().st_size if p.exists() else 0}")
        if not ok:
            failures.append(rel)

    preview_svgs = sorted((DATA / "preview").glob("R*.svg")) if (DATA / "preview").is_dir() else []
    g.add("data-preview-gallery",
          (DATA / "preview" / "index.html").is_file() and len(preview_svgs) == EXPECTED_PATTERNS,
          f"preview svg={len(preview_svgs)}, index.html={(DATA / 'preview' / 'index.html').is_file()}")
    if len(preview_svgs) != EXPECTED_PATTERNS:
        failures.append("data/preview")

    # ---- 2. result files ---------------------------------------------------
    try:
        native = load_json(REPORTS / "native_results.json")
    except Exception as exc:  # noqa: BLE001
        native = None
        g.add("native-results-load", False, str(exc))
        failures.append("native_results.json")
    try:
        ref = load_json(REPORTS / "ref_results.json")
    except Exception as exc:  # noqa: BLE001
        ref = None
        g.add("ref-results-load", False, str(exc))
        failures.append("ref_results.json")
    try:
        cross = load_json(REPORTS / "crosscheck.json")
    except Exception as exc:  # noqa: BLE001
        cross = None
        g.add("crosscheck-load", False, str(exc))
        failures.append("crosscheck.json")
    try:
        cut = load_json(REPORTS / "cut_report.json")
    except Exception as exc:  # noqa: BLE001
        cut = None
        g.add("cut-report-load", False, str(exc))
        failures.append("cut_report.json")

    # ---- 3. dual-engine agreement ------------------------------------------
    if cross is not None:
        cross_ok = (
            cross.get("pass") is True
            and cross.get("trial_count") == EXPECTED_TRIALS
            and cross.get("selection_count") == EXPECTED_SLOTS
            and float(cross.get("max_clearance_diff_mm", 1e9)) <= CLEARANCE_DTOL_MM
            and int(cross.get("fit_mismatches", 1)) == 0
            and int(cross.get("contained_mismatches", 1)) == 0
            and int(cross.get("selection_mismatches", 1)) == 0
            and float(cross.get("selection_max_clearance_diff_mm", 1e9)) <= CLEARANCE_DTOL_MM
        )
        g.add(
            "native-vs-reference-exact", cross_ok,
            f"pass={cross.get('pass')} maxClearanceDiff={cross.get('max_clearance_diff_mm')} "
            f"fitMismatch={cross.get('fit_mismatches')} "
            f"containMismatch={cross.get('contained_mismatches')} "
            f"selectionMismatch={cross.get('selection_mismatches')}",
            cross_max_clearance_diff_mm=cross.get("max_clearance_diff_mm"),
            cross_fit_mismatches=cross.get("fit_mismatches"),
            cross_selection_mismatches=cross.get("selection_mismatches"),
        )
        if not cross_ok:
            failures.append("crosscheck")

    # ---- 4. performance contract -------------------------------------------
    if native is not None and ref is not None:
        npf = native.get("perf", {})
        rpf = ref.get("perf", {})
        eval_ms = float(npf.get("eval_ms", float("inf")))
        nat_total = float(npf.get("total_ms", float("inf")))
        ref_total = float(rpf.get("total_ms", float("inf")))
        rss = float(npf.get("peak_rss_mib", float("inf")))
        ratio = nat_total / ref_total if ref_total > 0 else float("inf")

        eval_ok = eval_ms < TRIAL_EVAL_BUDGET_MS
        g.add(
            "perf-5000-trials-under-2s", eval_ok,
            f"native eval={eval_ms:.1f} ms (budget {TRIAL_EVAL_BUDGET_MS:.0f} ms, "
            f"{EXPECTED_TRIALS} trials over {EXPECTED_EDGES} edges, threads={npf.get('threads')})",
            native_eval_ms=round(eval_ms, 3),
        )
        if not eval_ok:
            failures.append("eval latency")

        ratio_ok = ratio <= NATIVE_VS_REF_RATIO
        g.add(
            "perf-native-within-quarter-reference", ratio_ok,
            f"native total={nat_total:.1f} ms vs reference total={ref_total:.1f} ms "
            f"ratio={ratio:.5f} (limit {NATIVE_VS_REF_RATIO})",
            native_total_ms=round(nat_total, 3),
            reference_total_ms=round(ref_total, 3),
            speedup_ratio=round(ratio, 6),
        )
        if not ratio_ok:
            failures.append("speed ratio")

        rss_ok = rss <= RSS_LIMIT_MIB
        g.add(
            "perf-memory-under-140mib", rss_ok,
            f"native peak RSS={rss:.1f} MiB (limit {RSS_LIMIT_MIB:.0f} MiB)",
            native_peak_rss_mib=rss,
        )
        if not rss_ok:
            failures.append("memory")

    # ---- 5. cut oracle three-way agreement ---------------------------------
    selected_by_slot = {}
    selected_count = 0
    if native is not None:
        for s in native.get("selections", []):
            if s.get("selected"):
                selected_count += 1
                selected_by_slot[int(s["slot"])] = s

    if cut is not None:
        summary = cut.get("summary", {})
        items = cut.get("items", [])
        id_ok = summary.get("id_match_rate") == 1.0 and summary.get("id_matches") == len(items)
        clear_ok = summary.get("clearance_pass") == len(items) and summary.get("pass") is True
        err = float(summary.get("max_clearance_error_mm", float("inf")))
        err_ok = err <= CUT_CLEARANCE_LIMIT_MM

        per_item_bad = []
        shot_missing = []
        iou_min = 1.0
        id_link_bad = []
        for it in items:
            iou_min = min(iou_min, float(it.get("template_iou", 0.0)))
            if not it.get("id_match") or not it.get("clearance_ok"):
                per_item_bad.append(it.get("slot"))
            if float(it.get("template_iou", 0.0)) < CUT_IOU_MIN:
                per_item_bad.append(f"iou:{it.get('slot')}")
            shot = REPORTS / "cut_views" / str(it.get("shot", ""))
            if not is_png(shot):
                shot_missing.append(it.get("shot"))
            slot = int(it.get("slot", -1))
            sel = selected_by_slot.get(slot)
            if sel is None:
                id_link_bad.append(f"slot {slot} not selected in native")
            else:
                if it.get("selected_piece_id") != sel.get("piece_id"):
                    id_link_bad.append(f"slot {slot} id {it.get('selected_piece_id')} != "
                                       f"native {sel.get('piece_id')}")
                if abs(float(it.get("kernel_clearance_mm", 0.0)) -
                       float(sel.get("clearance_mm", 0.0))) > 1e-9:
                    id_link_bad.append(f"slot {slot} clearance link mismatch")

        cut_ok = (
            len(items) == selected_count
            and id_ok and clear_ok and err_ok
            and not per_item_bad and not shot_missing and not id_link_bad
        )
        g.add(
            "cut-oracle-three-way-agreement", cut_ok,
            f"items={len(items)} nativeSelected={selected_count} "
            f"idMatches={summary.get('id_matches')} idRate={summary.get('id_match_rate')} "
            f"clearancePass={summary.get('clearance_pass')} maxErr={err:.5f} mm "
            f"meanErr={summary.get('mean_clearance_error_mm')} iouMin={iou_min:.6f} "
            f"bad={per_item_bad[:5]} shotMissing={len(shot_missing)} "
            f"linkBad={id_link_bad[:5]}",
            cut_items=len(items),
            cut_id_match_rate=summary.get("id_match_rate"),
            cut_max_clearance_error_mm=err,
            cut_mean_clearance_error_mm=summary.get("mean_clearance_error_mm"),
            cut_min_template_iou=iou_min,
            selected_slots=selected_count,
        )
        if not cut_ok:
            failures.append("cut oracle")

        svg = REPORTS / "cut_samples.svg"
        svg_ok = svg.is_file() and svg.stat().st_size > 20_000 and "<svg" in svg.read_text(
            encoding="utf-8", errors="replace")[:2000]
        g.add("cut-contact-sheet-svg", svg_ok,
              f"cut_samples.svg size={svg.stat().st_size if svg.exists() else 0}")
        if not svg_ok:
            failures.append("cut svg")

    cut_shots = list((REPORTS / "cut_views").glob("*.png")) if (REPORTS / "cut_views").is_dir() else []
    g.add("cut-shot-count", len(cut_shots) == selected_count and selected_count > 0,
          f"reports/cut_views png={len(cut_shots)} expected={selected_count}")
    if len(cut_shots) != selected_count:
        failures.append("cut shots")

    # ---- 6. viewer artifacts ------------------------------------------------
    view_dir = REPORTS / "views"
    overviews = sorted(view_dir.glob("overview_R*.png")) if view_dir.is_dir() else []
    zooms = sorted(view_dir.glob("zoom_*.png")) if view_dir.is_dir() else []
    bad_png = [p.name for p in overviews + zooms if not is_png(p)]
    views_ok = (
        len(overviews) == EXPECTED_PATTERNS
        and len(zooms) >= EXPECTED_ZOOMS
        and (view_dir / "index.html").is_file()
        and not bad_png
    )
    g.add(
        "viewer-offscreen-views", views_ok,
        f"overviews={len(overviews)}/{EXPECTED_PATTERNS} zooms={len(zooms)} "
        f"gallery={(view_dir / 'index.html').is_file()} badPng={bad_png[:5]}",
        overview_pngs=len(overviews), zoom_pngs=len(zooms),
    )
    if not views_ok:
        failures.append("viewer views")

    # ---- 6.5 liner fitting verification (内衬验配) --------------------------
    liner_manifest = liner_native = liner_ref = liner_cross = liner_tags = None
    for name, path in [
        ("liner-manifest", DATA / "liner_manifest.json"),
        ("liner-results", REPORTS / "liner_results.json"),
        ("liner-results-ref", REPORTS / "liner_results_ref.json"),
        ("liner-cross", REPORTS / "liner_cross.json"),
        ("liner-tags", REPORTS / "liner_tags.json"),
    ]:
        try:
            val = load_json(path)
        except Exception as exc:  # noqa: BLE001
            val = None
            g.add(f"liner-load-{name}", False, str(exc))
            failures.append(name)
        if name == "liner-manifest":
            liner_manifest = val
        elif name == "liner-results":
            liner_native = val
        elif name == "liner-results-ref":
            liner_ref = val
        elif name == "liner-cross":
            liner_cross = val
        else:
            liner_tags = val

    if liner_manifest is not None:
        totals = liner_manifest.get("totals", {})
        defects = liner_manifest.get("defects", [])
        corpus_ok = (
            totals.get("liners") == LINER_LINERS
            and totals.get("holes") == LINER_HOLES
            and totals.get("combos") == LINER_COMBOS
            and len(liner_manifest.get("liners", [])) == LINER_LINERS
            and len(defects) == LINER_EXPOSED
            and liner_manifest.get("options", {}).get("hole_count") == LINER_HOLES
        )
        g.add(
            "liner-corpus-totals", corpus_ok,
            f"liners={totals.get('liners')} holes={totals.get('holes')} "
            f"combos={totals.get('combos')} defects={len(defects)}",
            liner_corpus_holes=totals.get("holes"),
            liner_corpus_combos=totals.get("combos"),
        )
        if not corpus_ok:
            failures.append("liner corpus")

    for rel, min_bytes in [
        ("data/liners.lnr", 40_000),
        ("data/liner_jobs.ljb", 8_000_000),
    ]:
        p = ROOT / rel
        ok = p.is_file() and p.stat().st_size >= min_bytes
        g.add(f"artifact-{rel.split('/')[-1]}", ok,
              f"{rel} size={p.stat().st_size if p.exists() else 0}")
        if not ok:
            failures.append(rel)

    if liner_native is not None:
        counts = liner_native.get("counts", {})
        perf = liner_native.get("perf", {})
        counts_ok = (
            counts.get("holes") == LINER_HOLES
            and counts.get("liners") == LINER_LINERS
            and counts.get("combos") == LINER_COMBOS
            and counts.get("geometric_combos") == LINER_GEOMETRIC_COMBOS
            and counts.get("ok") == LINER_OK
            and counts.get("grade_mismatch") == LINER_COMBOS - LINER_GEOMETRIC_COMBOS
            and counts.get("exposed") == LINER_EXPOSED
            and counts.get("overlap_short") == 0
            and len(liner_native.get("combos", [])) == LINER_COMBOS
        )
        g.add(
            "liner-batch-counts", counts_ok,
            f"combos={counts.get('combos')} ok={counts.get('ok')} "
            f"exposed={counts.get('exposed')} mismatch={counts.get('grade_mismatch')} "
            f"short={counts.get('overlap_short')}",
            liner_ok=counts.get("ok"),
            liner_exposed=counts.get("exposed"),
        )
        if not counts_ok:
            failures.append("liner counts")

        eval_ms = float(perf.get("eval_ms", float("inf")))
        eval_ok = eval_ms < LINER_EVAL_BUDGET_MS and perf.get("threads") == 4
        g.add(
            "liner-perf-4core-under-1s", eval_ok,
            f"native eval={eval_ms:.1f} ms on {perf.get('threads')} threads "
            f"(budget {LINER_EVAL_BUDGET_MS:.0f} ms for {LINER_COMBOS} combos)",
            liner_eval_ms=round(eval_ms, 3),
        )
        if not eval_ok:
            failures.append("liner eval latency")

        if liner_ref is not None:
            ref_eval = float(liner_ref.get("perf", {}).get("eval_ms", 0.0))
            nat_1t = float(perf.get("eval_1t_ms", float("inf")))
            speedup = ref_eval / nat_1t if nat_1t > 0 else 0.0
            speed_ok = speedup >= LINER_SPEEDUP_MIN
            g.add(
                "liner-speedup-vs-reference", speed_ok,
                f"reference={ref_eval:.1f} ms vs native-1t={nat_1t:.1f} ms "
                f"speedup={speedup:.2f}x (min {LINER_SPEEDUP_MIN:.0f}x)",
                liner_ref_eval_ms=round(ref_eval, 3),
                liner_native_1t_ms=round(nat_1t, 3),
                liner_speedup=round(speedup, 3),
            )
            if not speed_ok:
                failures.append("liner speedup")

    if liner_cross is not None:
        cross_ok = (
            liner_cross.get("pass") is True
            and liner_cross.get("combos") == LINER_COMBOS
            and liner_cross.get("verdict_mismatches") == 0
            and liner_cross.get("location_mismatches") == 0
            and float(liner_cross.get("max_overlap_diff_mm", 1e9)) <= LINER_TOL_MM
            and float(liner_cross.get("max_location_diff_mm", 1e9)) <= LINER_TOL_MM
        )
        g.add(
            "liner-cross-exact", cross_ok,
            f"pass={liner_cross.get('pass')} "
            f"verdictMismatch={liner_cross.get('verdict_mismatches')} "
            f"locMismatch={liner_cross.get('location_mismatches')} "
            f"maxOvlDiff={liner_cross.get('max_overlap_diff_mm')} "
            f"maxLocDiff={liner_cross.get('max_location_diff_mm')}",
            liner_cross_max_overlap_diff_mm=liner_cross.get("max_overlap_diff_mm"),
            liner_cross_max_location_diff_mm=liner_cross.get("max_location_diff_mm"),
        )
        if not cross_ok:
            failures.append("liner crosscheck")

    if liner_manifest is not None and liner_native is not None and liner_tags is not None:
        defect_combos = {int(d["combo"]) for d in liner_manifest.get("defects", [])}
        defect_holes = {d["hole_id"] for d in liner_manifest.get("defects", [])}
        defect_liner_by_combo = {int(d["combo"]): d["liner_id"]
                                 for d in liner_manifest.get("defects", [])}
        exposed = [c for c in liner_native.get("combos", []) if c["verdict"] == "exposed"]
        exposed_ids = {int(c["id"]) for c in exposed}
        intercepted = liner_tags.get("intercepted_list", [])
        intercepted_holes = {e["hole_id"] for e in intercepted}
        intercept_ok = (
            exposed_ids == defect_combos
            and intercepted_holes == defect_holes
            and len(intercepted) == LINER_EXPOSED
            and all(c["verdict"] == "exposed"
                    and c["liner_id"] == defect_liner_by_combo[int(c["id"])]
                    and c["hole_id"] in defect_holes
                    and float(c.get("exposed_depth_mm", 0.0)) > 0.0
                    for c in exposed)
        )
        g.add(
            "liner-interception-exact", intercept_ok,
            f"exposed={sorted(exposed_ids)} planned={sorted(defect_combos)} "
            f"intercepted={sorted(intercepted_holes)}",
            liner_intercepted=len(intercepted),
        )
        if not intercept_ok:
            failures.append("liner interception")

        tags = liner_tags.get("tags", [])
        summary = liner_tags.get("summary", {})
        tag_ids = [t["tag_id"] for t in tags]
        tag_holes = {t["hole_id"] for t in tags}
        tags_ok = (
            summary.get("tags") == LINER_TAGS
            and summary.get("intercepted") == LINER_EXPOSED
            and summary.get("holes") == LINER_HOLES
            and len(tags) == LINER_TAGS
            and len(set(tag_ids)) == LINER_TAGS
            and len(tag_holes) == LINER_TAGS
            and not (tag_holes & defect_holes)
            and all(float(t["overlap_mm"]) + 2e-3 >= float(t["required_mm"])
                    and "hx" in t and "hy" in t and "hole_edge" in t
                    for t in tags)
        )
        g.add(
            "liner-tags-integrity", tags_ok,
            f"tags={len(tags)} uniqueIds={len(set(tag_ids))} "
            f"uniqueHoles={len(tag_holes)} interceptedOverlap={len(tag_holes & defect_holes)}",
            liner_tags=len(tags),
        )
        if not tags_ok:
            failures.append("liner tags")

    if liner_native is not None:
        try:
            t0 = time.monotonic()
            oracle = run_liner_oracle(liner_native)
            oracle_ms = (time.monotonic() - t0) * 1000.0
            oracle_ok = oracle["ok"]
            g.add(
                "liner-python-oracle", oracle_ok,
                f"recomputed {oracle['combos']} combos "
                f"({oracle['exposed']} exposed + {LINER_ORACLE_OK_SAMPLES} ok) "
                f"maxOvlDiff={oracle['max_overlap_diff_mm']:.6f}mm "
                f"maxLocDiff={oracle['max_location_diff_mm']:.6f}mm "
                f"maxDepthDiff={oracle['max_depth_diff_mm']:.6f}mm "
                f"bad={oracle['mismatches'][:4]} ({oracle_ms:.0f} ms)",
                liner_oracle_max_overlap_diff_mm=oracle["max_overlap_diff_mm"],
                liner_oracle_max_location_diff_mm=oracle["max_location_diff_mm"],
                liner_oracle_ms=round(oracle_ms, 1),
            )
            if not oracle_ok:
                failures.append("liner python oracle")
        except Exception as exc:  # noqa: BLE001
            g.add("liner-python-oracle", False, f"oracle failed: {exc}")
            failures.append("liner python oracle")

    view_dir = REPORTS / "liner_views"
    rejects = sorted(view_dir.glob("liner_reject_*.png")) if view_dir.is_dir() else []
    tagshots = sorted(view_dir.glob("liner_tag_*.png")) if view_dir.is_dir() else []
    liner_pngs = ([view_dir / n for n in ("liner_catalog.png", "liner_holes.png",
                                          "liner_holes_defects.png",
                                          "recall_tag.png", "recall_reject.png")]
                  + rejects + tagshots)
    bad_liner_png = [p.name for p in liner_pngs if not is_png(p)]
    liner_views_ok = (
        (view_dir / "index.html").is_file()
        and len(rejects) == LINER_EXPOSED
        and len(tagshots) >= 24
        and not bad_liner_png
    )
    g.add(
        "liner-view-artifacts", liner_views_ok,
        f"rejects={len(rejects)}/{LINER_EXPOSED} tagShots={len(tagshots)} "
        f"gallery={(view_dir / 'index.html').is_file()} badPng={bad_liner_png[:5]}",
        liner_reject_pngs=len(rejects),
        liner_tag_pngs=len(tagshots),
    )
    if not liner_views_ok:
        failures.append("liner views")

    for exe in ["nestnative", "nestref", "nestcrosscheck", "nestcut", "nestview",
                "nestliner", "ringgen"]:
        p = BUILD / exe
        g.add(f"binary-{exe}", p.is_file() and os.access(p, os.X_OK), f"{p}")
        if not (p.is_file() and os.access(p, os.X_OK)):
            failures.append(f"binary {exe}")

    # ---- 7. report ----------------------------------------------------------
    report = {
        "schema": "nest-acceptance/1",
        "generated_at_utc": datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
        "host": {
            "platform": platform.platform(),
            "machine": platform.machine(),
            "processor": platform.processor(),
            "python": platform.python_version(),
            "cpu_count": os.cpu_count(),
        },
        "thresholds": {
            "trial_eval_budget_ms": TRIAL_EVAL_BUDGET_MS,
            "native_vs_ref_ratio_max": NATIVE_VS_REF_RATIO,
            "rss_limit_mib": RSS_LIMIT_MIB,
            "cross_clearance_diff_mm": CLEARANCE_DTOL_MM,
            "cut_clearance_limit_mm": CUT_CLEARANCE_LIMIT_MM,
            "cut_iou_min": CUT_IOU_MIN,
            "liner_eval_budget_ms": LINER_EVAL_BUDGET_MS,
            "liner_speedup_min": LINER_SPEEDUP_MIN,
            "liner_tolerance_mm": LINER_TOL_MM,
            "liner_expected_exposed": LINER_EXPOSED,
        },
        "metrics": g.metrics,
        "checks": g.checks,
        "failures": failures,
        "pass": g.passed,
    }
    out = REPORTS / "acceptance_report.json"
    out.write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")

    # ---- console summary ----------------------------------------------------
    print("=" * 78)
    print("RingNest 验收评估 / Acceptance evaluation")
    print("=" * 78)
    for c in g.checks:
        mark = "PASS" if c["pass"] else "FAIL"
        print(f"[{mark}] {c['name']}")
        print(f"       {c['detail']}")
    print("-" * 78)
    if g.passed:
        print("ACCEPTANCE PASS: 双算法净空/编号完全一致，裁剪样片 oracle 吻合，")
        print("性能合同（5000 试放 < 2s、原生 <= 参照 1/4、内存 <= 140 MiB）全部满足；")
        print("内衬验配：8 万件搭配 4 核 < 1s、原生 >= 逐边 4x、双引擎零误差、")
        print("8 件露底全部逐件拦截退回，装配签最窄搭边可点回去查。")
        print(f"报告已写入 {out}")
        return 0
    print("ACCEPTANCE FAIL:", "; ".join(failures))
    print(f"报告已写入 {out}")
    return 1


if __name__ == "__main__":
    sys.exit(main())
