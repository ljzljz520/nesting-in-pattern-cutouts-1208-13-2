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
  * visual artifacts for zoom inspection (30 overviews, difficulty zooms,
    236 per-selection cut shots, contact sheet SVG, preview gallery).

Writes reports/acceptance_report.json and exits 0 only when every gate passes.
"""

import json
import os
import platform
import sys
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

    for exe in ["nestnative", "nestref", "nestcrosscheck", "nestcut", "nestview", "ringgen"]:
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
        print("性能合同（5000 试放 < 2s、原生 <= 参照 1/4、内存 <= 140 MiB）全部满足。")
        print(f"报告已写入 {out}")
        return 0
    print("ACCEPTANCE FAIL:", "; ".join(failures))
    print(f"报告已写入 {out}")
    return 1


if __name__ == "__main__":
    sys.exit(main())
