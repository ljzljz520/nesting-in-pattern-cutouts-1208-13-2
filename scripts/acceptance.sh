#!/usr/bin/env bash
#
# RingNest full acceptance pipeline.
#
# Builds the native kernel + reference engine + raster cut oracle + X11 viewer,
# regenerates nothing (the deterministic 30-pattern / 3,000,000-edge corpus is
# produced by `make data` if missing), then runs the three-way verification and
# the performance contract on a single pinned core, then the liner fitting
# verification (内衬验配: 80,000 combos on 4 cores, dual-engine cross-check,
# gallery + recall views), and finally evaluates every gate with
# `python3 -I scripts/evaluate.py`.
#
# Usage: bash scripts/acceptance.sh
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT_DIR"

echo "==> [1/12] building all binaries"
make all

if [[ ! -f data/manifest.json ]]; then
    echo "==> [2/12] generating deterministic corpus (30 patterns / 3,000,000 edges / 5000 trials / 8000 liner holes)"
    make data
else
    echo "==> [2/12] deterministic corpus present (data/manifest.json)"
fi

mkdir -p reports/cut_views reports/views reports/liner_views

echo "==> [3/12] native BVH kernel (pinned to core 0)"
taskset -c 0 ./build/nestnative --data data --out reports/native_results.json

echo "==> [4/12] edge-by-edge reference traversal (pinned to core 0, ~80 s)"
taskset -c 0 ./build/nestref --data data --out reports/ref_results.json

echo "==> [5/12] dual-engine cross-check"
./build/nestcrosscheck \
    --native reports/native_results.json \
    --ref reports/ref_results.json \
    --out reports/crosscheck.json

echo "==> [6/12] independent raster cut oracle (32 px/mm, kerf 0.2 mm)"
./build/nestcut \
    --data data \
    --native reports/native_results.json \
    --out reports/cut_report.json \
    --svg reports/cut_samples.svg \
    --shotdir reports/cut_views \
    --px-per-mm 32

echo "==> [7/12] offscreen viewer views (30 overviews + 13 difficulty zooms)"
./build/nestview --selftest \
    --data data \
    --outdir reports/views \
    --results reports/native_results.json

echo "==> [8/12] liner fitting verification (native BVH, 4 cores, 80,000 combos)"
taskset -c 0-3 ./build/nestliner \
    --data data \
    --out reports/liner_results.json \
    --tags reports/liner_tags.json \
    --engine native \
    --threads 4

echo "==> [9/12] liner edge-by-edge reference (pinned to core 0)"
taskset -c 0 ./build/nestliner \
    --data data \
    --out reports/liner_results_ref.json \
    --engine ref \
    --threads 1

echo "==> [10/12] liner dual-engine cross-check"
./build/nestliner --cross \
    --native reports/liner_results.json \
    --ref reports/liner_results_ref.json \
    --out reports/liner_cross.json

echo "==> [11/12] liner offscreen gallery (catalog + holes + rejects + tag recalls)"
./build/nestview --liner-selftest \
    --data data \
    --outdir reports/liner_views \
    --liner-results reports/liner_results.json \
    --liner-tags reports/liner_tags.json

echo "==> [12/12] liner recall demo (signed tag + intercepted reject)"
REJECT_COMBO=$(python3 -I -c 'import json; print(json.load(open("data/liner_manifest.json"))["defects"][0]["combo"])')
./build/nestliner --data data \
    --results reports/liner_results.json \
    --tags reports/liner_tags.json \
    --detail AT000001 \
    --shot reports/liner_views/recall_tag.png
./build/nestliner --data data \
    --results reports/liner_results.json \
    --detail "$REJECT_COMBO" \
    --shot reports/liner_views/recall_reject.png

echo "==> evaluating acceptance gates"
python3 -I scripts/evaluate.py
