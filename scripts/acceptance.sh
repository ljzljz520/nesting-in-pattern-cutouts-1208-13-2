#!/usr/bin/env bash
#
# RingNest full acceptance pipeline.
#
# Builds the native kernel + reference engine + raster cut oracle + X11 viewer,
# regenerates nothing (the deterministic 30-pattern / 3,000,000-edge corpus is
# produced by `make data` if missing), then runs the three-way verification and
# the performance contract on a single pinned core, and finally evaluates every
# gate with `python3 -I scripts/evaluate.py`.
#
# Usage: bash scripts/acceptance.sh
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT_DIR"

echo "==> [1/7] building all binaries"
make all

if [[ ! -f data/manifest.json ]]; then
    echo "==> [2/7] generating deterministic corpus (30 patterns / 3,000,000 edges / 5000 trials)"
    make data
else
    echo "==> [2/7] deterministic corpus present (data/manifest.json)"
fi

mkdir -p reports/cut_views reports/views

echo "==> [3/7] native BVH kernel (pinned to core 0)"
taskset -c 0 ./build/nestnative --data data --out reports/native_results.json

echo "==> [4/7] edge-by-edge reference traversal (pinned to core 0, ~80 s)"
taskset -c 0 ./build/nestref --data data --out reports/ref_results.json

echo "==> [5/7] dual-engine cross-check"
./build/nestcrosscheck \
    --native reports/native_results.json \
    --ref reports/ref_results.json \
    --out reports/crosscheck.json

echo "==> [6/7] independent raster cut oracle (32 px/mm, kerf 0.2 mm)"
./build/nestcut \
    --data data \
    --native reports/native_results.json \
    --out reports/cut_report.json \
    --svg reports/cut_samples.svg \
    --shotdir reports/cut_views \
    --px-per-mm 32

echo "==> [7/7] offscreen viewer views (30 overviews + 13 difficulty zooms)"
./build/nestview --selftest \
    --data data \
    --outdir reports/views \
    --results reports/native_results.json

echo "==> evaluating acceptance gates"
python3 -I scripts/evaluate.py
