#!/bin/bash
# dry8.sh - T12 part B (Dev 2): the 8-seed two-sortie dry batch (fake autopilot, full size, 1 km
# world, no cameras) on the current commit, all seeds in parallel, then the summary table.
#   bash tools/t12/dry8.sh [TAG_SUFFIX] [--set KEY=VALUE ...]
# Runs land in runs/ (about 100 MB each; commit only summary.json, t7r2_check.json and
# timeline_plan.txt of the runs a report quotes). The table goes to runs/t12/<tag>.md.
# SPEEDUP=2 (default 4): half the CPU per sim second; use it beside a real simulator (T12-40: starved runs).
cd "$(dirname "$0")/../.."
PY=${PY:-$HOME/.venvs/uavx/bin/python}
C=$(git rev-parse --short HEAD)
SUF=${1:-}; shift || true
TAG="T12two_${C}${SUF}"
mkdir -p runs/t12 /tmp/t12_logs
for s in 1 2 3 4 5 6 7 8; do
  $PY -m mission.tools.t7r2_dry_run --seed $s --speedup ${SPEEDUP:-4} --no-panel \
      --set mission.refuse_bad_plan=false "$@" --tag _$TAG > /tmp/t12_logs/${TAG}_s$s.log 2>&1 &
done
wait
$PY analysis/t11_sum_two_sortie.py runs $TAG | tee runs/t12/$TAG.md
echo "TAG $TAG"
