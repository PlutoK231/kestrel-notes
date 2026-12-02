#!/bin/bash
# design_scan.sh - D66 design aid: for one design file, scan several positions one after the other and
# print, per position, the handover times that would fit after the design's rows (t9_design.py --scan).
#   bash tools/t9loop/design_scan.sh runs/swap_plans/design/d14.yaml 420 990 3 R0 R1 R2 R3
#   bash tools/t9loop/design_scan.sh runs/swap_plans/design/d15.yaml 780 990 3 upto=11 R0 R2   (after the first 11 rows only)
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"; cd "$REPO"
design="$1"; lo="$2"; hi="$3"; step="$4"; shift 4
upto=""
for p in "$@"; do
    case "$p" in upto=*) upto="${p#upto=}"; continue;; esac
    PYTHONPATH=. "$HOME/.venvs/uavx/bin/python" mission/tools/t9_design.py "$design" --scan "$p" "$lo" "$hi" "$step" \
        ${upto:+--upto "$upto"} 2>&1 | grep -A1 "^scan" | cut -c1-700
done
