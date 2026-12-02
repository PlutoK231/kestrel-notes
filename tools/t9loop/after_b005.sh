#!/bin/bash
# after_b005.sh - T9-84: start two schedule searches as soon as dry batch b005 has ended (never
# alongside a dry batch, T9-82). Both on the T9-79 + T9-80 code at the + 4 m planning margin:
#   rev2_f6   : V +-80 m, every planned flight >= 6 m inside the fence (swaps.track_fence_m=6)
#   rev2_w100b: V +-100 m (D55 step 2)
# Why: b005 runs stopped on the geofence at the V's narrow end (relay 0's beside spare 23 had
# 4.4 m of planned room and overshot its moving point by ~4-5 m). Each search writes its DONE file.
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"; cd "$REPO"
while [ ! -e runs/t9_batches/b005/DONE ]; do sleep 30; done
COMMON="--margin 4 --spares 11 --gaps 45 50 --seeds 0-59 --procs 13 \
 --set swaps.round1_backtracks=8 --set swaps.rescue_window_s=300 \
 --set swaps.relay_side_angles_deg=[0,35,60,90,-35,-60] --set swaps.later_backtracks=20"
bash tools/t9loop/search.sh rev2_f6 $COMMON --set swaps.track_fence_m=6
bash tools/t9loop/search.sh rev2_w100b $COMMON --set geofence.v.edge_half_width_m=100
