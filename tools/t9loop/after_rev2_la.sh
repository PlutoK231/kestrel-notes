#!/bin/bash
# after_rev2_la.sh - T9-99 follow-up: as soon as the schedule search rev2_la (plans made with the
# lane-ahead rule) has ended, pick its best complete, independently re-verified schedule and start
# dry batch b010 on it (10 plain seeds at once - b009 had 2 INVALID runs at 12 next to the
# simulator - speed 1.0, D57 a), then arm b010's watcher. Never alongside the search (T9-82).
# If the search found no complete schedule it only writes that to the loop log (the round that the
# search's own watcher starts handles it).
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"; cd "$REPO"
S=runs/swap_plans/rev2_la
while [ ! -e "$S/DONE" ]; do sleep 30; done
# best = ok and verify True; largest rebuilt separation, then smallest pad use (pick_plan.py)
PLAN=$(python3 tools/t9loop/pick_plan.py "$S")
if [ -z "$PLAN" ]; then
  echo "$(date '+%F %T %Z') after_rev2_la: no complete verified schedule in rev2_la; b010 NOT started" >> runs/t9loop/loop.log
  exit 0
fi
Y=tools/t9loop/batches/b010.yaml
{
  echo "name: b010"
  echo "note: 'T9-99 lane-ahead plan $PLAN (rev2_la); D57 plain seeds only; buffer 1.0 m'"
  echo "procs: 10"
  echo "speedup: 1.0"
  echo "max_min: 150"
  echo "set:"
  echo "- swaps.schedule_file=$PLAN"
  echo "- geofence.v.edge_half_width_m=100"
  echo "- swaps.relay_side_angles_deg=[0,35,60,90,-35,-60]"
  echo "runs:"
  for s in 1 2 3 4 5 6 7 8 9 10; do echo "- label: s$s"; echo "  seed: $s"; done
} > "$Y"
# (the yaml is committed by the next round - no git here, so it never races a round's commits)
tmux new-session -d -s batch-b010 "bash -c '$HOME/.venvs/uavx/bin/python tools/t9loop/dry_batch.py $Y > runs/t9_batches/b010.runner.log 2>&1'"
tmux new-session -d -s watch-b010 "bash tools/t9loop/watch.sh runs/t9_batches/b010/DONE b010"
echo "$(date '+%F %T %Z') after_rev2_la: b010 started on $PLAN (10 seeds, speed 1.0), watcher watch-b010" >> runs/t9loop/loop.log
