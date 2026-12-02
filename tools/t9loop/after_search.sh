#!/bin/bash
# after_search.sh - general form of after_rev2_la.sh (T9-102): wait until schedule search <search>
# has ended (its DONE file), pick its best complete, independently re-verified schedule
# (pick_plan.py) and start dry batch <batch> on it (10 plain seeds at once, speed 1.0, D57 a),
# then arm the batch's watcher. Several of these may wait at once for the same batch name: the
# first one with a plan takes a lock (mkdir runs/t9_batches/<batch>.claimed) and the others only
# log a line. If the search found no plan it only logs that (the search's own watcher starts a
# round, which decides what next).
#   bash tools/t9loop/after_search.sh <search> <batch> [extra set KEY=VALUE ...]
# The extra set values go into the batch's set: list (run-time values the plan was made with).
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"; cd "$REPO"
SEARCH="$1"; BATCH="$2"; shift 2
S=runs/swap_plans/$SEARCH
LOG=runs/t9loop/loop.log
while [ ! -e "$S/DONE" ]; do sleep 30; done
PLAN=$(python3 tools/t9loop/pick_plan.py "$S")
if [ -z "$PLAN" ]; then
  echo "$(date '+%F %T %Z') after_search: no complete verified schedule in $SEARCH; $BATCH NOT started from it" >> $LOG
  exit 0
fi
if ! mkdir "runs/t9_batches/$BATCH.claimed" 2>/dev/null; then
  echo "$(date '+%F %T %Z') after_search: $SEARCH has a plan ($PLAN) but $BATCH was already started from another search" >> $LOG
  exit 0
fi
Y=tools/t9loop/batches/$BATCH.yaml
{
  echo "name: $BATCH"
  echo "note: 'plan $PLAN (search $SEARCH); D57 plain seeds only; buffer 1.0 m'"
  echo "procs: 10"
  echo "speedup: 1.0"
  echo "max_min: 150"
  echo "set:"
  echo "- swaps.schedule_file=$PLAN"
  for kv in "$@"; do echo "- $kv"; done
  echo "runs:"
  for s in 1 2 3 4 5 6 7 8 9 10; do echo "- label: s$s"; echo "  seed: $s"; done
} > "$Y"
# (the yaml is committed by the next round - no git here, so it never races a round's commits)
tmux new-session -d -s batch-$BATCH "bash -c '$HOME/.venvs/uavx/bin/python tools/t9loop/dry_batch.py $Y > runs/t9_batches/$BATCH.runner.log 2>&1'"
tmux new-session -d -s watch-$BATCH "bash tools/t9loop/watch.sh runs/t9_batches/$BATCH/DONE $BATCH"
echo "$(date '+%F %T %Z') after_search: $BATCH started on $PLAN (search $SEARCH, 10 seeds, speed 1.0), watcher watch-$BATCH" >> $LOG
