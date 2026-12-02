#!/bin/bash
# sim_queue.sh - T9 Review 3: run a SIMULATOR queue (tools/batch/run_queue.py, camera-off T9
# runs, --cpu-only checks) in tmux session sim-<batch>; when it ends, write
# runs/t9loop/sitl/<batch>/DONE so the watcher / backstop start the next round.
#   bash tools/t9loop/sim_queue.sh tools/batch/queue_t9_shakedown.yaml t9-shakedown-1
# then AT ONCE: tmux new-session -d -s watch-<batch> "bash tools/t9loop/watch.sh runs/t9loop/sitl/<batch>/DONE <batch>"
set -uo pipefail
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"; cd "$REPO"
Q="$1"; B="$2"
D="runs/t9loop/sitl/$B"; mkdir -p "$D"
echo "$Q" > "$D/queue.txt"
tmux new-session -d -s "sim-$B" "bash -c 'cd $REPO && python3 tools/batch/run_queue.py --queue $Q --cpu-only > $D/runner.log 2>&1; date > $D/DONE'"
echo "$(date '+%F %T %Z') sim queue $B started (tmux sim-$B, queue $Q)" >> runs/t9loop/loop.log
