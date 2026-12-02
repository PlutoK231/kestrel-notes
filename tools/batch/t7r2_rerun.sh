#!/bin/bash
# t7r2_rerun.sh - waits until the T7r2 lab round (its parent runner) has ended, then runs
# tools/batch/queue_t7r2_lab_rerun.yaml on one lab lane (D44 legs). Start it in tmux:
#   tmux new -d -s t7r2rerun 'tools/batch/t7r2_rerun.sh'
# Never deletes or powers off the node. Log: ~/uavx-batch/t7r2_chain.log (shared with the chain).
set -u
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"; cd "$REPO"
LOG="${HOME}/uavx-batch/t7r2_chain.log"
say() { echo "$(date '+%F %T %Z') $*" | tee -a "$LOG"; }
export LAB_LEGS=simple
say "rerun waiter: waiting for the lab round to end"
while pgrep -f "[r]un_queue.py --queue tools/batch/queue_t7r2_lab.yaml" >/dev/null; do sleep 60; done
sleep 30
say "rerun starts: kill-relay-middle-d93, code $(git rev-parse --short HEAD)"
python3 tools/batch/run_queue.py --queue tools/batch/queue_t7r2_lab_rerun.yaml --lanes 1 \
    > "${HOME}/uavx-batch/t7r2_rerun_parent.log" 2>&1
say "rerun ended (exit $?)"
