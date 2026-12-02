#!/bin/bash
# t7r2_followup.sh - round 4 follow-up runs (23 Nov): waits until lane 3's round-4 runner has
# finished, then runs tools/batch/queue_t7r2_lab_r4b.yaml as a lane child in lane 3's container
# (uavx_lab_3; same as run_queue.py --lanes starts it). Results -> branch batch/t7r2-lab-r4b.
# Never deletes or powers off the node. Log: ~/uavx-batch/t7r2_followup.log.
set -u
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"; cd "$REPO"
LOG="${HOME}/uavx-batch/t7r2_followup.log"
say() { echo "$(date '+%F %T %Z') $*" | tee -a "$LOG"; }
export LAB_LEGS=simple
say "follow-up waiting for lane 3 of t7r2-lab-r4"
while pgrep -f "[t]7r2-lab-r4_lane3.yaml" >/dev/null; do sleep 60; done
say "lane 3 free; starting t7r2-lab-r4b on uavx_lab_3 (code $(git rev-parse --short HEAD))"
python3 tools/batch/run_queue.py --queue tools/batch/queue_t7r2_lab_r4b.yaml --batch t7r2-lab-r4b \
    --container uavx_lab_3 --cpu-only --lane 3 > "${HOME}/uavx-batch/runner_t7r2-lab-r4b_lane3.log" 2>&1
say "follow-up ended (exit $?)"
