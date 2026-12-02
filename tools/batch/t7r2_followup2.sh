#!/bin/bash
# t7r2_followup2.sh - round 4 second follow-up (24 Nov): waits until lane 2's round-4 runner has
# finished, then runs tools/batch/queue_t7r2_lab_r4c.yaml as a lane child in lane 2's container
# (uavx_lab_2; same as run_queue.py --lanes starts it). Results -> branch batch/t7r2-lab-r4c.
# Never deletes or powers off the node. Log: ~/uavx-batch/t7r2_followup2.log.
set -u
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"; cd "$REPO"
LOG="${HOME}/uavx-batch/t7r2_followup2.log"
say() { echo "$(date '+%F %T %Z') $*" | tee -a "$LOG"; }
export LAB_LEGS=simple
say "follow-up waiting for lane 2 of t7r2-lab-r4"
while pgrep -f "[t]7r2-lab-r4_lane2.yaml" >/dev/null; do sleep 60; done
say "lane 2 free; starting t7r2-lab-r4c on uavx_lab_2 (code $(git rev-parse --short HEAD))"
python3 tools/batch/run_queue.py --queue tools/batch/queue_t7r2_lab_r4c.yaml --batch t7r2-lab-r4c \
    --container uavx_lab_2 --cpu-only --lane 2 > "${HOME}/uavx-batch/runner_t7r2-lab-r4c_lane2.log" 2>&1
say "follow-up ended (exit $?)"
