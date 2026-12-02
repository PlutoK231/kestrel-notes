#!/bin/bash
# t7r2_chain.sh - the T7r2 simulator work, unattended (rounds 3 and 4, 23 Nov). Start it in tmux:
#
#   tmux new -d -s t7r2chain 'tools/batch/t7r2_chain.sh'
#
# Two runners side by side (the lab waits until no fake-autopilot dry run is running):
# 1. The CPU lab round: tools/batch/queue_t7r2_lab.yaml on 3 lanes (D44 legs, LAB_LEGS=simple).
# 2. The two camera missions (queue_t7r2_cam.yaml), one after the other, in the main GPU
#    container. 3 lab lanes + 1 camera mission use about what 4 lanes use (measured 22 Nov:
#    4 lanes = load 24 of 25 cores, the most this node carries near full speed).
# Every run pushes its results to batch/t7r2-lab-r4 or batch/t7r2-cam-r4 as soon as it ends.
# The chain never deletes or powers off the node. Its own log: ~/uavx-batch/t7r2_chain.log.
set -u
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"; cd "$REPO"
LOG="${HOME}/uavx-batch/t7r2_chain.log"; mkdir -p "$(dirname "$LOG")"
say() { echo "$(date '+%F %T %Z') $*" | tee -a "$LOG"; }
export LAB_LEGS=simple

say "chain start, code $(git rev-parse --short HEAD) on $(git rev-parse --abbrev-ref HEAD)"
python3 tools/batch/run_queue.py --queue tools/batch/queue_t7r2_cam.yaml \
    > "${HOME}/uavx-batch/t7r2_cam.log" 2>&1 &
CAM=$!
say "camera missions started (pid ${CAM})"
sleep 90                                   # different second: separate kit run folders
# Fake-autopilot dry runs share the CPU badly with lab lanes (an overloaded CPU delays
# heartbeats, which look like silent drones): the lab starts only when none is running.
while pgrep -f "[m]ission.tools.t7r2_dry_run" >/dev/null; do sleep 60; done
python3 tools/batch/run_queue.py --queue tools/batch/queue_t7r2_lab.yaml --lanes 3 \
    > "${HOME}/uavx-batch/t7r2_lab_parent.log" 2>&1 &
LAB=$!
say "lab round started (parent pid ${LAB})"
wait "$CAM"; say "camera missions runner ended (exit $?)"
wait "$LAB"; say "lab round ended (exit $?)"
say "chain done"
