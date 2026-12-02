#!/bin/bash
# start_queue.sh - start the overnight queue (task T6d) in a detached tmux session, so it
# keeps running after you log out, close every SSH window, or the developer's session ends.
#
# Usage (on the NODE, from the repo folder, container already running):
#   tools/batch/start_queue.sh           the real queue (tools/batch/queue.yaml)
#   tools/batch/start_queue.sh --dry     the self-test (fake drones, about 15 minutes)
# Watch it:   tools/batch/status.sh       (or: tmux attach -t uavx-batch ; leave with Ctrl-b d)
# Stop it:    tmux kill-session -t uavx-batch ; then tools/sim_down.sh /workspace/mission/scenarios/t6b_full.yaml
#             (finished runs are already pushed; starting again later skips them)
set -euo pipefail
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
SESSION="uavx-batch"
if tmux has-session -t "${SESSION}" 2>/dev/null; then
    echo "A queue is already running (tmux session '${SESSION}'). See tools/batch/status.sh."
    exit 1
fi
mkdir -p "${HOME}/uavx-batch"
LOG="${HOME}/uavx-batch/runner_$(date +%Y%m%d_%H%M%S).log"
tmux new-session -d -s "${SESSION}" \
    "cd '${REPO}' && python3 tools/batch/run_queue.py $* 2>&1 | tee '${LOG}'; echo; echo 'runner finished'; sleep 600"
echo "Queue started in tmux session '${SESSION}'. Runner log: ${LOG}"
echo "Check it any time with: tools/batch/status.sh"
