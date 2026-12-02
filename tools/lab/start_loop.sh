#!/bin/bash
# start_loop.sh - start the recall lab loop (T6j) in its own detached tmux session "recall-lab",
# so it keeps going when every SSH window and the Developer's session are closed.
#   tools/lab/start_loop.sh                the real loop
#   tools/lab/start_loop.sh --dry --rounds 2   the loop's own test (fake drones)
# Watch: tail -f runs/lab_logs/recall_loop.log   (or: tmux attach -t recall-lab; leave with Ctrl-b d)
# Stop:  tmux kill-session -t recall-lab   (the lanes' runner stops at its next check)
set -euo pipefail
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
if tmux has-session -t recall-lab 2>/dev/null; then echo "the recall lab is already running (tmux recall-lab)"; exit 1; fi
tmux new-session -d -s recall-lab "cd '${REPO}' && bash tools/lab/recall_loop.sh $*; echo 'loop finished'; sleep 600"
echo "recall lab started in tmux session 'recall-lab'. Log: ${REPO}/runs/lab_logs/recall_loop.log"
