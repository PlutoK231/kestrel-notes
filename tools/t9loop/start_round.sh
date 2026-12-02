#!/bin/bash
# start_round.sh - start ONE headless Developer round (tools/t9loop/round.sh) in its own tmux
# session, unless a round is already running (one lock file: rounds never overlap, D56 f.5).
#   tools/t9loop/start_round.sh "<why>"
set -uo pipefail
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"; cd "$REPO"
mkdir -p runs/t9loop/rounds
LOCK=runs/t9loop/round.lock
say() { echo "$(date '+%F %T %Z') $*" >> runs/t9loop/loop.log; }
if [ -e runs/t9loop/STOP ]; then say "start_round ($1): STOP file present, not starting"; exit 0; fi
if ! flock -n "$LOCK" true; then say "start_round ($1): a round is already running"; exit 0; fi
S="t9round-$(date +%m%d-%H%M%S)"
tmux new-session -d -s "$S" "bash tools/t9loop/round.sh '$1'"
say "start_round ($1): started tmux session $S"
