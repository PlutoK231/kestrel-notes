#!/bin/bash
# search.sh - run a schedule search (mission/tools/t9_search.py) in its own tmux session and
# write <out>/DONE when it ends (for the watcher):
#   tools/t9loop/search.sh <name> <t9_search args...>     e.g.  search.sh rev2_m6d --margin 6 --spares 11 ...
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"; cd "$REPO"
NAME="$1"; shift
mkdir -p "runs/swap_plans/$NAME"
tmux new-session -d -s "search-$NAME" "cd '$REPO' && PYTHONPATH=. $HOME/.venvs/uavx/bin/python -m mission.tools.t9_search --out runs/swap_plans/$NAME $* > runs/swap_plans/$NAME.log 2>&1; date > runs/swap_plans/$NAME/DONE"
echo "search $NAME started (tmux search-$NAME); DONE file: runs/swap_plans/$NAME/DONE"
