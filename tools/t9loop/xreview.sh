#!/bin/bash
# xreview.sh - the HOURLY cross-review round (T9 Review 7, D62): a short headless round that reads
# the other team's (T9X, task/T9-codex) report, commits and PR and writes "From the other team" /
# "Findings for the other team" in docs/results/T9.md. Its own lock: it never blocks or waits for
# a main round, and it changes no run or code (tools/t9loop/xreview_prompt.md).
# Installed as the systemd timer t9-xreview.timer (tools/t9loop/install_xreview.sh), every hour.
set -uo pipefail
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"; cd "$REPO"
export PATH="$HOME/.local/bin:$PATH"
mkdir -p runs/t9loop/rounds
say() { echo "$(date '+%F %T %Z') $*" >> runs/t9loop/loop.log; }
exec 8>runs/t9loop/xreview.lock
if ! flock -n 8; then say "xreview: previous cross-review still running, skipped"; exit 0; fi
# T9 Review 10 item 1 (D65): a Claude round only when something is NEW. Plain bash: fetch, compare the
# other team's branch and main with the commit ids seen at the last look (runs/t9loop/xreview_seen.txt).
git fetch -q origin task/T9-codex main 2>/dev/null
NOW_X="$(git rev-parse -q --verify origin/task/T9-codex 2>/dev/null || echo none)"
NOW_M="$(git rev-parse -q --verify origin/main 2>/dev/null || echo none)"
SEEN=runs/t9loop/xreview_seen.txt
if [ -f "$SEEN" ] && [ "$(cat "$SEEN")" = "$NOW_X $NOW_M" ]; then
    say "xreview: nothing new (T9X ${NOW_X:0:7}, main ${NOW_M:0:7}); no round"
    exit 0
fi
LOG="runs/t9loop/rounds/xreview_$(date +%m%d-%H%M%S).log"
say "xreview start (new: T9X ${NOW_X:0:7}, main ${NOW_M:0:7}), log $LOG"
PROMPT="$(cat tools/t9loop/xreview_prompt.md)

Current time: $(TZ=Asia/Kolkata date '+%F %H:%M IST')."
# (D66: Fable 5.2 for every round; see round.sh for why not --dangerously-skip-permissions)
tools/t9loop/claude_run.sh 45m "$LOG" "$PROMPT"      # Fable 5.2; Opus when the usage credits are out
rc=$?
[ $rc -eq 0 ] && echo "$NOW_X $NOW_M" > "$SEEN"      # (a failed round looks again next hour)
say "xreview end (rc $rc)"
