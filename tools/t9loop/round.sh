#!/bin/bash
# round.sh - one headless Developer round (claude -p, CLAUDE.md 6b.4) under the round lock.
# The prompt is tools/t9loop/round_prompt.md; the reason this round started is passed in.
set -uo pipefail
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"; cd "$REPO"
export PATH="$HOME/.local/bin:$PATH"
LOG="runs/t9loop/rounds/round_$(date +%m%d-%H%M%S).log"
say() { echo "$(date '+%F %T %Z') $*" >> runs/t9loop/loop.log; }
exec 9>runs/t9loop/round.lock
if ! flock -n 9; then say "round.sh: lock busy, exiting"; exit 0; fi
say "round start ($1), log $LOG"
PROMPT="$(cat tools/t9loop/round_prompt.md)

This round was started because: $1
Current time: $(TZ=Asia/Kolkata date '+%F %H:%M IST')."
case "$1" in *SELFTEST*)       # the loop's own end-to-end test (D56 f.4): a trivial round
    PROMPT="This is the T9 loop self-test (D56 f.4). Run exactly this one shell command: date > runs/t9loop/selftest_ok ; then reply SELFTEST DONE and stop." ;;
esac
# D66 / T9 Review 11 item 1 (owner, 29 Nov 15:53): every headless round runs on Claude Fable 5.2.
# (The owner asked for --dangerously-skip-permissions too; Claude Code refuses that flag for root, and
# this machine runs as root, so the round keeps acceptEdits + the committed allow list in
# .claude/settings.json, which covers everything the loop does and never waits for a prompt.)
tools/t9loop/claude_run.sh 4h "$LOG" "$PROMPT"      # Fable 5.2; Opus when the usage credits are out
rc=$?
say "round end (rc $rc), log $LOG"
# a round that queued nothing new still leaves the backstop to start the next one
