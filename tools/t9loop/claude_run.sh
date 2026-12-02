#!/bin/bash
# claude_run.sh - run one headless Claude round:  claude_run.sh <timeout> <log file> <prompt>
# Owner, 29 Nov 19:25 IST: every round runs on Claude Fable 5.2 (D66); when the usage credits run out,
# switch to Opus and continue. So: try Fable; if it stops at once with the usage / credit message,
# run the same round on Opus. (A failed start takes seconds, so trying Fable first each time costs
# nothing and the loop is back on Fable by itself as soon as credits return.)
# Why not --dangerously-skip-permissions: Claude Code refuses that flag for root, and this machine
# runs as root; acceptEdits + the committed allow list (.claude/settings.json) never waits for a prompt.
T="$1"; LOG="$2"; PROMPT="$3"
say() { echo "$(date '+%F %T %Z') $*" >> runs/t9loop/loop.log; }
run() { timeout "$T" claude -p "$PROMPT" --model "$1" --permission-mode acceptEdits --output-format text > "$LOG" 2>&1; }
run fable; rc=$?
if [ $rc -ne 0 ] && [ "$(wc -c < "$LOG")" -lt 2000 ] && \
   grep -qiE "out of usage credits|hit your .*limit|usage limit|credit balance" "$LOG"; then
    cp "$LOG" "${LOG%.log}.fable_refused.log"
    say "claude_run: Fable refused ($(grep -iE 'limit|credit' "$LOG" | head -1 | cut -c1-90)); same round on Opus"
    run opus; rc=$?
fi
exit $rc
