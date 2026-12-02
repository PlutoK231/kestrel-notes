#!/bin/bash
# backstop.sh - the watcher's BACKSTOP (D56 f.2), run every 10 minutes (systemd timer
# t9-backstop.timer, or tools/t9loop/backstop_loop.sh in tmux). It:
#   1. restarts a dry-run batch whose runner died with work left (no DONE, its pid gone);
#   2. starts a round when a batch / queue has finished and no round has read it yet (no READ);
#   3. starts a round when nothing at all is running (no round, batch, search or simulator
#      queue), so work never stops until runs/t9loop/STOP exists (T9 FULL PASS / owner).
set -uo pipefail
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"; cd "$REPO"
export PATH="$HOME/.local/bin:$PATH"
mkdir -p runs/t9loop
say() { echo "$(date '+%F %T %Z') backstop: $*" >> runs/t9loop/loop.log; }
[ -e runs/t9loop/STOP ] && { say "STOP present: nothing to do"; exit 0; }
round_running=0; flock -n runs/t9loop/round.lock true || round_running=1
busy=0
for d in runs/t9_batches/*/; do
    [ -d "$d" ] || continue
    n=$(basename "$d")
    # A batch stopped on purpose (a STOPPED file) is never restarted: on 1 Dec, after the machine
    # was restarted, b031 / b031x (stopped for b032) came back and 20 runs flew at once (the limit is 16).
    if [ -e "$d/RUNNING" ] && [ ! -e "$d/DONE" ] && [ ! -e "$d/STOPPED" ]; then
        pid=$(cut -d' ' -f1 "$d/RUNNING")
        if kill -0 "$pid" 2>/dev/null; then busy=1
        elif [ -e "tools/t9loop/batches/$n.yaml" ]; then
            say "batch $n runner (pid $pid) died with work left: restarting it"
            rm -f "$d/RUNNING"
            tmux new-session -d -s "batch-$n-$(date +%H%M)" "bash -c '$HOME/.venvs/uavx/bin/python tools/t9loop/dry_batch.py tools/t9loop/batches/$n.yaml >> runs/t9_batches/$n/runner.log 2>&1'"
            busy=1
        fi
    fi
done
pgrep -f "mission.tools.t9_search|run_queue.py|mission.tools.t9_dry_run" >/dev/null && busy=1
unread=""
for f in runs/t9_batches/*/DONE runs/swap_plans/*/DONE runs/t9loop/sitl/*/DONE; do
    [ -e "$f" ] || continue
    d=$(dirname "$f"); [ -e "$d/READ" ] || unread="$unread $(basename "$d")"
done
if [ $round_running -eq 1 ]; then say "a round is running (busy=$busy, unread:${unread:- none})"; exit 0; fi
if [ -n "$unread" ]; then
    say "finished but unread:$unread -> starting a round"
    bash tools/t9loop/start_round.sh "backstop: finished but not read yet:$unread"
elif [ $busy -eq 0 ]; then
    say "nothing running -> starting a round"
    bash tools/t9loop/start_round.sh "backstop: nothing was running (no round, batch, search or queue)"
else
    say "ok: work running, no round needed"
fi
