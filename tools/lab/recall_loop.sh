#!/bin/bash
# recall_loop.sh - the automatic recall lab (task T6j, decision D35). Runs on the NODE in its own
# tmux session (tools/lab/start_loop.sh), round after round, with nobody watching:
#   1. tools/lab/make_round.py turns tools/lab/next_round.yaml into a queue file;
#   2. tools/batch/run_queue.py --lanes N runs one recall-lab simulation per lane at once
#      (CPU-only containers, health checks, watchdog, kit-log checks, results pushed to
#      batch/recall-lab);
#   3. a headless Developer session (claude -p, the same allow list as an interactive one,
#      CLAUDE.md 6b) reads every lane's results and the decision log, decides the next change
#      within D35, tests it, commits, logs it and writes the next round (tools/lab/round_prompt.md);
#   4. repeat.
# The loop stops when next_round.yaml says STOP, after max_rounds (tools/lab/lab.yaml), or when
# two rounds in a row crash before take-off (it then writes why into next_round.yaml).
#
# Usage: tools/lab/recall_loop.sh [--dry] [--rounds N]
#   --dry       the loop's own test (T6j 2): fake drones (t6a_dry_run) on the lanes instead of
#               the simulator, and the headless session is told it is a test round
#   --rounds N  stop after N rounds (default: max_rounds; the dry test uses 2)
set -uo pipefail
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"; cd "$REPO"
DRY=0; ROUNDS=""
while [ $# -gt 0 ]; do
    case "$1" in --dry) DRY=1 ;; --rounds) ROUNDS="$2"; shift ;; *) echo "unknown $1"; exit 2 ;; esac
    shift
done
LAB=tools/lab/lab.yaml
val() { python3 -c "import yaml,sys; print(yaml.safe_load(open('$LAB'))['$1'])"; }
LANES=$(val lanes); MAXR=${ROUNDS:-$(val max_rounds)}; BATCH=$(val batch)
[ $DRY -eq 1 ] && BATCH="${BATCH}-drytest"
LOGDIR=runs/lab_logs; mkdir -p "$LOGDIR"; chown 1000:1000 "$LOGDIR" 2>/dev/null
LOOPLOG="$LOGDIR/recall_loop.log"
say() { echo "$(date '+%F %T %Z') $*" | tee -a "$LOOPLOG"; }
crash_streak=0
say "recall loop starting: $LANES lanes, at most $MAXR rounds, batch $BATCH, dry=$DRY"
for i in $(seq 1 "$MAXR"); do
    if grep -q '^STOP' tools/lab/next_round.yaml; then
        say "next_round.yaml says: $(grep '^STOP' tools/lab/next_round.yaml)"; break
    fi
    Q=$(python3 tools/lab/make_round.py) || { say "make_round.py failed: $Q"; break; }
    case "$Q" in STOP*) say "$Q"; break ;; esac
    RND=$(python3 -c "import yaml; print(yaml.safe_load(open('tools/lab/next_round.yaml'))['round'])")
    if [ $DRY -eq 1 ]; then            # the loop test: fake drones, a few minutes each
        python3 - "$Q" <<'PY'
import sys, yaml
q = yaml.safe_load(open(sys.argv[1]))
for r in q["runs"]:
    r["dry"], r["expected_min"], r["max_min"] = True, 8, 20
yaml.safe_dump(q, open(sys.argv[1], "w"), sort_keys=False)
PY
    fi
    say "round $RND ($i of $MAXR): running $(grep -c 'label:' "$Q") lane(s) from $Q"
    python3 tools/batch/run_queue.py --lanes "$LANES" --queue "$Q" --batch "$BATCH" > "$LOGDIR/round_${RND}_runner.log" 2>&1
    # crashed before take-off = no lane got as far as a run folder with a summary
    ok_runs=$(python3 - "$BATCH" "$RND" <<'PY'
import glob, json, os, sys
batch, rnd = sys.argv[1], int(sys.argv[2])
n = 0
for f in glob.glob(os.path.expanduser(f"~/uavx-batch/{batch}/runs/batch_{batch}/r{rnd:02d}_l*/summary.json")):
    n += 1
print(n)
PY
)
    if [ "$ok_runs" -eq 0 ]; then crash_streak=$((crash_streak + 1)); else crash_streak=0; fi
    say "round $RND finished: $ok_runs lane(s) with results; crash streak $crash_streak"
    if [ $crash_streak -ge 2 ]; then
        echo "STOP: stuck - two rounds in a row crashed before take-off (see $LOGDIR/round_${RND}_runner.log)" > tools/lab/next_round.yaml
        say "two rounds crashed before take-off: STOP written"; break
    fi
    say "round $RND: headless Developer session"
    PROMPT=$(cat tools/lab/round_prompt.md)
    [ $DRY -eq 1 ] && PROMPT="THIS IS THE LOOP'S DRY TEST (fake drones, batch $BATCH). Do NOT change mission code. Only: read the results, append a short 'loop dry test, round $RND' entry to docs/results/T6j.md, write next_round.yaml for round $((RND + 1)) (same lanes, new seeds), commit and push. $PROMPT"
    timeout 3h claude -p "$PROMPT" --permission-mode auto < /dev/null > "$LOGDIR/round_${RND}_claude.log" 2>&1
    say "round $RND: headless session ended (exit $?); next_round.yaml: $(head -c 200 tools/lab/next_round.yaml | tr '\n' ' ')"
    NEXT=$(python3 -c "import yaml; d=yaml.safe_load(open('tools/lab/next_round.yaml')); print(d.get('round') if isinstance(d, dict) else 'x')" 2>/dev/null)
    if [ "$NEXT" = "$RND" ]; then
        say "the session did not write a new round (still round $RND): STOP"
        echo "STOP: stuck - the round $RND session did not write the next round (see $LOGDIR/round_${RND}_claude.log)" > tools/lab/next_round.yaml
        git add tools/lab/next_round.yaml && git commit -qm "T6j lab: loop stopped (no next round)" && git push -q origin HEAD
        break
    fi
done
say "recall loop ended"
