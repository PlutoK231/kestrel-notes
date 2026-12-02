#!/bin/bash
# status.sh - how is the overnight queue doing? (task T6d) Safe to run any time, over SSH.
# Prints: is the runner alive, the current run and how long it has been going, and the
# SUMMARY.md written so far.
STATUS="${HOME}/uavx-batch/status.json"
if tmux has-session -t uavx-batch 2>/dev/null; then echo "Runner: RUNNING (tmux session uavx-batch)"; else echo "Runner: not running"; fi
if [ ! -f "${STATUS}" ]; then echo "No queue has run on this node yet."; exit 0; fi
python3 - "${STATUS}" <<'PY'
import json, os, sys, time
s = json.load(open(sys.argv[1]))
now = time.time()
print(f"Batch: {s.get('batch')}   phase: {s.get('phase')}   (status written {int(now - s['updated'])} s ago)")
if s.get("label"):
    el = (now - s["run_started"]) / 60
    print(f"Current run: {s['label']}, running {el:.0f} min (expected about {s.get('expected_min')}, "
          f"watchdog stops it at {s.get('max_min')})")
summary = os.path.expanduser(f"~/uavx-batch/{s.get('batch')}/runs/batch_{s.get('batch')}/SUMMARY.md")
if os.path.exists(summary):
    print()
    print(open(summary).read())
PY
