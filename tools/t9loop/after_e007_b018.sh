#!/bin/bash
# after_e007_b018.sh - start dry batch b018 as soon as e007 is done (the dry-batch sizing rule: no more
# than 16 full-size dry runs at once), and arm its watcher. Waiting is done here, not by Claude (Review 10).
cd "$(dirname "$0")/../.."
until [ -f runs/t9_batches/e007/DONE ]; do sleep 30; done
tmux new -d -s batch-b018 "bash -c '~/.venvs/uavx/bin/python tools/t9loop/dry_batch.py tools/t9loop/batches/b018.yaml > runs/t9_batches/b018.runner.log 2>&1'"
tmux new -d -s watch-b018 "bash tools/t9loop/watch.sh runs/t9_batches/b018/DONE b018"
echo "$(date -u '+%F %T') UTC after_e007_b018: b018 started (12 seeds, current code); watcher armed" >> runs/t9loop/loop.log
