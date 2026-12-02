#!/bin/bash
# watch.sh - THE WATCHER (D56 f): wait until a run or batch has ended (the file it writes at the
# end exists), then start the next headless round. Arm it right after starting any run/queue:
#   tmux new-session -d -s watch-<name> "bash tools/t9loop/watch.sh runs/t9_batches/<name>/DONE <name>"
set -uo pipefail
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"; cd "$REPO"
TARGET="$1"; NAME="${2:-$(basename "$(dirname "$1")")}"
mkdir -p runs/t9loop/watchers
echo "$$ $TARGET $(date '+%F %T %Z')" > "runs/t9loop/watchers/$NAME"
echo "$(date '+%F %T %Z') watcher armed: $NAME waits for $TARGET (pid $$)" >> runs/t9loop/loop.log
while [ ! -e "$TARGET" ]; do sleep 30; done
echo "$(date '+%F %T %Z') watcher fired: $TARGET exists" >> runs/t9loop/loop.log
rm -f "runs/t9loop/watchers/$NAME"
bash tools/t9loop/start_round.sh "watcher: $NAME finished ($TARGET)"
