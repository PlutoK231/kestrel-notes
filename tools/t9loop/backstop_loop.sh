#!/bin/bash
# backstop_loop.sh - the backstop as a tmux loop (for a machine without systemd): every 10 min.
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"; cd "$REPO"
while true; do bash tools/t9loop/backstop.sh; sleep 600; done
