#!/bin/bash
# install_backstop.sh - install the backstop (tools/t9loop/backstop.sh) as a systemd timer that
# runs every 10 minutes (D56 f.2). On a machine without systemd use instead:
#   tmux new-session -d -s t9-backstop "bash tools/t9loop/backstop_loop.sh"
set -euo pipefail
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
cat > /etc/systemd/system/t9-backstop.service <<EOS
[Unit]
Description=T9 loop backstop (D56 f.2): start a headless round when a run ended unread or nothing runs
[Service]
Type=oneshot
Environment=HOME=$HOME
WorkingDirectory=$REPO
ExecStart=/bin/bash $REPO/tools/t9loop/backstop.sh
EOS
cat > /etc/systemd/system/t9-backstop.timer <<EOS
[Unit]
Description=T9 loop backstop every 10 minutes
[Timer]
OnBootSec=5min
OnUnitActiveSec=10min
AccuracySec=30s
[Install]
WantedBy=timers.target
EOS
systemctl daemon-reload
systemctl enable --now t9-backstop.timer
systemctl list-timers t9-backstop.timer --no-pager
