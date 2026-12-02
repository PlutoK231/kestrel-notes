#!/bin/bash
# install_xreview.sh - install tools/t9loop/xreview.sh as the systemd timer t9-xreview.timer:
# every hour (T9 Review 7, D62). Without systemd: tmux new-session -d -s t9-xreview
#   "while true; do bash tools/t9loop/xreview.sh; sleep 3600; done"
set -euo pipefail
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
cat > /etc/systemd/system/t9-xreview.service <<EOS
[Unit]
Description=T9 hourly cross-review of the other team (T9 Review 7, D62)
[Service]
Type=oneshot
Environment=HOME=$HOME
WorkingDirectory=$REPO
ExecStart=/bin/bash $REPO/tools/t9loop/xreview.sh
EOS
cat > /etc/systemd/system/t9-xreview.timer <<EOS
[Unit]
Description=T9 cross-review every hour
[Timer]
OnBootSec=15min
OnUnitActiveSec=1h
AccuracySec=1min
[Install]
WantedBy=timers.target
EOS
systemctl daemon-reload
systemctl enable --now t9-xreview.timer
systemctl list-timers t9-xreview.timer --no-pager
