#!/bin/bash
# compress_old_runs.sh - make room on the disk WITHOUT deleting any run (T9-150, 29 Nov 18:05 IST: the
# 243 GB disk was 100 % full with 469 dry-run folders of ~1 GB each; b018 and r005 died on it).
# LOSSLESS: gzip the two biggest text tables (tables.csv, links.csv) of dry-run folders whose files were
# last written more than 3 hours ago (so never a run that is still flying). Every file comes back
# unchanged with `gunzip <file>.gz`; our checks read both forms (mission.logs.open_table).
# New runs are compressed by tools/t9loop/dry_batch.py as they finish, so this is only needed for
# folders made another way (a run started by hand, a stopped batch).
#   bash tools/t9loop/compress_old_runs.sh           (log: runs/t9loop/compress.log)
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"; cd "$REPO/runs" || exit 1
LOG="$REPO/runs/t9loop/compress.log"
echo "start $(date -u)  $(df -h / | tail -1)" >> "$LOG"
list() { find . -maxdepth 2 -path './mpstme_skyquest_T9_dry_*' \( -name tables.csv -o -name links.csv \) -mmin +180 -print0; }
# gzip keeps the original if it cannot finish (for example no space left), so a failure loses nothing.
# (With 0 bytes free even that cannot start: on 29 Nov the first file was compressed into memory,
# /dev/shm, tested with `gzip -t`, and only then swapped in for the original.)
list | xargs -0 -r -n 1 -P 10 gzip 2>> "$LOG"
echo "done $(date -u)  $(df -h / | tail -1)  old tables left uncompressed: $(list | tr -cd '\0' | wc -c)" >> "$LOG"
