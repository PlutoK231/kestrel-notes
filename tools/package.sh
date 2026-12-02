#!/bin/bash
# package.sh - T12 Review 5 item 4 (Dev 2): the submission package, following the organisers' Q4 list
# (source, scripts, models, communication model, config and parameter files, logs). See docs/PACKAGE.md.
#
#   tools/package.sh [RUN_FOLDER ...] [KIT_LOG.tar.gz ...]
#
# Makes, in dist/:
#   1. mpstme_skyquest_src_<commit>.tar.gz   - the repo at HEAD (git archive: our code, the kit with
#      our two registry models, scenarios, config, test/params.yaml, docs) - no run outputs;
#   2. mpstme_skyquest_logs_<commit>.tar.gz  - for each RUN_FOLDER given (our runs/<...>/ folders):
#      summary.json, t7r2_check.json, events, telemetry, radio links and packets, detections and
#      reported sites, team_log/, plan, manifest; and each kit log given (uavsim/uavsim_runs/<team>_<time>.tar.gz);
#   3. the Docker image mpstme-skyquest-uavx:<commit> (Dockerfile: the organisers' image + our code
#      + the kit's built plugins), and dist/mpstme_skyquest_image_<commit>.txt with its id and size.
# Needs a clean working tree (the archive is what git has). Writes nothing outside dist/.
set -euo pipefail
cd "$(dirname "$0")/.."
[ -z "$(git status --porcelain -- mission tools analysis test uavsim Dockerfile README.md)" ] \
    || { echo "package: commit your changes first (the archive is HEAD)"; exit 1; }
C=$(git rev-parse --short HEAD)
mkdir -p dist
git archive --format=tar.gz --prefix=mpstme_skyquest/ -o "dist/mpstme_skyquest_src_${C}.tar.gz" HEAD
echo "source: dist/mpstme_skyquest_src_${C}.tar.gz ($(du -h dist/mpstme_skyquest_src_${C}.tar.gz | cut -f1))"
if [ $# -gt 0 ]; then
    L=(); for r in "$@"; do
        r=${r%/}
        if [ -f "$r" ]; then L+=("$r"); continue; fi          # a kit log (.tar.gz)
        for f in summary.json t7r2_check.json events.jsonl telemetry.csv connectivity.csv links.csv \
                 packets.csv.gz detections.csv sightings.csv pois.csv clock.csv timeline_plan.txt plan.json \
                 manifest.json team_log reports; do
            [ -e "$r/$f" ] && L+=("$r/$f")
        done
    done
    tar czf "dist/mpstme_skyquest_logs_${C}.tar.gz" "${L[@]}"
    echo "logs: dist/mpstme_skyquest_logs_${C}.tar.gz (${#L[@]} items)"
fi
docker build -q -t "mpstme-skyquest-uavx:${C}" . > /dev/null
docker image inspect "mpstme-skyquest-uavx:${C}" --format "{{.Id}} {{.Size}}" > "dist/mpstme_skyquest_image_${C}.txt"
echo "image: mpstme-skyquest-uavx:${C} ($(cut -d' ' -f2 dist/mpstme_skyquest_image_${C}.txt) bytes)"
