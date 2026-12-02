#!/bin/bash
# measure_lanes.sh - how many recall-lab lanes this node can run at once (T6j 1b.3).
#
# Usage: tools/lab/measure_lanes.sh N [MINUTES]
#   Brings up lanes 1..N (lane containers uavx_lab_K; a lane that already flies a mission is
#   left alone and counted), starts the 12-drone lab scenario and a recall-lab mission in each
#   new lane, waits MINUTES (default 10), then records for every lane its latest real-time factor
#   (the mission's own loop_rate events), and the node's CPU load and free memory. Appends one
#   line per step to runs/lab_logs/lanes.csv and brings the NEW lanes down again.
# Runs/hour estimate = lanes x mean RTF x 3600 / SIM_S_PER_RUN (a lab run is about 850 sim s).
set -uo pipefail
N="${1:?lanes}"; MIN="${2:-10}"
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"; cd "$REPO"
# T7r2 (22 Nov): LAB=t7r2 measures the T7r2 lab (14 drones, two sorties, ~2450 sim s a run);
# the lanes then use D44's simplified legs (LAB_LEGS=simple, set below).
LAB="${LAB:-t6j}"
if [ "$LAB" = t7r2 ]; then
    SC=/workspace/mission/scenarios/t7r2_lab.yaml; SIM_S_PER_RUN=2450; TAG=T7r2_measure
    MISSION="python3 -m mission.run --no-cameras"; export LAB_LEGS="${LAB_LEGS:-simple}"
else
    SC=/workspace/mission/scenarios/recall_lab.yaml; SIM_S_PER_RUN=850; TAG=T6j_measure
    MISSION="python3 -m mission.run --profile recall_lab --no-cameras"
fi
mkdir -p runs/lab_logs; chown 1000:1000 runs/lab_logs
started=()
for k in $(seq 1 "$N"); do
    if docker exec "uavx_lab_${k}" pgrep -f "mission.run" >/dev/null 2>&1; then continue; fi
    tools/lab/lane_container.sh "$k" >/dev/null || { echo "lane $k: container failed"; continue; }
    started+=("$k")
    ( docker exec "uavx_lab_${k}" bash -c "source /opt/ros/humble/setup.bash && cd /workspace/uavsim && \
        ./bin/uavsim up $SC --seed $((40 + k)) --team mpstme_skyquest_lab${k} > /tmp/up.log 2>&1 && cd /workspace && \
        exec $MISSION --set mission.run_tag=${TAG}_l${k} \
        > runs/lab_logs/measure_lane${k}.log 2>&1" & )
    sleep 2
done
echo "started lanes: ${started[*]:-none}; waiting ${MIN} min"
sleep $((MIN * 60))
rtfs=()
for k in $(seq 1 "$N"); do
    f=$(ls -t runs/mpstme_skyquest*_${TAG}_l${k}_*/events.jsonl 2>/dev/null | head -1)
    r=$([ -n "$f" ] && grep '"loop_rate"' "$f" | tail -1 | grep -oE '"rtf": [0-9.]+' | cut -d' ' -f2)
    rtfs+=("${r:-0}")
done
load=$(cut -d' ' -f1 /proc/loadavg); memfree=$(free -g | awk '/Mem:/{print $7}'); memtot=$(free -g | awk '/Mem:/{print $2}')
mean=$(printf '%s\n' "${rtfs[@]}" | awk '{s+=$1; if($1<m||NR==1)m=$1} END{printf "%.3f %.3f", s/NR, m}')
perh=$(echo "$N ${mean%% *}" | awk -v s=$SIM_S_PER_RUN '{printf "%.1f", $1*$2*3600/s}')
[ -f runs/lab_logs/lanes.csv ] || echo "time,lanes,mean_rtf,min_rtf,load1,mem_avail_gb,mem_total_gb,runs_per_hour,rtfs" > runs/lab_logs/lanes.csv
echo "$(date +%H:%M),$LAB:$N,${mean// /,},$load,$memfree,$memtot,$perh,${rtfs[*]}" | tee -a runs/lab_logs/lanes.csv
for k in "${started[@]}"; do
    docker exec "uavx_lab_${k}" bash -c "pkill -INT -f '[p]ython3 -m mission.run'; sleep 5" >/dev/null 2>&1
    UAVX_CONTAINER="uavx_lab_${k}" bash tools/sim_down.sh "$SC" >/dev/null 2>&1
done
echo "brought down lanes: ${started[*]:-none}"
