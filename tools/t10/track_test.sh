#!/bin/bash
# track_test.sh - T10 Review 2 item 3c: the real autopilot following conductor TRACKs, start to finish.
# On the host, from the repo:  bash tools/t10/track_test.sh [extra args for the tool]
#   1. its own CPU-only container for THIS checkout (tools/lab/lane_container.sh, lane 10);
#   2. uavsim up mission/scenarios/t10_track4.yaml (4 camera-off lab drones), wait for the autopilots;
#   3. python3 -m mission.tools.t10_track_test inside the container;
#   4. tools/sim_down.sh;  5. analysis.speed_check on the kit's own pose log (after the run only).
set -u
cd "$(dirname "$0")/../.."
K=10
C=uavx_lab_$K
SC=/workspace/mission/scenarios/t10_track4.yaml
ROS="source /opt/ros/humble/setup.bash"
say() { echo "$(date -u '+%F %T') UTC $*"; }
bash tools/lab/lane_container.sh $K || exit 1
say "track test: uavsim up (4 drones)"
OUT=$(docker exec $C bash -c "$ROS && cd /workspace/uavsim && ./bin/uavsim up $SC --seed 1 --team mpstme_skyquest" 2>&1)
echo "$OUT" | tail -5
KIT=$(echo "$OUT" | grep -oE "run log\s+\S+" | awk '{print $3}')
say "kit run log: $KIT"
for i in $(seq 1 60); do n=$(docker exec $C pgrep -c arducopter); [ "${n:-0}" -ge 4 ] && break; sleep 5; done
say "autopilots: $n"; sleep 20
docker exec $C bash -c "$ROS && cd /workspace && timeout 3000 python3 -m mission.tools.t10_track_test $*"
say "track test exit $?"
UAVX_CONTAINER=$C bash tools/sim_down.sh $SC
KREL=${KIT#/workspace/}
RUN=$(ls -dt runs/T10_track_* | head -1)
~/.venvs/uavx/bin/python -m analysis.speed_check "$KREL" "$RUN" > "$RUN/speed_check.txt" 2>&1
say "speed check: $(tail -3 $RUN/speed_check.txt | tr '\n' ' ')"
echo "$KREL" > "$RUN/kit_run.txt"
touch "$RUN/DONE"
say "track test DONE: $RUN"
