#!/bin/bash
# speed_test.sh - D64 / T9 Review 9 item 1: the 2-drone simulator speed test, start to finish.
# On the host, from the repo:  bash tools/t9loop/speed_test.sh  (log: runs/t9loop/speed_test.log)
#   1. uavsim up mission/scenarios/t9_climb2.yaml (2 camera-off lab drones), wait for both autopilots;
#   2. python3 -m mission.tools.t9_climb_test inside the container (5 m/s commanded climbs);
#   3. tools/sim_down.sh;  4. analysis.speed_check on the kit's own pose log (after the run only).
set -u
cd "$(dirname "$0")/../.."
C=meity_uav_challenge
SC=/workspace/mission/scenarios/t9_climb2.yaml
ROS="source /opt/ros/humble/setup.bash"
say() { echo "$(date -u '+%F %T') UTC $*"; }
say "speed test: uavsim up (2 drones)"
OUT=$(docker exec -e GZ_IP=127.0.0.1 $C bash -c "$ROS && cd /workspace/uavsim && ./bin/uavsim up $SC --seed 1 --team mpstme_skyquest" 2>&1)
echo "$OUT" | tail -5
KIT=$(echo "$OUT" | grep -oE "run log\s+\S+" | awk '{print $3}')
say "kit run log: $KIT"
for i in $(seq 1 60); do n=$(docker exec $C pgrep -c arducopter); [ "${n:-0}" -ge 2 ] && break; sleep 5; done
say "autopilots: $n"; sleep 15
docker exec -e GZ_IP=127.0.0.1 $C bash -c "$ROS && cd /workspace && timeout 1500 python3 -m mission.tools.t9_speed_test --vrate 7.0 --hrate 7.0 --raise-cms 700"
say "speed test exit $?"
bash tools/sim_down.sh $SC
KREL=${KIT#/workspace/}
RUN=$(ls -dt runs/T9_speed_* | head -1)
~/.venvs/uavx/bin/python -m analysis.speed_check "$KREL" "$RUN" > "$RUN/speed_check.txt" 2>&1
say "speed check: $(tail -3 $RUN/speed_check.txt | tr '\n' ' ')"
echo "$KREL" > "$RUN/kit_run.txt"
touch "$RUN/DONE"
say "speed test DONE: $RUN"
