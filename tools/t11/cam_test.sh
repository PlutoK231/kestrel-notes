#!/bin/bash
# cam_test.sh - T11 part A item 1: one camera test flight, start to finish, in its own GPU container.
# On the host, from the repo:
#   bash tools/t11/cam_test.sh K TYPE SEED STEP [args for mission.tools.t11_cam_test ...]
#     K     container number (uavx_cam_K; several can run side by side)
#     TYPE  vehicle type: ardupilot_iris_gimbal (shipped) | iris_gimbal_4k | iris_gimbal_1440p | iris_gimbal_1080p
#     SEED  the world's seed (where the markers are)
#     STEP  survey | passes
#   1. the container (tools/lab/cam_container.sh);  2. the scenario from the kit's own
#   (tools/t11/make_scenario.py);  3. uavsim up, wait for the autopilot;  4. the test;
#   5. tools/sim_down.sh;  6. analysis.t11_cam_score on the run (after the run: ground truth allowed).
set -u
cd "$(dirname "$0")/../.."
K=$1; TYPE=$2; SEED=$3; STEP=$4; shift 4
C=uavx_cam_$K
NAME=t11_cam_$K
ROS="source /opt/ros/humble/setup.bash"
say() { echo "$(date -u '+%F %T') UTC $*"; }
python3 tools/t11/make_cam_variants.py >/dev/null || exit 1
bash tools/lab/cam_container.sh $K || exit 1
python3 tools/t11/make_scenario.py $NAME $TYPE 1 || exit 1
SC=/workspace/mission/scenarios/$NAME.yaml
say "uavsim up ($TYPE, seed $SEED) in $C"
OUT=$(docker exec $C bash -c "$ROS && cd /workspace/uavsim && ./bin/uavsim up $SC --seed $SEED --team mpstme_skyquest" 2>&1)
echo "$OUT" | tail -6
KIT=$(echo "$OUT" | grep -oE "run log\s+\S+" | awk '{print $3}')
say "kit run log: $KIT"
for i in $(seq 1 60); do n=$(docker exec $C pgrep -c arducopter); [ "${n:-0}" -ge 1 ] && break; sleep 5; done
say "autopilots: ${n:-0}"; sleep 20
docker exec $C bash -c "nvidia-smi --query-gpu=name --format=csv,noheader; grep -m1 -i 'renderer\|OpenGL' ~/.gz/rendering/ogre2.log 2>/dev/null | head -2"
docker exec $C bash -c "$ROS && cd /workspace && python3 -m mission.tools.t11_cam_test $STEP $*"
say "test exit $?"
UAVX_CONTAINER=$C bash tools/sim_down.sh $SC | tail -2
RUN=$(ls -dt runs/T11_cam_${STEP}_* | head -1)
echo "${KIT#/workspace/}" > "$RUN/kit_run.txt"
say "DONE: $RUN"
