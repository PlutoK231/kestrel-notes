#!/bin/bash
# sim_down.sh - stop a simulation run properly, including what the kit leaves behind.
#
# Usage (on the host, from the repo folder):  tools/sim_down.sh [SCENARIO]
#   SCENARIO: path INSIDE the container, default /workspace/mission/scenarios/t4_survey.yaml
#
# 1. 'uavsim down SCENARIO' closes and packs the organisers' run log.
# 2. With the 'subprocess' supervisor the kit leaves the ROS 2 image bridge
#    (parameter_bridge) and the autopilot launch scripts (sim_vehicle.py) running
#    (found in T4). A leftover bridge republishes the NEXT run's camera images, so
#    frames arrive twice. It also leaves the marker-site spawner (uavsim.roi_spawner)
#    running (found in T4b), which could keep adding the old run's sites to the next
#    run's world. This script stops these, plus the pose recorder (uavsim.poselog) if
#    it is still there. They are stopped only AFTER 'uavsim down' has closed and
#    packed the run log, so the organisers' log is not affected.
# 3. Prints any simulator process still running (there should be none).
set -u
CONTAINER="${UAVX_CONTAINER:-meity_uav_challenge}"   # T6j: a lab lane passes its own container
SCENARIO="${1:-/workspace/mission/scenarios/t4_survey.yaml}"

# GZ_IP (T6b): on a machine with two network cards Gazebo's processes only find each other
# when they all use the same address, e.g. GZ_IP=127.0.0.1. If it is set here, pass it on.
GZ_ENV=()
if [ -n "${GZ_IP:-}" ]; then GZ_ENV=(-e "GZ_IP=${GZ_IP}"); fi
docker exec "${GZ_ENV[@]}" "${CONTAINER}" bash -c "source /opt/ros/humble/setup.bash && cd /workspace/uavsim && ./bin/uavsim down ${SCENARIO}"

# The [p] / [s] trick stops pkill from matching this command line itself.
docker exec "${CONTAINER}" bash -c 'pkill -f "[p]arameter_bridge"; pkill -f "[s]im_vehicle.py"; pkill -f "[u]avsim.roi_spawner"; pkill -f "[u]avsim.poselog"; sleep 2'

echo "Simulator processes still running (should be none):"
docker exec "${CONTAINER}" bash -c 'ps -eo pid,etime,cmd | grep -E "[p]arameter_bridge|[s]im_vehicle|[a]rducopter|[g]z sim|[u]avsim\." || echo "  none"'
