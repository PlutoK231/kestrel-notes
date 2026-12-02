#!/bin/bash
# check_run.sh - every check on a FINISHED run, after the run only (fair play), in the container.
#
# Usage (host, repo folder):  tools/check_run.sh runs/<our run folder> [uavsim/uavsim_runs/<kit run folder>]
#   The kit folder defaults to the newest uavsim/uavsim_runs/mpstme_skyquest_* folder.
#
# Runs: analysis.verdict (ONE verdict against the organisers' limits A1-A6; T12),
#       analysis.t7r2_check (our logs: separation, geofence, connectivity, battery, speeds, reports),
#       analysis.t7r2_kit_check (the same checks on the kit's true 10 Hz positions),
#       analysis.speed_check (peak speed in the kit's log), analysis.team_log_check (LOGGING.md
#       records), analysis.t6b_score (reports against the kit's ground truth, camera runs).
set -uo pipefail
C="${UAVX_CONTAINER:-meity_uav_challenge}"
RUN="${1:?usage: tools/check_run.sh runs/<run folder> [uavsim/uavsim_runs/<kit folder>]}"
KIT="${2:-$(ls -dt uavsim/uavsim_runs/mpstme_skyquest_*/ 2>/dev/null | head -1)}"
KIT="${KIT%/}"
echo "our run: ${RUN}"; echo "kit run: ${KIT:-none}"
rc=0
for job in ${KIT:+"analysis.verdict ${RUN} ${KIT}"} "analysis.t7r2_check ${RUN}" "analysis.team_log_check ${RUN}" \
           ${KIT:+"analysis.t7r2_kit_check ${RUN} ${KIT}"} ${KIT:+"analysis.speed_check ${KIT} ${RUN}"} \
           ${KIT:+"analysis.t6b_score ${RUN} ${KIT}"}; do
    echo; echo "===== python3 -m ${job}"
    # (ROS 2 sourced: the kit's pose log is a ROS 2 bag, read with rosbag2_py; T12-48)
    docker exec "${C}" bash -c "source /opt/ros/humble/setup.bash && cd /workspace && python3 -m ${job}" | tail -25
    [ "${PIPESTATUS[0]}" -eq 0 ] || rc=1
done
echo; [ "${rc}" -eq 0 ] && echo "ALL CHECKS EXITED 0" || echo "SOME CHECK FAILED (see above)"
exit "${rc}"
