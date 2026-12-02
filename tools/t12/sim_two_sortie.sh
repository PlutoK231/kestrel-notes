#!/bin/bash
# sim_two_sortie.sh - one full-size, camera-off real-simulator mission of the 1 km two-sortie entry (T12
# Rev 2 item 4), from an image built at an exact commit, in its own container. Same shape as tools/t12_sim.sh.
#   IMG=uavx-<commit> COMMIT=<commit> bash tools/t12/sim_two_sortie.sh NAME SEED [--set KEY=VALUE ...]
# Results: /root/uavx-local-runs/NAME/{runs,kit,mission.log,checks.txt,commit.txt,DONE}
set -uo pipefail
NAME="${1:?name}"; SEED="${2:?seed}"; shift 2
IMG="${IMG:?IMG}"; C="uavx_two_${NAME}"; OUT="/root/uavx-local-runs/${NAME}"; FUEL="${HOME}/uavx-lab-cache/fuel"
SC=/workspace/mission/scenarios/t12_two_sortie_lab.yaml; N=18; ROS="source /opt/ros/humble/setup.bash && cd /workspace"
say() { echo "$(date -u '+%F %T') UTC $*" | tee -a "${OUT}/t12_sim.log"; }
[ -e "${OUT}" ] && { echo "${OUT} exists"; exit 1; }
mkdir -p "${OUT}/runs" "${OUT}/kit"; echo "${COMMIT:?COMMIT}" > "${OUT}/commit.txt"; docker inspect --format 'image {{.Id}}' "${IMG}" >> "${OUT}/commit.txt"
cp -r "${FUEL}" "${OUT}/fuel"; chown -R 1000:1000 "${OUT}"
docker run -d --name "${C}" -e LIBGL_ALWAYS_SOFTWARE=1 -e GZ_PARTITION="two_${NAME}" -e GZ_IP=127.0.0.1 \
    -v "${OUT}/runs:/workspace/runs" -v "${OUT}/kit:/workspace/uavsim/uavsim_runs" -v "${OUT}/fuel:/home/meitychallenge/.gz/fuel" \
    -w /workspace "${IMG}" sleep infinity >/dev/null || exit 1
say "uavsim up (${N} camera-free drones), seed ${SEED}"
docker exec "${C}" bash -c "${ROS}/uavsim && ./bin/uavsim up ${SC} --seed ${SEED} --team mpstme_skyquest" >> "${OUT}/t12_sim.log" 2>&1
for _ in $(seq 1 180); do k=$(docker exec "${C}" pgrep -c arducopter); [ "${k:-0}" -ge "${N}" ] && break; sleep 5; done
say "${k:-0} of ${N} autopilots; mission starts"
docker exec "${C}" bash -c "${ROS} && python3 -u -m mission.run --no-cameras --set mission.monitor_mode=evaluation --set 'mission.run_tag=\"T12_${NAME}\"' $*" > "${OUT}/mission.log" 2>&1
say "mission exit $?"
docker exec "${C}" bash -c "${ROS}/uavsim && ./bin/uavsim down ${SC}" >> "${OUT}/t12_sim.log" 2>&1
R=$(cd "${OUT}" && ls -dt runs/mpstme_skyquest_* 2>/dev/null | head -1); K="uavsim/uavsim_runs/$(ls -t "${OUT}/kit" | grep -v gz | head -1)"
for job in "t7r2_check ${R}" "t7r2_kit_check ${R} ${K}" "speed_check ${K} ${R}" "team_log_check ${R}"; do
    echo "===== analysis.${job}" >> "${OUT}/checks.txt"; docker exec "${C}" bash -c "${ROS} && python3 -m analysis.${job}" >> "${OUT}/checks.txt" 2>&1; echo "(exit $?)" >> "${OUT}/checks.txt"
done
docker rm -f "${C}" >/dev/null; say "DONE: ${R}"; touch "${OUT}/DONE"
