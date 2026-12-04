#!/bin/bash
# sim_inflight.sh - one real-simulator mission of the 1 km IN-FLIGHT entry (T12 Review 5b, Dev 1), from an
# image built at an exact commit, in its own container. Same shape as tools/t12/sim_two_sortie.sh.
#   IMG=uavx-<commit> COMMIT=<commit> bash tools/t12/sim_inflight.sh NAME SEED cam|nocam [--set KEY=VALUE ...]
#     cam    the packaged camera run: 20 drones with the 4K camera, 10 camera-free relays, GPU rendering
#     nocam  a flying check only: 30 camera-free drones, no rendering (conductor.camera_by_type=false)
# The mission is the config entry inflight_1km (mission.yaml `entries`): 30 drones, pads30_inflight3,
# the conductor launches, swaps and recalls.
# Results: /root/uavx-local-runs/NAME/{runs,kit,mission.log,checks.txt,commit.txt,DONE}
set -uo pipefail
NAME="${1:?name}"; SEED="${2:?seed}"; KIND="${3:?cam|nocam}"; shift 3
IMG="${IMG:?IMG}"; C="uavx_inf_${NAME}"; OUT="/root/uavx-local-runs/${NAME}"; FUEL="${HOME}/uavx-lab-cache/fuel"
N=30; ROS="source /opt/ros/humble/setup.bash && cd /workspace"
say() { echo "$(date -u '+%F %T') UTC $*" | tee -a "${OUT}/sim.log"; }
[ -e "${OUT}" ] && { echo "${OUT} exists"; exit 1; }
mkdir -p "${OUT}/runs" "${OUT}/kit"; echo "${COMMIT:?COMMIT}" > "${OUT}/commit.txt"; docker inspect --format 'image {{.Id}}' "${IMG}" >> "${OUT}/commit.txt"
# The whole ~/.gz is mounted, owned by the container's user: with only ~/.gz/fuel mounted Docker makes ~/.gz
# as root, Gazebo cannot write ~/.gz/rendering/ogre2.log, and the GPU check refuses (inf_cam1, inf_cam2, 1 Dec).
mkdir -p "${OUT}/gz" && cp -r "${FUEL}" "${OUT}/gz/fuel"; chown -R 1000:1000 "${OUT}"
if [ "${KIND}" = cam ]; then
    SC=/workspace/mission/scenarios/t12_inflight_cam4k.yaml; CAMS=""; EXTRA=""
    EGL=(); [ -f /usr/share/glvnd/egl_vendor.d/10_nvidia.json ] && EGL=(-v /usr/share/glvnd/egl_vendor.d/10_nvidia.json:/usr/share/glvnd/egl_vendor.d/10_nvidia.json:ro)
    GPU=(--gpus all -e NVIDIA_DRIVER_CAPABILITIES=all -e LIBGL_ALWAYS_SOFTWARE=0 "${EGL[@]}")
else
    SC=/workspace/mission/scenarios/t12_inflight_nocam.yaml; CAMS="--no-cameras"; EXTRA="--set conductor.camera_by_type=false"
    GPU=(-e LIBGL_ALWAYS_SOFTWARE=1)
fi
# Each run gets its own ROS domain. Without it, two runs on one machine exchange camera images over ROS 2
# (same topic names, same default domain 0, same Docker bridge): on 3 Dec inf_cam11 reported marker 7 at
# 568 s from an image of inf_cam8's world (image stamp 2,001.8 s), 1,230 s before the marker appears.
DOMAIN=$(( $(printf '%s' "${NAME}" | cksum | cut -d' ' -f1) % 90 + 10 ))
docker run -d --name "${C}" "${GPU[@]}" -e GZ_PARTITION="inf_${NAME}" -e GZ_IP=127.0.0.1 -e ROS_DOMAIN_ID="${DOMAIN}" \
    -v "${OUT}/runs:/workspace/runs" -v "${OUT}/kit:/workspace/uavsim/uavsim_runs" -v "${OUT}/gz:/home/meitychallenge/.gz" \
    -w /workspace "${IMG}" sleep infinity >/dev/null || exit 1
say "uavsim up (${N} drones, ${KIND}), seed ${SEED}"
docker exec "${C}" bash -c "${ROS}/uavsim && ./bin/uavsim up ${SC} --seed ${SEED} --team mpstme_skyquest" >> "${OUT}/sim.log" 2>&1
for _ in $(seq 1 240); do k=$(docker exec "${C}" pgrep -c arducopter); [ "${k:-0}" -ge "${N}" ] && break; sleep 5; done
say "${k:-0} of ${N} autopilots up"
if [ "${KIND}" = cam ]; then
    # The mission refuses to start without Gazebo's renderer line, and with 20 4K cameras that line may
    # come after the autopilots. Wait for it, as demo.sh does.
    R=""
    for _ in $(seq 1 180); do
        R=$(docker exec "${C}" bash -c "grep GL_RENDERER ~/.gz/rendering/ogre2.log 2>/dev/null | tail -1")
        [ -n "${R}" ] && break
        sleep 5
    done
    say "renderer: ${R:-none after 15 min}"
    if [ -z "${R}" ]; then say "FAILED: no renderer line, mission not started"; touch "${OUT}/FAILED"; docker rm -f "${C}" >/dev/null; exit 1; fi
fi
say "mission starts"
docker exec "${C}" bash -c "${ROS} && python3 -u -m mission.run --entry inflight_1km ${CAMS} ${EXTRA} --set mission.monitor_mode=evaluation --set 'mission.run_tag=\"T12_${NAME}\"' $*" > "${OUT}/mission.log" 2>&1
RC=$?; say "mission exit ${RC}"; [ "${RC}" -ne 0 ] && touch "${OUT}/FAILED"
docker exec "${C}" bash -c "${ROS}/uavsim && ./bin/uavsim down ${SC}" >> "${OUT}/sim.log" 2>&1
R=$(cd "${OUT}" && ls -dt runs/mpstme_skyquest_* 2>/dev/null | head -1); K="uavsim/uavsim_runs/$(ls -t "${OUT}/kit" | grep -v gz | head -1)"
for job in "speed_check ${K} ${R}" "team_log_check ${R}"; do
    echo "===== analysis.${job}" >> "${OUT}/checks.txt"; docker exec "${C}" bash -c "${ROS} && python3 -m analysis.${job}" >> "${OUT}/checks.txt" 2>&1
done
docker rm -f "${C}" >/dev/null; say "DONE: ${R}"; touch "${OUT}/DONE"
