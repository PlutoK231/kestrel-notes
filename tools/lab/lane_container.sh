#!/bin/bash
# lane_container.sh - make sure the CPU-only container for recall-lab lane K is running (T6j 1b).
#
# Usage: tools/lab/lane_container.sh K          (K = 1, 2, ...)   -> container uavx_lab_K
#        tools/lab/lane_container.sh --remove K (stop and delete it)
#
# Each lab lane is one simulation in its OWN container, so:
#   * it has its own network (Docker's default bridge, NOT the host network): the kit's fixed
#     ports (MAVLink 5760 + 10 i, 14650 + 10 i, ...) cannot clash with another lane;
#   * its own GZ_PARTITION (lab_K) and its own ~/.gz render log;
#   * CPU only (D7): no GPU flags, LIBGL_ALWAYS_SOFTWARE=1 (the image's default). The lab drone
#     has no camera, so Gazebo has nothing to draw.
# The repo is mounted at /workspace as in the main container. The kit's plugin build
# (uavsim/build) is SHARED and must not be rebuilt here (postCreate.sh would delete it under
# the other containers); the image already holds the kit's Python packages. The bridge network
# has no working DNS on this node, so Gazebo cannot download the world's tree models: each lane
# gets its own copy of the main container's model cache (~/.gz/fuel, copied once to
# ~/uavx-lab-cache/fuel). The main container (meity_uav_challenge) is never touched.
set -euo pipefail
IMAGE="theamanansari/meity-uav-challenge:latest"
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
CACHE="${HOME}/uavx-lab-cache"
if [ "${1:-}" = "--remove" ]; then
    docker rm -f "uavx_lab_${2:?lane number}" >/dev/null 2>&1 || true
    exit 0
fi
K="${1:?usage: lane_container.sh K}"
NAME="uavx_lab_${K}"
LEGS="${LAB_LEGS:-shipped}"
LEGMOUNT=()
case "$LEGS" in
    shipped) ;;
    simple) LEGMOUNT=(-v "${REPO}/tools/lab/d44/model.sdf:/workspace/uavsim/models/iris_with_standoffs/model.sdf:ro") ;;
    *) echo "LAB_LEGS must be shipped or simple" >&2; exit 2 ;;
esac
if docker container inspect "${NAME}" >/dev/null 2>&1 &&
   [ "$(docker container inspect -f '{{index .Config.Labels "uavx.legs"}}' "${NAME}")" != "$LEGS" ] &&
   ! { [ "$LEGS" = shipped ] && [ -z "$(docker container inspect -f '{{index .Config.Labels "uavx.legs"}}' "${NAME}")" ]; }; then
    echo "${NAME}: leg model changes to ${LEGS}: recreating the container"
    docker rm -f "${NAME}" >/dev/null
fi
if docker container inspect "${NAME}" >/dev/null 2>&1; then
    if [ "$(docker container inspect -f '{{.State.Running}}' "${NAME}")" != "true" ]; then
        docker start "${NAME}" >/dev/null
    fi
else
    if [ ! -d "${CACHE}/fuel" ]; then
        mkdir -p "${CACHE}"
        docker cp -q meity_uav_challenge:/home/meitychallenge/.gz/fuel "${CACHE}/fuel"
    fi
    rm -rf "${CACHE}/lane_${K}" && mkdir -p "${CACHE}/lane_${K}" && cp -r "${CACHE}/fuel" "${CACHE}/lane_${K}/fuel"
    chown -R 1000:1000 "${CACHE}"
    docker run -d --name "${NAME}" --hostname "uavx-lab-${K}" --label "uavx.legs=${LEGS}" "${LEGMOUNT[@]}" \
        -e LIBGL_ALWAYS_SOFTWARE=1 -e GZ_PARTITION="lab_${K}" -e GZ_IP=127.0.0.1 \
        -v "${REPO}:/workspace" -v "${CACHE}/lane_${K}/fuel:/home/meitychallenge/.gz/fuel" \
        -w /workspace "${IMAGE}" bash -c "touch /tmp/lab_ready; sleep infinity" >/dev/null
fi
for _ in $(seq 1 120); do              # wait until it is up
    if docker exec "${NAME}" test -f /tmp/lab_ready 2>/dev/null; then
        echo "${NAME} ready"
        exit 0
    fi
    sleep 2
done
echo "${NAME}: set-up did not finish in 4 min" >&2
exit 1
