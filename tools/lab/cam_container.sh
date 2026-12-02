#!/bin/bash
# cam_container.sh - make sure GPU container uavx_cam_K is running (T7r2: two camera missions at once).
#
# Usage: tools/lab/cam_container.sh K           (K = 2, 3, ...)  -> container uavx_cam_K
#        tools/lab/cam_container.sh --remove K
#
# Like a lab lane (tools/lab/lane_container.sh: its own Docker bridge network, so the kit's fixed
# MAVLink ports cannot clash; its own GZ_PARTITION; its own copy of the model cache), but WITH
# the GPU, exactly as start_container.sh gives it to the main container (--gpus all, all driver
# capabilities, hardware OpenGL, the host's EGL vendor file). The SHIPPED drone model is used
# (never D44's lab legs): this container is for camera missions. The kit's plugin build is
# shared with the main container and not rebuilt here.
set -euo pipefail
IMAGE="theamanansari/meity-uav-challenge:latest"
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
CACHE="${HOME}/uavx-lab-cache"
if [ "${1:-}" = "--remove" ]; then
    docker rm -f "uavx_cam_${2:?container number}" >/dev/null 2>&1 || true
    exit 0
fi
K="${1:?usage: cam_container.sh K}"
NAME="uavx_cam_${K}"
if docker container inspect "${NAME}" >/dev/null 2>&1; then
    if [ "$(docker container inspect -f '{{.State.Running}}' "${NAME}")" != "true" ]; then
        docker start "${NAME}" >/dev/null
    fi
else
    if [ ! -d "${CACHE}/fuel" ]; then
        mkdir -p "${CACHE}"
        docker cp -q meity_uav_challenge:/home/meitychallenge/.gz/fuel "${CACHE}/fuel"
    fi
    rm -rf "${CACHE}/cam_${K}" && mkdir -p "${CACHE}/cam_${K}" && cp -r "${CACHE}/fuel" "${CACHE}/cam_${K}/fuel"
    chown -R 1000:1000 "${CACHE}"
    EGL=()
    if [ -f /usr/share/glvnd/egl_vendor.d/10_nvidia.json ]; then
        EGL=(-v /usr/share/glvnd/egl_vendor.d/10_nvidia.json:/usr/share/glvnd/egl_vendor.d/10_nvidia.json:ro)
    fi
    docker run -d --name "${NAME}" --hostname "uavx-cam-${K}" \
        --gpus all -e NVIDIA_DRIVER_CAPABILITIES=all -e LIBGL_ALWAYS_SOFTWARE=0 "${EGL[@]}" \
        -e GZ_PARTITION="cam_${K}" -e GZ_IP=127.0.0.1 \
        -v "${REPO}:/workspace" -v "${CACHE}/cam_${K}/fuel:/home/meitychallenge/.gz/fuel" \
        -w /workspace "${IMAGE}" bash -c "touch /tmp/lab_ready; sleep infinity" >/dev/null
fi
for _ in $(seq 1 120); do
    if docker exec "${NAME}" test -f /tmp/lab_ready 2>/dev/null; then
        docker exec "${NAME}" nvidia-smi -L >/dev/null 2>&1 && echo "${NAME} ready (GPU visible)" || echo "${NAME} ready, but NO GPU"
        exit 0
    fi
    sleep 2
done
echo "${NAME}: set-up did not finish in 4 min" >&2
exit 1
