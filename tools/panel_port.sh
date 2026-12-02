#!/bin/bash
# panel_port.sh - make the control panel of the simulator container reachable on this machine's
# localhost (T8; needed on Windows + WSL2 + Docker Desktop, harmless elsewhere).
#
# Usage: tools/panel_port.sh [PORT]        (default 8080; the panel's port inside the container)
#   Prints the address to open: http://localhost:PORT+10000 (e.g. 18080) on WSL2 + Docker Desktop.
#
# Docker Desktop's "--network host" is its own VM, so http://localhost:8080 on the laptop does not
# reach the panel. This starts tools/tcp_forward.py inside the simulator container
# (0.0.0.0:PORT+100 -> 127.0.0.1:PORT) and a small container "uavx_panel_PORT" on Docker's normal
# network, published on the laptop's 127.0.0.1:PORT+10000 (PORT itself is taken inside Docker's VM
# by the panel), forwarding to the Docker VM (its bridge
# gateway) at PORT+100. On plain Ubuntu (Docker Engine) the panel is reachable directly; the
# script then does nothing.
set -uo pipefail
PORT="${1:-8080}"
C="${UAVX_CONTAINER:-meity_uav_challenge}"
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
IMAGE="theamanansari/meity-uav-challenge:latest"
if curl -s --max-time 2 -o /dev/null "http://localhost:${PORT}/api/status"; then
    echo "panel already reachable at http://localhost:${PORT}"
    exit 0
fi
MID=$((PORT + 100))
OUT=$((PORT + 10000))
if ! docker exec "${C}" pgrep -f "[t]cp_forward.py 0.0.0.0 ${MID}" >/dev/null; then
    docker exec -d "${C}" bash -c "python3 /workspace/tools/tcp_forward.py 0.0.0.0 ${MID} 127.0.0.1 ${PORT} > /tmp/fwd_${MID}.log 2>&1"
fi
NAME="uavx_panel_${PORT}"
if ! docker container inspect "${NAME}" >/dev/null 2>&1; then
    GW=$(docker network inspect bridge -f '{{(index .IPAM.Config 0).Gateway}}')
    docker run -d --name "${NAME}" -p "127.0.0.1:${OUT}:${OUT}" -v "${REPO}/tools:/fwd:ro" \
        --entrypoint python3 "${IMAGE}" /fwd/tcp_forward.py 0.0.0.0 "${OUT}" "${GW}" "${MID}" >/dev/null
fi
for _ in $(seq 1 20); do
    if curl -s --max-time 2 -o /dev/null "http://localhost:${OUT}/api/status"; then
        echo "panel reachable at http://localhost:${OUT}"
        exit 0
    fi
    sleep 1
done
echo "panel NOT reachable at http://localhost:${OUT} (is the mission running?)" >&2
exit 1
