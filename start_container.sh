#!/bin/bash
set -e

IMAGE_NAME="theamanansari/meity-uav-challenge:latest"
CONTAINER_NAME="meity_uav_challenge"
WORKSPACE_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

# Memory cap: 6 GB on WSL2 laptops (T8); elsewhere all RAM but 4 GB (11 4K cameras need more than 6 GB).
if [ -z "${UAVX_MEM_LIMIT:-}" ]; then
    if [ -e /dev/dxg ]; then UAVX_MEM_LIMIT=6g
    else UAVX_MEM_LIMIT="$(awk '/MemTotal/{m=int($2/1048576)-4; print (m<6?6:m)}' /proc/meminfo)g"; fi
fi

# --- Graphics mode -------------------------------------------------------
# The simulator draws 3D images (and camera pictures) using a graphics card.
# This picks how the container gets access to one. It only matters when a
# NEW container is created; an existing container keeps the mode it was
# created with.
#
#   nvidia   : an NVIDIA card is present (e.g. the cloud machine)  -> --gpus all + graphics libraries
#   wsl      : Windows + WSL2 with an NVIDIA card (e.g. the teammate's RTX 5060 laptop, T8).
#              WSL2 has no Linux NVIDIA OpenGL driver; 3D drawing goes through Windows'
#              Direct3D 12 (Mesa's "d3d12" driver, device /dev/dxg). This works only for
#              windowed OpenGL (GLX), not for Gazebo's EGL "--headless-rendering", so on WSL
#              use a scenario with gazebo.headless: false and a virtual display
#              (tools/wsl_display.sh starts one inside the container).
#   dri      : Intel/AMD graphics via /dev/dri (e.g. the laptop)    -> pass the device in
#   software : no usable graphics card -> the CPU draws everything (slow)
#
# Force a mode with:  UAVX_GPU=nvidia|wsl|dri|software ./start_container.sh
#
# UAVX_DETACH=1 creates/starts the container in the background without opening a
# shell (for scripts such as tools/demo.sh).

# Prints the group id that owns the graphics device, so the container user
# is allowed to open it. Tries the device itself, then the "render" group,
# then the "video" group.
dri_group_id() {
    if [ -e /dev/dri/renderD128 ]; then
        stat -c '%g' /dev/dri/renderD128
    elif getent group render >/dev/null; then
        getent group render | cut -d: -f3
    elif getent group video >/dev/null; then
        getent group video | cut -d: -f3
    fi
}

# Sets GPU_MODE and GPU_REASON.
choose_gpu_mode() {
    if [ -n "${UAVX_GPU}" ]; then
        case "${UAVX_GPU}" in
            nvidia|wsl|dri|software)
                GPU_MODE="${UAVX_GPU}"
                GPU_REASON="forced by UAVX_GPU=${UAVX_GPU}"
                ;;
            *)
                echo "ERROR: UAVX_GPU must be nvidia, wsl, dri or software (got '${UAVX_GPU}')." >&2
                exit 1
                ;;
        esac
    elif [ -e /dev/dxg ] && command -v nvidia-smi >/dev/null 2>&1 && nvidia-smi -L 2>/dev/null | grep -q '^GPU '; then
        GPU_MODE="wsl"
        GPU_REASON="WSL2 (/dev/dxg) with an NVIDIA GPU"
    elif command -v nvidia-smi >/dev/null 2>&1 && nvidia-smi -L 2>/dev/null | grep -q '^GPU '; then
        GPU_MODE="nvidia"
        GPU_REASON="nvidia-smi found an NVIDIA GPU"
    elif [ -d /dev/dri ]; then
        GPU_MODE="dri"
        GPU_REASON="no NVIDIA GPU, but /dev/dri (Intel/AMD graphics) exists"
    else
        GPU_MODE="software"
        GPU_REASON="no NVIDIA GPU and no /dev/dri found"
    fi
}

# Fills the GPU_FLAGS list with the extra 'docker run' options for GPU_MODE.
build_gpu_flags() {
    GPU_FLAGS=()
    CONTAINER_DISPLAY=""
    case "${GPU_MODE}" in
        nvidia)
            GPU_FLAGS=(--gpus all)
            # By default --gpus all only gives the container NVIDIA's compute
            # tools (nvidia-smi works), not its 3D drawing libraries, so Gazebo
            # would still draw on the CPU. "all" adds the graphics libraries too.
            GPU_FLAGS+=(-e NVIDIA_DRIVER_CAPABILITIES=all)
            # The image sets LIBGL_ALWAYS_SOFTWARE=1 (CPU drawing); turn it off.
            GPU_FLAGS+=(-e LIBGL_ALWAYS_SOFTWARE=0)
            # Headless Gazebo draws through EGL, which finds the NVIDIA driver only through
            # this small vendor file. T6b (2x T4 node, toolkit 1.17.3): the toolkit did not
            # pass it in, so EGL fell back to Mesa (CPU) and the world never came up.
            # Hand the host's copy to the container when there is one.
            if [ -f /usr/share/glvnd/egl_vendor.d/10_nvidia.json ]; then
                GPU_FLAGS+=(-v /usr/share/glvnd/egl_vendor.d/10_nvidia.json:/usr/share/glvnd/egl_vendor.d/10_nvidia.json:ro)
            fi
            ;;
        wsl)
            # nvidia-smi and CUDA inside the container
            GPU_FLAGS=(--gpus all)
            # Direct3D 12 bridge to the Windows driver, and the Windows-side libraries
            GPU_FLAGS+=(--device /dev/dxg -v /usr/lib/wsl:/usr/lib/wsl:ro)
            GPU_FLAGS+=(-e LD_LIBRARY_PATH=/usr/lib/wsl/lib)
            GPU_FLAGS+=(-e LIBGL_ALWAYS_SOFTWARE=0 -e GALLIUM_DRIVER=d3d12)
            GPU_FLAGS+=(-e MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA)
            # Every program in the container draws on the virtual screen :99 (tools/wsl_display.sh),
            # so the kit's windowless Gazebo uses the GPU without any other change.
            CONTAINER_DISPLAY=":99"
            ;;
        dri)
            if [ ! -d /dev/dri ]; then
                echo "ERROR: dri mode needs /dev/dri, which this machine doesn't have." >&2
                exit 1
            fi
            GPU_FLAGS=(--device /dev/dri)
            local gid
            gid="$(dri_group_id)"
            if [ -n "${gid}" ]; then
                GPU_FLAGS+=(--group-add "${gid}")
            else
                echo "WARNING: couldn't find the group that owns /dev/dri; the GPU may not be usable." >&2
            fi
            # The image sets LIBGL_ALWAYS_SOFTWARE=1 (CPU drawing); turn it off.
            GPU_FLAGS+=(-e LIBGL_ALWAYS_SOFTWARE=0)
            ;;
        software)
            echo "WARNING: software mode - the CPU will draw all graphics. The simulator" >&2
            echo "         and camera images will be very slow. Fine only for camera-free tests." >&2
            ;;
    esac
}
# -------------------------------------------------------------------------

# T8 (28 Nov): cap the container's memory, no swap inside it (UAVX_MEM_LIMIT, default 6g;
# UAVX_MEM_LIMIT=0 = no cap). On an 8 GB WSL laptop the simulator then cannot swap WSL into a
# freeze (16:50 on 28 Nov); tools/batch/run_queue.py stops a run cleanly before the cap.
apply_mem_limit() {
    local mem="${UAVX_MEM_LIMIT}"
    [ "${mem}" = "0" ] && return 0
    docker update --memory "${mem}" --memory-swap "${mem}" "${CONTAINER_NAME}" >/dev/null \
        && echo "Memory cap: ${mem} (no swap inside the container)"
}

# Allow the container to draw on screen
xhost +local:docker >/dev/null 2>&1 || true

if docker container inspect "${CONTAINER_NAME}" >/dev/null 2>&1; then
    echo "Note: container '${CONTAINER_NAME}' already exists, so it keeps the graphics mode"
    echo "      it was created with. To switch mode, remove it and run this script again:"
    echo "        docker rm -f ${CONTAINER_NAME}"
    if [ -n "${UAVX_GPU}" ]; then
        echo "      (UAVX_GPU=${UAVX_GPU} is ignored for an existing container.)"
    fi
    STATUS=$(docker container inspect -f '{{.State.Status}}' "${CONTAINER_NAME}")
    if [ "${STATUS}" != "running" ]; then
        echo "Starting existing container '${CONTAINER_NAME}'..."
        docker start "${CONTAINER_NAME}" >/dev/null
    fi
    apply_mem_limit
    if [ "${UAVX_DETACH:-0}" = "1" ]; then
        echo "Container '${CONTAINER_NAME}' is running (detached)."
    else
        echo "Attaching to '${CONTAINER_NAME}'..."
        docker exec -it "${CONTAINER_NAME}" bash
    fi
else
    choose_gpu_mode
    MEM_FLAGS=()
    [ "${UAVX_MEM_LIMIT}" != "0" ] && MEM_FLAGS=(--memory "${UAVX_MEM_LIMIT}" --memory-swap "${UAVX_MEM_LIMIT}")
    MEM_FLAGS+=(--shm-size "${UAVX_SHM:-8g}")      # 11 4K cameras: 25 MB an image (Docker default: 64 MB)
    build_gpu_flags
    echo "Graphics mode: ${GPU_MODE} (${GPU_REASON})"
    echo "Creating container '${CONTAINER_NAME}' from image '${IMAGE_NAME}'..."
    if [ "${UAVX_DETACH:-0}" = "1" ]; then
        # Background: build the kit's plugins once, then stay up for 'docker exec'.
        RUN_MODE=(-d)
        RUN_CMD="bash .devcontainer/postCreate.sh > /tmp/postCreate.log 2>&1; touch /tmp/container_ready; sleep infinity"
    else
        RUN_MODE=(-it)
        RUN_CMD="bash .devcontainer/postCreate.sh && bash"
    fi
    docker run "${RUN_MODE[@]}" \
        --name "${CONTAINER_NAME}" \
        --network host \
        "${MEM_FLAGS[@]}" \
        "${GPU_FLAGS[@]}" \
        -e DISPLAY="${CONTAINER_DISPLAY:-${DISPLAY:-}}" \
        -e QT_X11_NO_MITSHM=1 \
        -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
        -v "${WORKSPACE_DIR}:/workspace" \
        -w /workspace \
        "${IMAGE_NAME}" \
        bash -c "${RUN_CMD}"
    if [ "${UAVX_DETACH:-0}" = "1" ]; then
        echo "Waiting for the container's one-time set-up (building the kit's plugins)..."
        for _ in $(seq 1 300); do
            docker exec "${CONTAINER_NAME}" test -f /tmp/container_ready 2>/dev/null && break
            sleep 2
        done
        docker exec "${CONTAINER_NAME}" tail -3 /tmp/postCreate.log
    fi
    if [ "${GPU_MODE}" = "wsl" ]; then
        "${WORKSPACE_DIR}/tools/wsl_display.sh" >/dev/null || true
    fi
fi
