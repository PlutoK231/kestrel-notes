#!/bin/bash
# demo.sh - ONE command for a full camera mission with the control panel (T8 item 3.2).
#
# Usage (on the host, from the repo folder):
#   tools/demo.sh <seed> [options]
#
#   --scenario FILE   scenario inside the repo. Default mission/scenarios/t12_two_sortie_cam4k.yaml
#                     (18 drones, the 4K camera on the 11 surveyors, camera-free relays and spare) -
#                     unless test/params.yaml makes the planner fly another fleet (T12-33: other
#                     R_COMM / R_SAFE / T_MAX values): then the scenario tools/t12/plan_fleet.py makes
#                     for that plan
#   --no-cameras      fly without marker detection (camera-free check; ends at 1800 s + one cycle)
#   --wait-start      drones wait on their pads until "Start mission" is pressed on the panel
#   --lan             let other machines open the panel (binds 0.0.0.0 instead of 127.0.0.1)
#   --port N          panel port (default 8080)
#   --gui             also open the Gazebo 3D window (on the cloud node's KasmVNC desktop, or on
#                     Windows through WSLg on a WSL2 laptop)
#   --set KEY=VALUE   any mission.yaml override, passed to mission/run.py (repeatable)
#   --entry inflight_1km   the EXTRA mode (not the entry): the in-flight mission, 30 drones, its own
#                     scenario (mission/scenarios/t12_inflight_cam4k.yaml, or _nocam with --no-cameras)
#
# What it does:
#   1. Makes sure the simulator container runs (start_container.sh, in the background).
#      On a Windows + WSL2 laptop it also starts the virtual screen the GPU draws on
#      (tools/wsl_display.sh); see start_container.sh "wsl".
#   2. Stops anything left from an earlier run (tools/sim_down.sh).
#   3. 'uavsim up' with the seed and our team name, waits for every autopilot, checks that
#      Gazebo draws on the NVIDIA GPU (camera runs only).
#   4. Starts the mission (python3 -m mission.run) and prints the panel address.
#      The mission log is runs/demo_<seed>_<time>.log; our run folder is printed by the mission.
#   5. When the mission ends (or Ctrl-C), stops the simulator cleanly; the kit's run log
#      (uavsim/uavsim_runs/<team>_<time>/ and its .tar.gz) is packed by 'uavsim down'.
#
# Panel from your own browser (cloud node): ssh -L 8080:localhost:8080 <user>@<node>, then
# open http://localhost:8080 on your computer. On a WSL2 laptop, open http://localhost:8080
# in Windows' own browser (WSL2 forwards localhost).
set -uo pipefail
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
C="${UAVX_CONTAINER:-meity_uav_challenge}"
TEAM="mpstme_skyquest"
SEED="${1:?usage: tools/demo.sh <seed> [--scenario F] [--no-cameras] [--wait-start] [--lan] [--port N] [--gui] [--set K=V] [--entry inflight_1km]}"
shift
SCEN="mission/scenarios/t12_two_sortie_cam4k.yaml"; SCEN_GIVEN=0; NOCAM=""; ENTRY=""; GUI=0; PORT=8080; HOST=""; SETS=()
while [ $# -gt 0 ]; do
    case "$1" in
        --scenario) SCEN="$2"; SCEN_GIVEN=1; shift ;;
        --no-cameras) NOCAM="--no-cameras" ;;
        --wait-start) SETS+=(--set panel.wait_for_start=true) ;;
        --lan) HOST="0.0.0.0" ;;
        --port) PORT="$2"; shift ;;
        --gui) GUI=1 ;;
        --set) SETS+=(--set "$2"); shift ;;
        --entry) ENTRY="$2"; shift ;;
        *) echo "unknown option $1" >&2; exit 2 ;;
    esac
    shift
done
[ -n "${HOST}" ] && SETS+=(--set "panel.host=${HOST}")
SETS+=(--set "panel.port=${PORT}")
# a full run is flown to its end: the monitor logs a breach and never stops the mission (D28 e, "evaluation")
SETS=(--set mission.monitor_mode=evaluation "${SETS[@]}")
say() { echo "$(date +%H:%M:%S) demo: $*"; }
in_c() { docker exec -e GZ_IP=127.0.0.1 ${XDISP:+-e DISPLAY=${XDISP}} "${C}" bash -c "source /opt/ros/humble/setup.bash && $*"; }

# ---- 1. the container (and on WSL2 the virtual screen) ----
UAVX_DETACH=1 "${REPO}/start_container.sh" >/dev/null || { say "the container does not start"; exit 1; }
XDISP=""
if [ -e /dev/dxg ]; then
    XDISP="$("${REPO}/tools/wsl_display.sh")" || { say "virtual screen did not start"; exit 1; }
    say "WSL2: Gazebo draws on virtual screen ${XDISP} (GPU through Direct3D 12)"
fi

# ---- 1a. the extra in-flight mode (T12 Review 7: never the default) ----
if [ -n "${ENTRY}" ]; then
    [ "${ENTRY}" = inflight_1km ] || { say "unknown entry ${ENTRY}"; exit 2; }
    if [ "${SCEN_GIVEN}" = "0" ]; then
        SCEN=mission/scenarios/t12_inflight_cam4k.yaml
        [ -n "${NOCAM}" ] && SCEN=mission/scenarios/t12_inflight_nocam.yaml
        SCEN_GIVEN=1
    fi
    SETS+=(--entry "${ENTRY}")
    [ -n "${NOCAM}" ] && SETS+=(--set conductor.camera_by_type=false)
    say "EXTRA MODE ${ENTRY} (not the entry): ${SCEN}"
fi

# ---- 1b. the fleet the plan needs (T12 Review 5: degrade, don't refuse) ----
if [ "${SCEN_GIVEN}" = "0" ]; then
    GEN="runs/scenarios/plan_fleet_${SEED}.yaml"
    # made inside the container (its user, uid 1000, owns runs/; a folder made here by root is not
    # writable there - fresh-README test, 2 Dec)
    in_c "cd /workspace && mkdir -p runs/scenarios && rm -f ${GEN} && python3 tools/t12/plan_fleet.py ${GEN} ${NOCAM}" | sed "s/^/$(date +%H:%M:%S) demo: /"
    [ -s "${REPO}/${GEN}" ] || { say "the planner could not make the fleet"; exit 1; }
    SHIP="${SCEN}"
    # camera-free runs need no 4K cameras: the plain scenario (Gazebo then draws almost nothing)
    [ -n "${NOCAM}" ] && SHIP=mission/scenarios/t12_two_sortie.yaml
    if python3 -c "import yaml,sys; f=lambda p: yaml.safe_load(open(p))['fleet']; sys.exit(f(sys.argv[1]) != f(sys.argv[2]))" \
            "${REPO}/${GEN}" "${REPO}/${SHIP}"; then
        SCEN="${SHIP}"
    else
        SCEN="${GEN}"
        say "test/params.yaml needs another fleet than ${SHIP}: flying ${GEN}"
    fi
fi

# ---- 2. nothing left over ----
SC_WS="/workspace/${SCEN}"
say "stopping anything left from an earlier run"
UAVX_CONTAINER="${C}" GZ_IP=127.0.0.1 "${REPO}/tools/sim_down.sh" "${SC_WS}" >/dev/null 2>&1

cleanup() {
    say "stopping the simulator (the kit packs its run log)"
    docker exec "${C}" bash -c "pkill -INT -f '[p]ython3 -m mission.run'" 2>/dev/null
    sleep 3
    UAVX_CONTAINER="${C}" GZ_IP=127.0.0.1 "${REPO}/tools/sim_down.sh" "${SC_WS}" | tail -3
}
trap 'cleanup; exit 130' INT TERM

# ---- 3. the simulator ----
N=$(python3 -c "import yaml,sys; print(sum(int(e.get('count',1)) for e in yaml.safe_load(open(sys.argv[1]))['fleet']))" "${REPO}/${SCEN}")
# POST-DEADLINE FIX (3 Dec 2026, not in the submitted commit 245b4f7): plan the lane turn points for the
# 4K image (3840 x 2160, 16:9) the surveyors fly. Planned for the default 640 x 480 image, the lines
# turned at y = 444.1 and the 4K camera saw only to y = 487.9, so a marker in the outer ~14 m at the
# north or south edge was never seen (found in our in-flight camera run inf_cam7). With 4K planning the
# turn is at y = 458.7; the fleet, sortie lengths and timings stay the same (checked with the planner).
if grep -q "iris_gimbal_4k" "${REPO}/${SCEN}"; then
    SETS+=(--set planner.image_w_px=3840 --set planner.image_h_px=2160)
fi
say "uavsim up ${SCEN} (${N} drones), seed ${SEED}"
T_UP=$(date +%s)
in_c "cd /workspace/uavsim && ./bin/uavsim up ${SC_WS} --seed ${SEED} --team ${TEAM}" | tail -4
for _ in $(seq 1 180); do
    k=$(docker exec "${C}" pgrep -c arducopter 2>/dev/null || echo 0)
    [ "${k}" -ge "${N}" ] && break
    sleep 5
done
say "${k} of ${N} autopilots running ($(( $(date +%s) - T_UP )) s)"
if [ -z "${NOCAM}" ]; then
    # Gazebo writes this line only once it draws; the mission refuses to start without it (T12 Review 5b)
    for _ in $(seq 1 60); do
        R=$(docker exec "${C}" bash -c "grep GL_RENDERER ~/.gz/rendering/ogre2.log 2>/dev/null | tail -1")
        [ -n "${R}" ] && break
        sleep 5
    done
    say "Gazebo renderer: ${R##*= }"
fi
if [ "${GUI}" = "1" ]; then
    GUI_DISPLAY="${KASM_DISPLAY:-:0}"     # :0 = WSLg on a WSL2 laptop / the KasmVNC desktop on a node
    docker exec -d -e DISPLAY="${GUI_DISPLAY}" -e GZ_IP=127.0.0.1 "${C}" bash -c "gz sim -g > /tmp/gz_gui.log 2>&1"
    say "Gazebo window opened on display ${GUI_DISPLAY}"
fi

# ---- 4. the mission ----
LOG="runs/demo_${SEED}_$(date -u +%Y%m%dT%H%M%SZ).log"
say "mission starting; log ${LOG}"
if [ -n "${XDISP}" ]; then
    # Docker Desktop (WSL2): the container's host network is Docker's VM; forward the panel out.
    ( for _ in $(seq 1 60); do sleep 5; "${REPO}/tools/panel_port.sh" "${PORT}" >/dev/null 2>&1 && break; done
      say "CONTROL PANEL (WSL2): http://localhost:$((PORT + 10000))  - open it in Windows' browser" ) &
else
    say "CONTROL PANEL: http://localhost:${PORT}   (from another computer: ssh -L ${PORT}:localhost:${PORT} ...)"
fi
in_c "cd /workspace && python3 -u -m mission.run ${NOCAM} ${SETS[*]} 2>&1 | tee ${LOG}" | grep --line-buffered -E "control panel|GCS phase|REFUSING|mission end|run folder|summary|FAIL|PASS|ERROR"
RC=${PIPESTATUS[0]}
say "mission ended (exit ${RC})"

# ---- 5. stop cleanly ----
trap - INT TERM
cleanup
say "done. Our run folder: see '${LOG}'; the kit's log: uavsim/uavsim_runs/${TEAM}_*/"
exit "${RC}"
