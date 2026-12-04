# Team mpstme_skyquest — UAV-X Resilient BVLOS Swarm Challenge, Stage 2 (1 km world, two sorties)

A swarm of 18 quadcopters (11 surveyors + 6 radio relays, plus 1 spare) searches the organisers'
1,000 m × 1,000 m forest for the 10 marked sites. It reports each one to the ground control
station (GCS) through a simulated radio chain. Throughout, every airborne drone stays connected,
at least R_SAFE from every other one and inside the geofence, on a battery of T_MAX_BATTERY minutes.

The whole fleet flies two sorties: it launches, sweeps, comes home, swaps batteries on the pads and
flies again, timed so the whole forest is swept once more after the last site appears (1,800 s).

It runs on the organisers' simulator kit (ROS 2 Humble, Gazebo Harmonic, ArduPilot SITL) in their
Docker image. Our code is in `mission/`, and the organisers' original kit README is kept as
[docs/KIT_README.md](docs/KIT_README.md).

## This repository

**The branch `stage2-submission` (commit `245b4f7`) is the submitted state** (Stage 2 deadline, 2 Dec 2026, 23:59 IST). **This branch, `post-deadline`, is later work**: kept for the record and the Grand Finale, not part of the submission. Each one is listed under [Post-deadline fixes](#post-deadline-fixes).

| Folder | What it holds |
|---|---|
| `mission/` | our mission code (drone agents, GCS, planner, radio model, detection, control panel) |
| `test/params.yaml` | the organisers' parameters (R_SAFE, R_COMM, T_MAX_BATTERY), read at run time |
| `uavsim/` | our copy of the organisers' kit, with our 4K camera variant and pad-layout setting (the shipped 24-pad layout is the default) |
| `tools/` | run, check and packaging scripts (`demo.sh`, `check_run.sh`, `package.sh`) |
| `analysis/` | scoring, including `verdict.py` (a run against the organisers' limits) |
| `evidence/` | the evidence behind every number in our technical report |
| `inflight/` | status of our in-flight battery-swap mission (experimental mode) |

## Requirements

- **Ubuntu 22.04** (tested), Docker Engine running, your user in the `docker` group.
- **An NVIDIA GPU** with the NVIDIA driver and the
  [NVIDIA Container Toolkit](https://github.com/NVIDIA/nvidia-container-toolkit), for the camera
  mission (Gazebo draws the camera pictures on the GPU). Runs without cameras need no GPU.
- About 40 GB free disk (the kit image is 18 GB), 16 GB RAM, 8 or more CPU cores: one simulation of 18
  drones runs at well under real time (Gazebo's physics uses one core).
- Internet for the first start (pulls the kit image and Gazebo's tree models).
- A browser for the control panel.

## Install (step by step)

**1. Docker and the NVIDIA Container Toolkit.** Skip whatever the machine already has. To check, run
`docker run --rm --gpus all ubuntu nvidia-smi -L`, which must list your GPU.

```bash
sudo apt-get update && sudo apt-get install -y curl git
curl -fsSL https://get.docker.com | sudo sh
sudo usermod -aG docker $USER          # then log out and back in (or: newgrp docker)
curl -fsSL https://nvidia.github.io/libnvidia-container/gpgkey | \
    sudo gpg --dearmor -o /usr/share/keyrings/nvidia-container-toolkit-keyring.gpg
curl -s -L https://nvidia.github.io/libnvidia-container/stable/deb/nvidia-container-toolkit.list | \
    sed 's#deb https://#deb [signed-by=/usr/share/keyrings/nvidia-container-toolkit-keyring.gpg] https://#g' | \
    sudo tee /etc/apt/sources.list.d/nvidia-container-toolkit.list
sudo apt-get update && sudo apt-get install -y nvidia-container-toolkit
sudo nvidia-ctk runtime configure --runtime=docker && sudo systemctl restart docker
docker run --rm --gpus all ubuntu nvidia-smi -L     # lists your GPU
```

**2. Our code and the simulator container:**

```bash
git clone https://github.com/PlutoK231/kestrel-notes.git
cd kestrel-notes
git checkout stage2-submission         # the submitted state (tag); later commits are after the deadline
id -u                                  # if this is not 1000 (e.g. you are root), first run:
                                       #   sudo chown -R 1000:1000 .     (the container's user is 1000;
                                       #   without it the kit's plugin build cannot write uavsim/build)
UAVX_DETACH=1 ./start_container.sh      # pulls the kit image (first time only, ~18 GB), creates the
                                        # container "meity_uav_challenge" with the GPU, builds the kit's
                                        # plugins (~1 min); prints "Graphics mode: nvidia (...)"
docker exec meity_uav_challenge nvidia-smi -L     # should list your GPU
```

If `docker ps -a` already lists `meity_uav_challenge` from another folder, run
`docker rm -f meity_uav_challenge` first (otherwise the old container, with the other folder as
`/workspace`, is reused).

Nothing else needs installing. The kit image already contains every Python package our code uses
(numpy, OpenCV with ArUco, pymavlink, PyYAML), and our code runs straight from this folder (the
container sees it as `/workspace`).

## Run a mission

```bash
tools/demo.sh 613                 # full mission, seed 613, 18 drones in the 1 km world, control panel
tools/demo.sh 613 --no-cameras    # camera-free run: it ends once the line has swept the whole forest
                                  # after 1,800 s
```

The script prints `CONTROL PANEL: http://localhost:8080`; open it in a browser. From another
computer, run `ssh -L 8080:localhost:8080 <user>@<machine>` first, then open
`http://localhost:8080` there.

The 11 surveyors carry a 3840×2160 camera (our variant of the shipped one, made through the kit's
own registry); the relays and the spare carry none, because a relay never looks for markers. Eleven 4K
cameras are heavy: one full mission takes about 10 hours on an NVIDIA L4.

The mission ends when the GCS holds all 10 marker reports. The drones then fly home and land, and
the simulator is stopped cleanly. Other options: `--wait-start` (the drones wait until "Start
mission" is pressed on the panel), `--gui` (also open Gazebo's 3D window), `--port N`, and
`--set KEY=VALUE` (a `mission/config/mission.yaml` override).

The same by hand, inside the container (`docker exec -it meity_uav_challenge bash`):

```bash
source /opt/ros/humble/setup.bash
cd /workspace/uavsim && ./bin/uavsim up /workspace/mission/scenarios/t12_two_sortie_cam4k.yaml --seed 613 --team mpstme_skyquest
cd /workspace && python3 -m mission.run                     # the mission; Ctrl-C stops it
cd /workspace/uavsim && ./bin/uavsim down /workspace/mission/scenarios/t12_two_sortie_cam4k.yaml
```

Afterwards, on the host, run `tools/sim_down.sh /workspace/mission/scenarios/t12_two_sortie_cam4k.yaml`.
The kit leaves a few processes behind, and this stops them.

## Change R_COMM, R_SAFE and the battery

Edit `test/params.yaml`. It is read at the start of every run; nothing else needs changing:

```yaml
R_SAFE: 20          # metres, minimum distance between airborne drones
R_COMM: 100         # metres, radio range
T_MAX_BATTERY: 20   # minutes of flight per battery
```

The planner sizes the fleet from these, together with the forest and GCS read from the kit's
manifest:
- lanes at most 0.85 × R_COMM apart, so that one lost drone can be closed by re-spacing;
- the column relays (relays at fixed x, moving north-south, on two heights);
- the three flight heights (at least R_SAFE + 4 m apart);
- the sortie timings.

`python3 -m mission.run --plan-only` prints the plan without flying.

If two sorties do not fit the battery or the 24-drone limit (for example T_MAX_BATTERY 15, or R_COMM 75), the planner does not refuse; it flies the most that fits: two sorties with fewer lanes (the east end dropped), or one sortie timed to sweep after the last site appears. The first line of the timeline in the run folder (`timeline_plan.txt`) says `PLAN: ...` with what is not swept after 1,800 s. `tools/demo.sh` spawns the fleet that plan needs. A plan it cannot fly at all (for example an R_SAFE so large that the three flight heights do not fit under the 80 m ceiling) is refused with a clear message.

## Where the outputs go

| What | Where |
|---|---|
| Our run folder: `summary.json`, event log, telemetry, radio links, report images, plan | `runs/mpstme_skyquest_<tag>_<time>/` |
| The LOGGING.md team log the organisers ask for | `runs/…/team_log/` |
| The kit's own log (true 10 Hz positions) and its `.tar.gz` | `uavsim/uavsim_runs/mpstme_skyquest_<time>/` |
| `tools/demo.sh` terminal output | `runs/demo_<seed>_<time>.log` |

## Run the checks

```bash
tools/check_run.sh runs/<our run folder>             # every check on a finished run (+ the newest kit log)
docker exec meity_uav_challenge bash -c "cd /workspace && python3 -m analysis.verdict runs/<our run folder> uavsim/uavsim_runs/<kit run folder>"
                                                     # ONE verdict against the organisers' limits A1-A6 (PASS / FAIL)
docker exec meity_uav_challenge bash -c "cd /workspace && python3 -m pytest -q mission/tests"   # unit tests, a few minutes
```

## Known limits (the shipped commit `8d011810`)

Seen in our tests and real-simulator runs, not fixed in this entry:

- **A 19.73 m launch pair (camera run B, seed 613).** In sortie 2's stacked launch, surveyor 1
  climbed from a pad 6 m beside the column where surveyor 9 waited at 74 m. Its safety hold began at
  35 m, but the real autopilot needed about 20 m to stop a 5.9 m/s climb, so the pair came 19.73 m
  apart (R_SAFE 20) for 1.2 s at 1,650 s.
- **A timing-sensitive sortie-2 launch stall.** A departing relay's way to its track can cross a
  neighbour's climb column, and each then waits for the other. Seen once in 8 seeds with the fake
  autopilot at half speed, never at normal speed, and not in the real-simulator runs.
- **A landing 5.47 m from a parked drone** (real simulator, seed 1). The autopilot's LAND drifted
  0.9 m toward the next pad (pads are 6 m apart), against our own 5.5 m rule. The kit's true
  positions give 5.56 m.
- **Speed peak.** We command at most 14 m/s. The kit's 10 Hz pose log shows peaks of 15.8-16.7 m/s over 1 s (16.69 in camera run B)
  from the autopilot's own overshoot.
- **Reported positions in a moving sweep are about 25 m ahead** (camera run B, sortie 2). Detection
  corrects the camera clock by the median of (frame time - autopilot time when the frame arrives). With
  11 4K cameras the frames arrive about 2.5 sim s late, and that lag is taken as the clock offset, so the
  position is read when the frame arrives, not when it was taken: 2.6 s at 9.5 m/s. Reports made while
  the line stands still are within 2 m. Marker ids, images and report times are not affected.
- **R_COMM 75 m:** the mission passes 4 of 8 seeds (fake autopilot). The last relays home lose the
  GCS for about 2 s, because the 74 m homing height is about 91 m from the GCS.
- **T_MAX_BATTERY 15 min:** two sorties do not fit, so the planner flies one sortie of 7 lanes. The
  east 518 m of the forest is not swept. It prints the plan it chose and why (the `PLAN:` line).

## Post-deadline fixes

Made after the Stage 2 deadline, on this branch (`post-deadline`) only. The submitted state is unchanged on `main` and `stage2-submission` (`245b4f7`).

| Date | Fix | Tested |
|---|---|---|
| 3 Dec 2026 | **Blind strips at the north and south edges.** The lane turn points were planned for the default 640 × 480 image, but the surveyors fly a 3840 × 2160 (4K, 16:9) camera, which sees only 43.8 m ahead at 50 m (58.4 m planned). The lines turned at y = 444.1, so the camera reached y = 487.9 and a marker in the outer ~14 m of the north or south edge was never seen (about 2.8 % of the forest; with 10 markers, roughly one run in four has one there). Found in our in-flight camera run `inf_cam7`, where a marker 8 m inside the north edge was missed. **Fix:** `tools/demo.sh` plans for the 4K image whenever the scenario flies 4K cameras; the turn is now at y = 458.7. | Unit tests (706 pass) and the planner: same fleet (11 surveyors, 6 relays, 1 spare), the same sortie lengths and both sorties still fit. **Not yet flown in the simulator.** |
| 4 Dec 2026 | **In-flight mode brought up to date** with the fixes from our post-deadline real-simulator runs, and their results added in [inflight/](inflight/): the first in-flight PASS (seed 3) and a FAIL on A4 only (seed 2). Also, for both modes: camera report positions no longer read about 25 m ahead in a moving sweep (camera clock offset clamped to ±0.1 s), and `tools/demo.sh --entry inflight_1km` now runs the in-flight mode. | Unit tests (715 pass). The in-flight code is the code those two runs flew. **The two-sortie entry with these changes has not been flown in the simulator.** |

## How it works (short)

1. **Plan** (`mission/mission_plan.py`, `mission/world.py`). From the manifest and `test/params.yaml`:
   - the lanes, the column relays and the heights (work 50 m, transit 26 m out and 74 m home);
   - which drone has which role and pad;
   - the launch groups;
   - when each sortie must end, so that every drone lands within its battery.
2. **Launch (stacked).**
   - The next drone lifts as soon as the one before it is R_SAFE + 7 m away in 3D.
   - Each climbs straight up under a ceiling that keeps that distance from the drone above.
   - They fly out on tracks 30 m beside the line and slide in over their place, so nobody ever
     flies over a drone that is coming down.
3. **Sweep.** One agent per drone (`mission/agents/`) decides only from its own telemetry and
   camera and from messages that came through the radio model (`mission/radio.py`: range, bit
   errors, loss, latency). The relays hold a chain from the GCS to the surveyor line, and the line
   sweeps the forest north-south.
4. **Detect** (`mission/detect.py`). Each surveyor finds ArUco markers in its own camera and locates
   them on the ground. The report (id, position, images, relaying drones) is relayed to the GCS and
   acknowledged.
5. **Recall.**
   - The line stops at a turn before the battery limit.
   - The drones fly home on tracks 30 m beside the drones still waiting, each merging behind the
     one before.
   - They land in a stack: each comes down under a floor that keeps R_SAFE + 7 m above a drone
     still landing nearby.
6. **Two sorties.** Every drone swaps its battery on its pad. Sortie 2's line starts so that its
   first turn comes just after 1,800 s, when the last site appears, and one pass later the whole
   forest has been swept again.
7. **Control panel** (`mission/panel/`). A web page showing all of this live.

Results and their evidence: [evidence/EVIDENCE.md](evidence/EVIDENCE.md) (every number with its run), [evidence/speed_justification.md](evidence/speed_justification.md), camera run B's record in [evidence/camera_run_B_613/](evidence/camera_run_B_613/). The in-flight battery-swap mission: [inflight/README.md](inflight/README.md).

## Docker image (optional)

`Dockerfile` adds our code and the kit's built plugins to the organisers' image:

```bash
docker build -t mpstme-skyquest-uavx .
docker run --rm -it --gpus all -e NVIDIA_DRIVER_CAPABILITIES=all -e LIBGL_ALWAYS_SOFTWARE=0 \
    --network host mpstme-skyquest-uavx bash     # then the "by hand" commands above
```
