# In-flight battery-swap mission (experimental mode)

**Status on 4 Dec 2026 (after the deadline): first PASS on the real simulator (seed 3); the same code fails the battery limit on seed 2. Safe in every run. Not our entry.** Our submitted entry is the two-sortie mission (top-level README). This is our main design: the line never lands, and tired drones are relieved in mid-air by fresh ones from the pads.

## How it works
- A live central planner at the GCS (the "conductor", `mission/conductor/`) plans every drone's path as a time-indexed track and streams the next part of it to each drone once a second. It never changes a track already sent.
- Every lift, handover, descent and recall is granted only after one check against all other tracks: R_SAFE + margin, the geofence, a radio path for every hop, a free pad and enough battery.
- Each drone follows its track with position, speed and acceleration feed-forward. Its last-resort brake fires only if stopping keeps it further from another drone than flying on.
- 30 drones: 11 lanes and 6 relays at work, 13 spares cycling through 30 pads; 20 carry the 4K camera.

## Run it
```bash
tools/demo.sh 3 --entry inflight_1km
```
(The `--entry` option was added to `tools/demo.sh` after the deadline; the submitted commit cannot run this mode from `demo.sh`.)

## Results after the deadline (POST-DEADLINE, 3-4 Dec 2026)

Real simulator, 30 drones, 4K cameras, judged by `analysis/verdict.py` against the organisers' limits on the kit's 10 Hz pose log. Code: this branch (`post-deadline`) from the commit that added this section (every fix below).

| Run | Seed | Verdict | A1 closest pair | A4 battery (1,200 s) | A5 markers | Handovers in the air |
|---|---|---|---|---|---|---|
| [`inf_cam13`](runs/inf_cam13/) | 3 | **PASS** (warnings W1, W3, W4) | 23.63 m | 91 flights, longest 1,168.2 s | 10 of 10, slowest 4.07 s | 34 |
| [`inf_cam14`](runs/inf_cam14/) | 2 | **FAIL on A4 only** | 23.19 m | 4 of 95 flights over (1,225 to 1,410 s) | 10 of 10, slowest 1.32 s | 33 |

In both: connectivity 100 %, no geofence exit, commanded speed at most 14.32 m/s, no drone lost. **One passing seed of two, so not yet a passing mission.** The margins in the pass are thin: 32 s of battery and 3.6 m of separation.

**What still fails (A4):** at the mission end the places are recalled one after another, and the relays come home last; the drones that wait for their turn run past T_MAX (1,410 s and 1,401 s in `inf_cam14`). Lane reliefs near 1,200 s add the rest. This is the next design problem; it is not fixed.

**Fixes made after the deadline (all on this branch, `post-deadline`):**

| Fix | Fault seen in a real-simulator run | Effect |
|---|---|---|
| Planned end never earlier than the last site + one cycle; the planned end closes the mission | The fleet was recalled 260 s early, before the last site appeared (a marker missed) | Confirmed: runs end on their own |
| Turn points planned for the 4K image (16:9) | The outer ~14 m at the north and south edges was never seen (a marker missed) | Confirmed: the north-edge marker reported 17 s after it appeared |
| A radio message is never handed straight back to the node it came from | Two drones passed a marker report back and forth for 28 s | No late report since |
| No take-off command while the autopilot's automatic disarm may fire | A run ended at 650 s on a failed take-off | Not seen since |
| Camera clock offset clamped to ±0.1 s | Report positions about 25 m ahead in a moving sweep (also the two-sortie entry) | Unit-tested |
| Test rig: each simulator run on its own ROS 2 domain | Two runs on one machine exchanged camera images | 0 foreign images in 335 detections (cannot happen in a single-simulator evaluation) |

Earlier real-simulator runs of partly fixed code (2-3 Dec) each failed A4 and/or A5 for the faults above; their results are in our team's records.
