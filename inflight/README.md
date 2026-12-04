# In-flight battery-swap mission (experimental mode)

**Status at the Stage 2 deadline (2 Dec 2026): safe in every test, not yet within the battery limit, so not our entry.** Our submitted entry is the two-sortie mission (top-level README). This is our main design: the line never lands, and tired drones are relieved in mid-air by fresh ones from the pads.

## How it works
- A live central planner at the GCS (the "conductor", `mission/conductor/`) plans every drone's path as a time-indexed track and streams the next part of it to each drone once a second. It never changes a track already sent.
- Every lift, handover, descent and recall is granted only after one check against all other tracks: R_SAFE + margin, the geofence, a radio path for every hop, a free pad and enough battery.
- Each drone follows its track with position, speed and acceleration feed-forward. Its last-resort brake fires only if stopping keeps it further from another drone than flying on.
- 30 drones: 11 lanes and 6 relays at work, 13 spares cycling through 30 pads; 20 carry the 4K camera.

## Run it
```bash
tools/demo.sh 613 --entry inflight_1km
```

## Results at the deadline
| Test | Result |
|---|---|
| Fast autopilot model, 16 seeds | every drone landed; closest pair 23.65 m; radio 100 %; no fence exit; 10 flights over T_MAX in 16 seeds (longest 1,352 s); 7 of 16 seeds meet every limit |
| GCS loop stopped 8-30 s; GCS radio out 15 s | no pair under 20 m, radio 100 %, every drone landed |
| Every lift 3 s late; every drone misses its first lift | no pair under 20 m; every drone landed |
| Real simulator, cameras, seed 1 | all 17 places filled in 580 s; 14 mid-air handovers; 8 markers reported in 0.2-3.0 s; closest pair 23.2 m; later degraded by a radio-forwarding fault (fixed after the deadline) |
| Real simulator, seed 2 | 20 take-offs, 5 markers in 0.8-2.6 s, closest 24.0 m; ended at 650 s when a take-off met the autopilot's automatic disarm (fixed after the deadline) |

Real-simulator runs of the fixed code were flying at the deadline (about 18 hours each). Their results, and the fixed code, are added to this repository after the tag `stage2-submission`, in this folder.
