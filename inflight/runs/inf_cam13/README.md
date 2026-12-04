# inf_cam13: in-flight mission, real simulator, 4K cameras (FINAL) — PASS

- **Commit:** `392c9292` (every fix to T12-65, and each run on its own ROS domain). **Seed:** 3.
- **Started** 3 Dec 23:25 UTC; ended itself on "all markers reported" at 1,862.3 s, brought everyone
  home and closed by itself ("finished: done"), 4 Dec 17:14 UTC.
- **Verdict (`analysis/verdict.py`, organisers' limits, kit's 10 Hz log): PASS** (warnings W1, W3, W4).

| Limit | Result |
|---|---|
| A1 separation (20 m) | pass: closest pair 23.63 m (4k_15 / nocam_0 at 2,384.6 s), 0 s under R_SAFE |
| A2 connectivity | pass: no airborne drone without a path to the GCS |
| A3 geofence | pass: no exit |
| A4 battery (1,200 s) | pass: 91 flights, longest 1,168.2 s (4k_8); next 1,164.2 s (relay nocam_5) |
| A5 markers | pass: 10 of 10, all with image, none late; slowest detection-to-GCS 4.07 s; no false ids |
| A6 commanded speed (15 m/s) | pass: 14.24 m/s commanded; kit's 1 s peak 14.29 m/s |

**Closest pair** 23.63 m. **Markers** 10 of 10. **Flights over T_MAX:** none.

Warnings (our stricter checks, not limits): W1 pairs under our 24 m margin (closest 23.63 m); W3 five
flights over our 1,050-1,080 s planning limit (1,113 to 1,168 s); W4 drones landed off their own pad.

What it showed: 51 take-offs, 34 in-flight handovers, no agent failure, no drone declared lost, no
foreign camera image (156 detections, all its own). Thin margins: the battery by 32 s, separation 3.6 m
above R_SAFE. The same code on seed 2 (`inf_cam14`) fails A4 with four flights over, so this is one
passing seed, not a passing mission.

Files: `summary.json`, `verdict.json`, `verdict.txt`, `checks.txt`, `conductor_log.txt`, `pois.csv`,
`detections.csv`, `images/` (three crops), `commit.txt`. Videos, rosbags and full logs stay on the node.
