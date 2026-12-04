# inf_cam14: in-flight mission, real simulator, 4K cameras (FINAL)

- **Commit:** `392c9292` (every fix to T12-65, own ROS domain). **Seed:** 2.
- **Started** 3 Dec 23:28 UTC; ended itself on "all markers reported" at 1,885.8 s, brought everyone home
  and closed by itself, 4 Dec 17:17 UTC.
- **Verdict (`analysis/verdict.py`, organisers' limits, kit's 10 Hz log): FAIL on A4.**

| Limit | Result |
|---|---|
| A1 separation (20 m) | pass: closest pair 23.19 m (4k_17 / nocam_4 at 1,752.4 s), 0 s under R_SAFE |
| A2 connectivity | pass: no airborne drone without a path to the GCS |
| A3 geofence | pass: no exit |
| A4 battery (1,200 s) | FAIL: 4 flights of 95 over the limit: 1,225.2 (4k_16), 1,286.9 (4k_17), 1,400.5 (4k_4) and 1,409.6 s (relay nocam_5) |
| A5 markers | pass: 10 of 10, all with image, none late; slowest 1.32 s; no false ids |
| A6 commanded speed (15 m/s) | pass: 14.32 m/s commanded; kit's 1 s peak 14.53 m/s |

**Closest pair** 23.19 m. **Markers** 10 of 10. **Flights over T_MAX:** four.

What it showed: 51 take-offs, 33 in-flight handovers, no agent failure, no drone lost, no foreign camera
image (179 detections, all its own). The two worst overruns are drones that waited for their turn in
the end-of-mission recall (the relays are recalled last).
