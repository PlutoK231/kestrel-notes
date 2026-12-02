# T12 evidence for the technical report

**Owner of this file:** Dev 3. **Written:** 2 Dec 2026, from 02:30 UTC (08:00 IST); runs still flying are marked *running* and filled in when they end.
**Rule (T12 Review 7):** one table per claim; every number names its commit and its run or file; nothing here that a run did not show. Where the only source is a developer's report (no committed table or log), the row says **"reported"** and where.

How to read a source:
- a commit is a `task/T11` commit unless another branch is named;
- `runs/t12/...` is a file in the repo; `/root/uavx-local-runs/...` is a run folder on Dev 3's node (not in git: rule 9); "Dev 2's node" / "Dev 1's node" the same on theirs;
- T12.md / T11.md are `docs/results/` on `task/T11`.

---

## 0. Verdicts (`analysis/verdict.py`, the organisers' absolute limits)

A run **PASSES** if it meets every absolute limit: **A1** R_SAFE in 3D between airborne drones (kit 10 Hz poses); **A2** a radio path to the GCS for every airborne drone, hops <= R_COMM (kit poses); **A3** geofence; **A4** no flight over T_MAX_BATTERY (kit poses); **A5** every marker reported with an image, each at the GCS within 10 s of detection; **A6** nothing commanded above the declared cap. Our stricter checks are warnings: **W1** under R_SAFE + 4 m; **W2** the 5.5 m landed-to-parked rule; **W3** over 0.9 x T_MAX; **W4** landing over 1 m off its pad; **W5** kit speed peak over 15 m/s; **W6** our sweep-after-the-last-marker check. Settings: `analysis/verdict.yaml`; R_SAFE / R_COMM / T_MAX from each run's own summary.json.

| Run | Commit | Verdict | A1 closest m | A4 longest flight s | A5 markers (worst s) | A6 commanded / kit peak 1 s | Verdict file |
|---|---|---|---|---|---|---|---|
| T8 camera mission (500 m, seed 613) | `t8-mission-freeze` | **PASS with 1 warning: W1** | 23.6 | 984.0 | 10 of 10 (1.3) | 10.0 / 10.77 (cap 10) | ``verdicts.zip`: t8_cam613.json` |
| `pass_s2` (1 km, camera-off, seed 2) | `81cef6b7` | **PASS with 2 warnings: W1, W5** | 20.73 | 1,013.3 | n/a | 14.0 / 15.97 | `verdicts.zip`: pass_s2_81cef6b7.json |
| `pass_s1` (1 km, camera-off, seed 1) | `81cef6b7` | **PASS with 3 warnings: W1, W2, W5** | 20.28 | 1,005.8 | n/a | 14.0 / 16.05 | `verdicts.zip`: pass_s1_81cef6b7.json |
| **Camera run A** (1 km, 4K, seed 613) | `2ccb5d9a` | **PASS with 2 warnings: W1, W5** | 20.86 | 1,003.5 | 10 of 10 (2.03) | 14.0 / 16.01 | `verdicts.zip`: camA_2ccb5d9a.json |
| **Camera run B** (1 km, 4K, seed 613, **shipped**) | `8d011810` | **FAIL: A1** (19.73 m, 1.3 s under 20 m at 1,649.6-1,650.8 s, surveyors 1 and 9, sortie 2's launch) | **19.73** | 1,010.3 | 10 of 10 (1.9) | 14.0 / 16.69 | `runs/t12/camB_613/verdict.json` (Dev 2 ran it on B's kit log) |

**Camera run B and A1, stated plainly:** on the kit's own 10 Hz pose log, surveyors `iris_gimbal_4k_1` and `iris_gimbal_4k_9` were under R_SAFE (20 m) for 13 samples (1.3 s), closest 19.73 m at 1,650.2 s, while climbing in sortie 2's stacked launch. **The shipped entry's evidence run therefore fails the organisers' separation limit once, by 0.27 m.** Every other absolute limit passes. It happened after the D81 cut-off, so it is a known limit (fixed after the submission as Dev 2's T13-1). Camera run A (`2ccb5d9a`, the commit before) passed A1 at 20.86 m.

**Report positions with 4K cameras (both A and B), a known limit:** ids and images are right (A5 passes) but sortie 2's reports are 22-31 m ahead along the sweep (A: worst 31.5 m; B: 24-25 m). Cause: the camera-clock offset settles at about -2.5 s on 4K drones (the detector backlog enters it), so the pose is read about 2.5 s late. The 640 px cameras of T8 are within 0.4 m.

**Videos** (`analysis/t8_make_video`; every caption names the run and the commit):
- Camera run A, `2ccb5d9a`: `/root/uavx-local-runs/video/demo_t12_A.mp4` (4 min 15 s; storyboard `docs/video/storyboard_t12_runA.yaml`; with control-panel clips).
- Camera run B, `8d011810` (shipped): `/root/uavx-local-runs/video/demo_t12_B.mp4` (2 min 53 s; storyboard `docs/video/storyboard_t12_runB_dev3.yaml`; a segment on the A1 breach; no panel clips, as B's node had no recorder).

Notes: the T8 report time here (1.3 s) is from the first detection frame, as A5 says; T8's own card said 1.10 s, measured from confirmation. `pass_s1`'s landed-to-parked distance is 5.49 m in the verdict (a drone counts as airborne above 2 m; the lander was 2.1 m up) and 5.56 m in `t7r2_kit_check`: a warning either way. A2 counts parked drones as radio relays (`relay_through_parked: true`, as our radio model; `false` is a setting).

---

## 1. The 500 m fallback entry: T8's camera mission (real simulator, cameras on)

Commit `94e73e6d` on `task/T8` (mission code at tag `t8-mission-freeze`; `git diff t8-mission-freeze -- mission ':!mission/panel'` empty). Seed 613, 14 drones (9 surveyors, 4 relays, 1 spare), shipped 640 × 480 camera at 20 m, two sorties. Run `runs/mpstme_skyquest_T8_cam_20261201T130113Z` on Dev 3's node; results branch `batch/t8-final-cam-gpu-20261201-1259` (`runs/batch_t8-final-cam-gpu-20261201-1259/cam_s613/`).

| Quantity | Value | Source file in the results branch |
|---|---|---|
| All checks (our logs and the kit's 10 Hz poses) | PASS | `check_t7r2.txt`, `check_t7r2_kit.txt` |
| Markers reported / false | 10 of 10 / 0 | `t6b_score.json` |
| Worst detection-to-GCS time | 1.10 s | `SUMMARY.md` |
| Marker position error | 0.07-0.36 m | `t6b_score.json` |
| Closest airborne pair | 23.79 m (ours), 23.60 m (kit 10 Hz) | `check_t7r2.txt`, `check_t7r2_kit.txt` |
| Longest sortie / limit | 1,007 s / 1,080 s; lowest battery 17.95 % | `check_t7r2.txt` |
| Connectivity | 100 % for every drone | `check_t7r2_kit.txt` |
| Landings within 1 m of the pad | 26 of 26 | `check_t7r2_kit.txt` |
| Commanded speed / kit-log peak | 10.0 m/s / 11.05 m/s over 0.1 s, 10.77 over 1 s | `check_t7r2_kit.txt` |
| Sweeps | sortie 1 454-526 s; sortie 2 1,798-1,866 s, ended on the 10th report | `check_t7r2.txt` |
| Real-time factor | 0.146 (whole run), 0.10-0.25 during it | `SUMMARY.md`, panel |
| Video | `runs/video_fix/demo_613.mp4` on Dev 3's node (4 min 42 s, 1080p); storyboard `docs/video/storyboard_t8_613.yaml` | T12.md part C |

Also on `task/T8`: the six lab cases on the real simulator, camera-free drone, all PASS (seeds 501, 503, 504, 505, 507, 508; T8.md top).

---

## 2. 1 km two-sortie mission: the shipped commit on the fake autopilot

Commit **`8d011810`** (shipped, Review 7). 18 drones (11 surveyors at 50 m, 6 column relays, 1 spare), shipped 24 pads, transit 14 m/s, re-fitted fake autopilot (`c7aa8f75`). Batch run by Dev 2 alone on its node.

| Seed | Closest pair m | Fence | Radio | Over 1,080 s | Longest sortie s | Sweep s1 / s2 s | All landed | Check | Radio ticks / sim s (min) |
|---|---|---|---|---|---|---|---|---|---|
| 1 | 24.0 | 0 | 100 % | 0 | 1,021.9 | 152 / 153 | yes | pass | 17.9 |
| 2 | 22.64 | 0 | 100 % | 0 | 1,019.5 | 152 / 152 | yes | pass | 15.6 |
| 3 | 23.66 | 0 | 100 % | 0 | 1,021.8 | 152 / 152 | yes | pass | 18.7 |
| 4 | 23.05 | 0 | 100 % | 0 | 1,031.0 | 153 / 152 | yes | pass | 16.2 |
| 5 | 24.0 | 0 | 100 % | 0 | 1,013.9 | 152 / 152 | yes | pass | 17.0 |
| 6 | 24.0 | 0 | 100 % | 0 | 1,016.6 | 152 / 152 | yes | pass | 15.5 |
| 7 | 23.54 | 0 | 100 % | 0 | 1,016.2 | 152 / 152 | yes | pass | 13.9 |
| 8 | 23.3 | 0 | 100 % | 0 | 1,014.3 | 152 / 152 | yes | pass | 18.9 |

Sources: `runs/t12/T12two_8d011810_14.md`, `runs/t12/REPLAY_T12two_8d011810_14.md`. **Replay library: 374 old failures gone, 0 remain, 0 new.** A run under 12 radio ticks per sim second counts as starved and invalid (T12-40); none here.

The launch fix in it (Dev 3, `716a989c` = `b6605cb7`) was accepted on a paired test, one arm after the other, 2x, 14 reserved cores (Dev 3's node; `/root/uavx-local-runs/pair_*.log`):

| Arm | Seeds passing | Replay | Note |
|---|---|---|---|
| base `2ccb5d9a` | 7 of 8 | 319 gone / 31 remain / 2 new | seed 6: a surveyor overtook its radio bridge in sortie 2's launch, LOST, stall (fixed later as T12-41) |
| fix `b6605cb7` | 8 of 8 | 350 gone / 0 remain / 0 new | |

The same fix's earlier batches on a busy machine (3 and 6 of 8) were mostly starved; one valid failure of the fix arm in a seed-1 A/B (relays 12 / 16 at 19.95 m in sortie 1's recall, `AB1_cam2_r1`) is in T12.md's findings table.

---

## 3. Failure set (fake autopilot), latest committed table per case

The newest committed table is for **`9fcf99bd`** (pushed with `7985f0f1`, 1 Dec 20:25 UTC; seed 1 unless a seed 2 row exists). It is older than the shipped `8d011810`. **No failure-set table for `8d011810` or `2ccb5d9a` is in the repo.**

| Case | Seed | Radio cut s | Closest m | Swept after 1,800 s | All landed | Over battery | Check |
|---|---|---|---|---|---|---|---|
| c01 relay killed mid-line | 1 | 0 | 20.03 | yes | yes | 0 | PASS |
| c02 relay killed at a turn | 1 | 26,604 | 23.13 | no | yes | 15 | FAIL |
| c03 surveyor killed mid-line | 1 | 283.8 | 23.75 | yes | yes | 0 | PASS |
| c04 surveyor killed near the end | 1 | 0 | 24.0 | yes | yes | 0 | PASS |
| c06 silent 10 s, then back | 1 | 51.0 | 24.0 | yes | yes | 0 | FAIL (connectivity) |
| c07 GCS radio out 15 s | 1 | 258.4 | 23.9 | yes | yes | 0 | FAIL (connectivity) |
| c08 10 % packet loss | 1 | 20,082 | 22.66 | no | yes | 17 | FAIL |
| c09 BER 1e-4 | 1 | 17,802 | 23.22 | yes | yes | 17 | FAIL |
| c10 R_COMM 75 | 1 / 2 | 0 / 3.4 | 24.06 / 24.05 | no / no | no / no | 2 / 2 | FAIL / FAIL |
| c10 R_COMM 90 | 1 | 0 | 23.85 | no | no | 20 | FAIL |
| c11 T_MAX 15 | 1 | 0 | 21.98 | no | yes | 10 | FAIL |
| c12 two failures | 1 | 218.4 | 22.64 | no | yes | 2 | FAIL |

Source: `runs/t12/T12F_columns_9fcf99bd.md`. **Reported, no table in the repo:** on `2ccb5d9a` (T12.md part B and its findings rows of 1 Dec 22:25 UTC) relay mid-line, surveyor mid-line, 10 % loss, R_COMM 90 / 75 and T_MAX 15 pass on both seeds; on `773db048` relay at a turn passes seed 1 (seed 2 still stalls) and two failures land everyone with one 53 s radio gap. These cannot be checked here.

---

## 4. Degrade, don't refuse (planner, T12-33)

| Parameters | Plan the planner chooses | Unswept | Fake-autopilot result | Source |
|---|---|---|---|---|
| defaults (R_SAFE 20, R_COMM 100, T_MAX 20) | two sorties, 11 lanes, 18 drones | none | 8 of 8 (`8d011810`, section 2) | `runs/t12/T12two_8d011810_14.md` |
| T_MAX 15 | one sortie aligned to the last marker, 7 lanes, 14 drones | the east 518 m | 8 of 8 on `2ccb5d9a` (reported) | T12.md part B; Review 6 |
| R_COMM 75 | 10 lanes, 19 drones | the east 303 m | 4 of 8 on `2ccb5d9a` (reported); open: the last relays home lose the GCS for about 2 s | T12.md part B; T11.md "Open (R_COMM 75)" |

The planner prints the plan and what it leaves unswept on the timeline's first line (`PLAN:`; seen in camera run A's log: "PLAN: TWO SORTIES (both fit)").

---

## 5. Speed: 14 m/s cruise, 15 m/s cap (real autopilot, kit 10 Hz poses)

Real simulator, 3 camera-free drones, no ArduPilot limit raised, straight legs, a 90° arc and a stop. Commit `501a3c43` (tools), runs in `/root/uavx-local-runs/speed2/` (Dev 3's node); scorer `analysis/t12_speed_score.py`.

| Commanded m/s | Steady m/s | Peak over 1 s | Peak over 0.1 s | Tilt max | Tracking error p99 / worst m | Stop (planned 2.5 m/s²) |
|---|---|---|---|---|---|---|
| 10 | 9.95-9.98 | 10.9 | 11.2 | 23° | 1.9 / 1.9 | 22-24 m, 4.2-4.5 s |
| 12 | 11.95-11.98 | 13.2 | 13.5 | 24° | 3.7 / 3.8 | 32-35 m, 5.1-5.2 s |
| 14 | 13.93-13.99 | 15.1 | 15.3 | 24° | 3.0 / 3.0 | 45-48 m, 6.0-6.3 s |
| 15 | 14.92-14.97 | 16.2 | 16.4 | 24° | 5.1 / 5.8 | 53-56 m, 6.5 s |
| 18 | 17.83-17.94 | 19.8 | 20.1 | 23° | 45.7 worst | 85-112 m |

One flight per speed per drone, no wind, no other traffic. **The 18 m/s row fails: the drone falls up to 46 m behind its path.**

**Hardest stop** (the governor's brake, real autopilot, 3 drones per row; `/root/uavx-local-runs/stop3/`, scorer `analysis/t12_stop_score.py`, tool commit `3f768e17`):

| From | Brake cap | Stop distance per drone | Time | Mean deceleration |
|---|---|---|---|---|
| 10 m/s | 2.5 m/s² | 18.9, 19.4, 19.1 m | 3.1-3.2 s | 3.1-3.2 m/s² |
| 14 m/s | 2.5 m/s² | 35.7, 37.2, 44.1 m | 4.6-5.4 s | 2.6-3.1 m/s² |
| 14 m/s | 4.0 m/s² | 26.4, 26.9, 28.3 m | 2.7-2.9 s | 4.9-5.2 m/s² |
| 14 m/s | 5.3 m/s² | 26.6, 26.4, 28.0 m | 2.7-2.8 s | 5.0-5.3 m/s² |

**Climb:** a 5 m/s climb is tracked 5-7 m late; a climb reversed at once into a descent overshot its top by 3.4-4.2 m (speed test, all rounds).

**Fake autopilot re-fit** (`c7aa8f75`): `chase_speed_mps` 12 → 22; with 12 every 14 m/s fake run lagged 26-49 m and needed 77 m to stop. Every fake run at 14 m/s before `c7aa8f75` is invalid. Comparison table: T12.md part C.

---

## 6. Camera and altitude (1 km world)

Dev 1, T11 part A item 3, scored against the kit's ground truth after the runs. Source: T11.md top; `docs/results/t11/camera_score_4k.json`, `docs/results/t11/camera_score_shipped.json`.

| Altitude | Camera | Real opportunities | Found | Rate | Every opportunity found out to |
|---|---|---|---|---|---|
| 30 m | 4K | 91 | 78 | 85.7 % | 0 m |
| 35 m | 4K | 90 | 86 | 95.6 % | 0.2 m |
| 40 m | 4K | 80 | 79 | 98.8 % | 17.8 m |
| 45 m | 4K | 82 | 79 | 96.3 % | 34.2 m |
| **50 m** | **4K** | **92** | **92** | **100 %** | **75.8 m** |
| 55 m | 4K | 92 | 92 | 100 % | 83.5 m |
| 60 m | 4K | 84 | 81 | 96.4 % | 63.8 m |
| 25 m | shipped 640 × 480 | 96 | | 31 % | |
| 30 m | shipped 640 × 480 | 91 | | 2 % | |

Those flights used the detector's threshold windows scaled for 3,840 px (19 / 139 / 60, T11-A1) in the test tool only. The mission itself scales them with the image width since `b66b8b89` / `d619b837` (unit test `mission/tests/test_t12_cam4k.py`); before that the package would have flown 640-pixel windows on the 4K camera (findings, 1 Dec 20:52).

---

## 7. Real-simulator runs of the 1 km two-sortie mission

| Run | Commit | Cameras | Seed | What happened | Source |
|---|---|---|---|---|---|
| **Camera run B** | **`8d011810` (shipped)** | 4K on 11 surveyors | 613 | whole mission, uninterrupted, 0 live stops, ended at 2,403.9 s. **Verdict FAIL: A1 only** (19.73 m, 1.3 s, sortie 2's launch, 1,650 s); 10 of 10 markers, 0.6-1.9 s; longest flight 1,010 s; 34 of 34 landings on the pad | `runs/t12/camB_613/` (Dev 2) |
| **Camera run A** | `2ccb5d9a` | 4K on 11 surveyors | 613 | whole mission, uninterrupted, 0 live stops, ended at 2,390 s. **Verdict PASS with 2 warnings (W1, W5)**; closest 20.86 m; 10 of 10 markers, worst 2.03 s; mission ended on the 10th report at 1,812.7 s; every `t7r2_kit_check` item PASS | `verdicts.zip`: camA_2ccb5d9a.json |
| Fresh-README camera run | `1993eaa8` (= `2ccb5d9a`'s two-sortie code) | 4K | 613 | stopped after sortie 1 to free the GPU (a test, not evidence): 0 breaches; 16 of 17 landed by 828 s; 3 markers, 0.57-0.93 s | reported, T12.md part B |
| Camera run (first) | `b66b8b89` | 4K | 613 | stopped itself at 173 s: 19.97 m in the launch (release at the top of a climb overshoot); cause fixed as T12-C14 | T12.md part C, live stops |
| `pass_s2` | `81cef6b7` | off | 2 | **PASS on every check, our logs and the kit's true positions** (whole mission, uninterrupted): closest pair 20.75 m (kit; 20.73 m at 10 Hz, launch 115 s); landed-to-parked 5.92 m; longest sortie 1,024 s of 1,080 s; radio 100 %; fence and pads clean; 34 of 34 landings within 1 m; sweep after the last marker 1,775-1,826 s; commanded at most 14.0 m/s, **kit peak 15.97 m/s over 1 s** (16.58 over 0.1 s) | `/root/uavx-local-runs/pass_s2/checks.txt` |
| `pass_s1` | `81cef6b7` | off | 1 | whole mission, uninterrupted. **FAIL on "ended" only**, because our own monitor logged a landed drone 5.47 m from one parked on the next pad (5.5 m rule, 2,451.7 s: LAND drifted 0.9 m); **the kit's true positions give 5.56 m and pass every check**. Closest airborne pair 20.4 m (kit; 20.28 m at 10 Hz, sortie-2 launch 1,571 s); longest sortie 1,016 s; radio 100 %; 34 of 34 landings within 1 m; sweep after the last marker 1,773-1,824 s; **kit peak 16.05 m/s over 1 s** (16.68 over 0.1 s) | `/root/uavx-local-runs/pass_s1/checks.txt` |
| `two1_s1` | `d567fedb` | off | 1 | launch stalled 117-630 s (a climb overshoot commanded down at 1 mm/s); fixed by Dev 2 as T12-25 (`e53f622b`); run stopped by Dev 3 at about 1,200 s | T12.md part C |
| `two2_s1`, `two2_s2` | `42ceabae` | off | 1, 2 | launch with the stall fix: line forming at about 187 s (against 810 s); sortie 1 flown, all down by 1,047 and 1,055 s; stopped in the pad swap (Review 5), not scored | T12.md part C |

`81cef6b7` is older than the shipped `8d011810` (it lacks the launch fix and T12-37 to T12-41). Final verdicts of A and B: section 0.

**Speed in these missions:** commanded at most 14.0 m/s, but the kit's log shows **15.97 and 16.05 m/s over 1 s** on the trips home (`to_pad`), above the 15 m/s cap. The speed test alone gave 15.1 m/s at 14. D74 caps what is commanded; the report must state these peaks.

---

## 8. 1 km in-flight mission (the conductor; extra mode, not shipped as proven)

30 drones (17 working, 13 spares), fake autopilot, 8 seeds per batch. Figures **recomputed by Dev 3 from each batch's `seeds.jsonl`**; commits as Dev 1's report names them.

| Batch | Commit / note | All landed | Closest pair m | Breach samples | Radio cut s | Fence s | Flights over 1,050 s (sum; per seed) | Over 1,200 s | Longest sortie s | Source |
|---|---|---|---|---|---|---|---|---|---|---|
| k56 | `9d4ed39f` + changes committed as `95f92936` | 8 of 8 | 21.92 | 0 | 0 | 0 | 17; 6,1,1,0,6,2,0,1 | 3 | 1,347 | `runs/t12/inflight_k56/` |
| k59 | the entry as packaged (20 × 4K + 10 camera-free) | 8 of 8 | 22.02 | 0 | 0 | 0 | 43; 5,6,6,4,3,7,7,5 | 7 | 1,442 | `runs/t12/inflight_k59/` |
| k66 | the entry, `6e02dd12` | 8 of 8 | 23.59 | 0 | 0 | 0 | 45; 3,8,8,8,5,6,2,5 | 13 | 1,465 | `runs/t12/inflight_k66/` |
| k67 | + T12-48 joint recall (option, off) | | | | | | 49 | 17 | | reported, T12.md part A |
| k68 | + T12-49 relay spare hands over at once (option, off) | | | | | | 50 | 17 | | reported, T12.md part A |
| k69 | west lanes approached from the east | 8 of 8 | 23.62 | 0 | 0 | 0 | 43; 3,6,8,7,6,5,4,4 | 11 | 1,373 | `runs/t12/inflight_k69/` |

**One difference:** Dev 1's report gives k69 as 44 over 1,050 s (seed 8: 5); its `seeds.jsonl` gives 43 (seed 8: 4). The file is the source here.

**Safety tests** (Dev 1; reported in T12.md part A, "what was tested, and what was not"):

| Test | Result |
|---|---|
| 8 seeds, entry as packaged (k66) | 8 of 8 landed, closest 23.6 m, fence 0, radio 100 %, 0 brakes |
| GCS loop stopped 8 s, 20 s, 13 s + 30 s; GCS radio out 15 s (1 seed each) | 0 pairs under 20 m (closest 23.9 m), radio 100 %, all landed; in the 15 s outage the brake fired 17 times |
| every lift 3 s late (k62, 8 seeds) | 0 pairs under 20 m, 0 brakes |
| every drone misses its first lift (2 seeds) | 18-24 lifts taken back; 0 pairs under 20 m; all landed |
| threaded, 0.5x | flown to 1,082 s without a breach (before the fixes: 15.7 m at 657 s) |
| threaded, 1.5x | no breach and no brake in 1,216 s (before: 3.6 m at 452 s); the launch did not get past 8 drones |
| **threaded, 3x** | **fails: 10 m at 373 s** (radio model at 3-8 of 20 ticks a second) |

Dev 1's own conclusion, quoted: "'at any speed' is not fully true, and I will not claim it." Real-simulator runs `inf_cam3` (camera) and `inf_smoke2` (camera-off) are running on Dev 1's node; not scored.

**Package 2 on the real simulator with cameras (Dev 3's L4; still running at the submission):** `3afb48ff` exactly, fresh clone, README's command `tools/demo.sh 3 --entry inflight_1km`, 30 drones (4K on 20), seed 3, `monitor_mode: evaluation`, started 07:06 UTC, 0.035-0.054 of real time.
- **0 separation breaches** to sim 895 s (12:40 UTC); relay chain built one at a time, surveyors S0-S10 on their lanes by about 780 s; 4 markers reported (ids 2, 6, 0, 8), 0.66-0.91 s from detection to the GCS.
- **The far-east radio fault happened:** from 743 s drones 13-18 fell 1-9 s behind their tracks; at 769-791 s the GCS declared **drones 16, 17 and 18 LOST** (silent 10-13 s) while our own telemetry shows all three flying, now holding still over the east (x 130-255, y -316 to -441, 50-74 m). Their tracks became keep-out tubes; the rest of the fleet carries on. Same fault as Dev 1's `inf_cam4`; fixed later as T12-58/59, **not in package 2**.
- Not stopped (package 2 is fixed at the cut-off; the owner asked for the whole run). At this speed the run ends after the deadline; results are pushed when it does.

---

## 9. Known limits of the shipped entry `8d011810` (one list)

Each is seen in a run named here; none is fixed in the package (D81).

| # | Limit | Seen in | Organisers' limit hit? |
|---|---|---|---|
| 1 | **Sortie 2 launch pair 19.73 m for 1.3 s**: a climbing surveyor next to a waiting column; the real autopilot needs about 20 m to stop a 5.9 m/s climb | camera run B (kit 10 Hz poses) | **yes, A1** (by 0.27 m) |
| 2 | **4K report positions 22-31 m ahead in a moving sweep** (camera-clock offset absorbs the detector's backlog, about -2.5 s); still-line reports within 6 m | camera runs A and B, sortie 2 | no (ids, images and times pass A5); position accuracy only |
| 3 | **Kit speed peak 15.97-16.69 m/s over 1 s** from the autopilot's overshoot; commanded at most 14.0 | A, B, `pass_s1`, `pass_s2` | no (A6 caps the command); reported |
| 4 | Landing 5.47-5.49 m from a parked drone (LAND drifted 0.9 m) against our own 5.5 m rule | `pass_s1` | no (our rule) |
| 5 | Sortie-2 launch stall (relay path crosses a neighbour's climb column), once in 8 seeds at half fake speed | fake autopilot only | no (time lost only) |
| 6 | R_COMM 75 m: 4 of 8 seeds pass; the last relays home lose the GCS for about 2 s | fake autopilot | **would hit A2** at R_COMM 75 |
| 7 | T_MAX_BATTERY 15 min: one sortie of 7 lanes, the east 518 m not swept | planner (degrade, section 4) | **would miss A5** at T_MAX 15 |
| 8 | Fair-play note: the camera's horizontal field of view is not in the manifest; read from `mission.yaml` | all camera runs | open question for the organisers |

---

## 10. Simulator speed (real-time factor) by fleet, L4

| Fleet | Cameras | Real-time factor | Source |
|---|---|---|---|
| 1 drone, 4K | 4K | 0.93 | T11.md (Dev 1) |
| 5 single-4K simulations side by side | 4K | 0.34-0.38 each | T11.md (Dev 1) |
| 14 drones, 500 m, T8 | shipped camera | 0.146 (whole run) | section 1 |
| 18 drones, 1 km, two sorties | off | 0.075 (one run, Dev 2's node); 0.06-0.19 (two to four runs side by side, Dev 3's node) | findings 1 Dec 19:10; Dev 3's panels |
| 18 drones, 1 km (11 4K + 7 camera-free) | 4K | 0.05-0.10 (camera run A), about 0.065 (Dev 1, idle on pads), 0.064 (Dev 2's fresh-README run) | camera run A's panel; T11.md; T12.md part B |
| 30 drones, 1 km, in-flight (20 4K + 10 camera-free) | 4K | about 0.04 | Review 7 (Dev 1's `inf_cam3`) |

Gazebo's single physics thread limits each simulation; several side by side share the machine and slow each other (not measured separately).
