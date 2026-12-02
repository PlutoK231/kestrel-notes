# T9 plan adherence: flown minus planned

59 plain runs with a plan and at least one handover (dry batches and simulator). Lateness = flown time minus the plan's time, on the run's clock (offset from the first handover). Positive = late.

## Lateness by phase (s)

| phase | samples | median | 90th | max | share > 10 s late |
|---|---|---|---|---|---|
| takeoff | 492 | 1.8 | 26.3 | 117.1 | 29 % |
| arrive | 380 | 31.1 | 53.1 | 247.5 | 84 % |
| handover | 422 | -0.9 | 69.4 | 375.4 | 36 % |
| landed | 361 | 62.6 | 2749.3 | 3438.1 | 89 % |

## Does a delay spread? Handover lateness by job number (s; simulator runs separately)

| job | kind | dry runs | dry median | dry 90th | sim |
|---|---|---|---|---|---|
| 1 | relay | 57 | -1.0 | -0.9 | 375.4, -1.0 |
| 2 | relay | 56 | -1.0 | -0.9 | -1.0 |
| 3 | relay | 49 | -1.0 | 2.1 | -1.0 |
| 4 | surveyor | 26 | 1.2 | 306.9 | -1.0 |
| 5 | relay | 34 | -1.0 | -1.0 | 238.2, -1.0 |
| 6 | surveyor | 17 | 69.4 | 196.6 | -1.0 |
| 7 | surveyor | 21 | 25.1 | 66.8 | 145.2, 25.1 |
| 8 | surveyor | 16 | 54.9 | 105.1 | -1.0 |
| 9 | surveyor | 16 | 26.6 | 29.5 | 26.5 |
| 10 | surveyor | 13 | 28.1 | 52.1 | 30.3 |
| 11 | surveyor | 11 | 29.4 | 34.3 | 29.5 |
| 12 | surveyor | 12 | 30.1 | 43.3 | 29.9 |
| 13 | surveyor | 11 | 32.1 | 36.6 | 80.8 |
| 14 | surveyor | 8 | 19.9 | 364.7 | 158.1 |
| 15 | relay | 8 | -0.9 | 117.9 | -1.0 |
| 16 | surveyor | 6 | 136.2 | 241.3 | 30.2 |
| 17 | relay | 8 | -6.8 | 6.5 | -11.1 |
| 18 | relay | 5 | -0.9 | 255.6 | -1.0 |
| 19 | relay | 6 | 55.5 | 56.5 | - |
| 20 | surveyor | 6 | 12.1 | 21.1 | - |
| 21 | surveyor | 4 | 104.0 | 104.1 | - |
| 22 | surveyor | 5 | -12.9 | 6.1 | - |
| 23 | surveyor | 3 | 9.4 | 99.4 | - |
| 24 | surveyor | 1 | -1.0 | -1.0 | - |
| 25 | surveyor | 1 | 15.5 | 15.5 | - |
| 26 | surveyor | 1 | 18.4 | 18.4 | - |

## What the drones waited for (all plain runs)

| wait | times | total s | median s | 90th s | longest s |
|---|---|---|---|---|---|
| take-off wait (pad / column) | 262 | 45533 | 5.8 | 26.4 | 3285.0 |
| relay spare side wait | 1349 | 12710 | 10.4 | 30.0 | 47.7 |
| safety hold | 2062 | 8023 | 1.7 | 6.7 | 329.4 |
| approach wait (pad) | 155 | 4537 | 8.3 | 89.2 | 439.4 |
| relieved relay climb wait | 82 | 862 | 8.3 | 20.0 | 20.2 |
| spare waits for its plan time | 137 | 518 | 3.9 | 5.8 | 6.4 |

## GCS re-timings and repairs (why a job was moved)

| why | re-timed | repaired |
|---|---|---|
| riding_out | 20 | 51 |
| swapping | 23 | 33 |
| sweeping | 30 | 12 |
| job_out | 8 | 10 |
| on_station | 9 | 8 |
| descending_in | 2 | 12 |
| in_place | 9 | 2 |
| pad_approach | 7 | 3 |
| ground | 6 | 2 |
| ready | 3 | 5 |
| landing | 3 | 5 |
| home_corridor | 7 | 0 |
| taking_off | 4 | 3 |
| waiting_45 | 0 | 5 |
| outbound | 5 | 0 |
| riding_home | 1 | 1 |
