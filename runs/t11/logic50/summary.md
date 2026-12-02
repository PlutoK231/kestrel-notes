# T11 Review 1 item 4b: conductor logic-only, 1 km world, Dev 1's 15-working layout at 50 m

Work 50 m, layers 26 / 74; 10 lanes 94 m apart (spacing <= 0.95 R_COMM, without the 85 m rule) + 5 column relays on one height; rectangle fence; 9 spares on 24 pads.

Command: `python -m mission.tools.t10_conductor_fast --seed N --set layers.work_m=50 "layers.transit_m=[26,74]" planner.spacing_margin=0.95 conductor.column_alt_layer=off`

| seed | closest pair m | breach samples | radio cut samples | fence out | flights over 1,050 s | longest sortie s | jobs | handovers done | jobs late | cert_lost | all landed | tick p99 ms |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 1 | 24.0 | 0 | 0 | 0 | 23 | 3400 | 30 | 20 | 5 | 0 | no | 185.8 |
| 2 | 24.0 | 0 | 0 | 0 | 21 | 3376 | 29 | 18 | 4 | 0 | no | 191.8 |
| 3 | 24.02 | 0 | 0 | 0 | 20 | 3424 | 26 | 16 | 1 | 0 | no | 271.1 |
| 4 | 8.71 | 50 | 0 | 0 | 22 | 3424 | 29 | 19 | 5 | 2 | no | 185.9 |
| 5 | 24.0 | 0 | 0 | 0 | 22 | 3352 | 30 | 21 | 6 | 0 | no | 164.2 |
| 6 | 24.0 | 0 | 0 | 0 | 23 | 3424 | 26 | 17 | 5 | 0 | no | 220.4 |
| 7 | 24.01 | 0 | 0 | 0 | 19 | 3424 | 27 | 17 | 2 | 0 | no | 238.0 |
| 8 | 24.0 | 0 | 0 | 0 | 22 | 3352 | 30 | 22 | 6 | 0 | no | 149.6 |
