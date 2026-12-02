# T11: conductor logic-only, 1 km world, work 30 m (layers 54 / 78), 5 column relays, rectangle fence

Command: `python -m mission.tools.t10_conductor_fast --seed N` (defaults of commit f9e6c174 + ride_scale 0.9).

| seed | closest pair m | breach samples | radio cut samples | fence out | flights over 1,050 s | longest sortie s | jobs | handovers done | jobs late | cert_lost | all landed | tick p99 ms |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 1 | 24.0 | 0 | 8 | 0 | 21 | 2802 | 34 | 20 | 2 | 0 | no | 119.4 |
| 2 | 24.0 | 0 | 5 | 0 | 24 | 3057 | 32 | 18 | 6 | 0 | no | 169.4 |
| 3 | 24.0 | 0 | 5 | 0 | 24 | 3365 | 33 | 19 | 4 | 0 | no | 156.8 |
| 4 | 24.0 | 0 | 5 | 0 | 21 | 3365 | 34 | 21 | 2 | 0 | no | 110.7 |
| 5 | 6.59 | 52 | 5 | 0 | 23 | 3365 | 30 | 16 | 4 | 3 | no | 215.8 |
| 6 | 24.0 | 0 | 0 | 0 | 25 | 3330 | 33 | 18 | 5 | 0 | no | 146.7 |
| 7 | 6.59 | 52 | 5 | 0 | 24 | 3011 | 33 | 18 | 6 | 3 | no | 212.8 |
| 8 | 6.59 | 157 | 5 | 0 | 25 | 3034 | 33 | 17 | 7 | 7 | no | 248.4 |

0 of 8 pass.
