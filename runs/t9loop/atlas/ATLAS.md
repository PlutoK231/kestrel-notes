# T9 failure atlas

Every valid T9 run with telemetry: 13 (12 plain dry, 0 dry failure cases, 1 simulator). Breach episodes from analysis/breach_tag.py (COMMAND = our own setpoints were inside R_SAFE + buffer in the 10 s before the closest moment; PHYSICS = the drones drifted inside). Zones: pads x < -345; corridor -345..-262; west edge (relay 3 beside lane 0, x -262..-200); line x > -200; turn end |y| > 190.

**Runs with at least one breach: 9 of 13; breach episodes: 20 (12 COMMAND, 8 PHYSICS).**

## First breach of each run (the root, before any cascade)

| zone | COMMAND | PHYSICS | total |
|---|---|---|---|
| west edge: relay 3 / lane 0 corner | 6 | 0 | 6 |
| corridor (V, before the forest edge) | 0 | 3 | 3 |

## Later breaches (mostly cascade)

| zone | COMMAND | PHYSICS | total |
|---|---|---|---|
| corridor (V, before the forest edge) | 2 | 2 | 4 |
| line (turn end) | 0 | 3 | 3 |
| pads | 2 | 0 | 2 |
| west edge: relay 3 / lane 0 corner | 2 | 0 | 2 |

## First breaches by zone and what the two drones were doing

| zone | states | tag | runs | closest (m) |
|---|---|---|---|---|
| west edge: relay 3 / lane 0 corner | riding_out + riding_out | COMMAND | 3 | 17.86 |
| corridor (V, before the forest edge) | failed + landing | PHYSICS | 2 | 5.34 |
| corridor (V, before the forest edge) | landed + landing | PHYSICS | 1 | 5.47 |
| west edge: relay 3 / lane 0 corner | leaving + riding_out | COMMAND | 1 | 18.66 |
| west edge: relay 3 / lane 0 corner | riding_home + riding_home | COMMAND | 1 | 19.45 |
| west edge: relay 3 / lane 0 corner | relieved + riding_out | COMMAND | 1 | 17.21 |

## When the first breach comes

Sim time of the first breach: earliest 682 s, quarter 1626 s, median 1832 s, three quarters 4202 s, latest 4203 s. Handovers done before it: median 23 (of ~32 planned).

## Long safety holds (>= 5 s: where runs leave their plan)

173 holds of 5 s or more in 13 runs. By the holding drone's state:

| state of the drone that held | holds >= 5 s | total held (s) |
|---|---|---|
| at_gate | 38 | 1882 |
| home_corridor | 31 | 706 |
| outbound | 22 | 289 |
| riding_out | 21 | 702 |
| relieved | 17 | 943 |
| on_station | 10 | 134 |
| riding_home | 9 | 68 |
| leaving | 6 | 75 |
| to_pad | 5 | 95 |
| descending_in | 4 | 55 |
| job_out | 4 | 394 |
| sweeping | 2 | 18 |

## Corridor (geofence) exits

3 exits in 2 runs (largest 0.4 m outside).

| zone | exits |
|---|---|
| corridor (V, before the forest edge) | 2 |
| west edge: relay 3 / lane 0 corner | 1 |

## Per batch

| batch | runs | with breach | median first breach (s) | median handovers before it | COMMAND / PHYSICS | fence exits |
|---|---|---|---|---|---|---|
| b022/plain | 12 | 8 | 1843 | 24 | 8 / 8 | 1 |
| sim | 1 | 1 | 682 | 3 | 4 / 0 | 2 |
