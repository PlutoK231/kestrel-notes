# T9 timing feedback: every phase flown against the plan, why, and what the planner must absorb

276 jobs from 10 plain runs (b032). Extra = flown - planned (s); positive = slower than the plan. Causes: the drones' own waits inside that phase (s, or a count).

| phase | jobs | extra median | extra p75 | extra p90 | extra max | share > 2 s | main causes (total) | planner setting |
|---|---|---|---|---|---|---|---|---|
| send | 276 | 0.1 | 0.3 | 1.0 | 55.4 | 7 % | spare repair:swapping 13; spare swapping 10; spare repair:on_station 9; spare repair:ready 8 | (a consequence: the spare was not ready - see its previous job's home + swap) |
| pad_wait | 265 | 11.4 | 47.1 | 97.5 | 218.4 | 100 % | pad/column wait before take-off 7452; take-off claim lost 53 | swaps.takeoff_overhead_s |
| climb_out | 196 | -7.3 | -2.8 | -2.4 | 1783.6 | 10 % | left the climb's top late 5693; pad/column wait before take-off 4521; ride started late 4107; safety hold 292 | swaps.takeoff_overhead_s |
| ride | 189 | 1.2 | 29.2 | 49.2 | 229.0 | 48 % | ride started late 2811; radio leash hold 256; safety hold 207; out-queue pause behind a rider 135 | swaps.ride_slack_s |
| in_place | 260 | 10.1 | 46.1 | 95.8 | 258.3 | 99 % | safety hold 124; radio leash hold 62 | (beside the worker: rides that arrive late shorten the wait at 45 m) |
| handover | 258 | -0.7 | 24.1 | 77.9 | 224.2 | 40 % | - | (the sum of the phases before it) |
| home | 230 | 18.0 | 45.1 | 92.5 | 310.4 | 93 % | pad approach wait 1264; safety hold 1182; home queue for the corridor mouth 242; radio leash hold 191 | swaps.timing.home_extra_s |
| swap | 230 | -30.0 | -29.9 | -29.9 | -29.7 | 0 % | - | mission.swap_s |

## Where the trip home's time goes (T9 Review 9 item 5; s, by the relieved drone's states)

| stage | trips | median | p90 | max | total |
|---|---|---|---|---|---|
| climb out | 230 | 12.0 | 12.9 | 166.8 | 3022 |
| ride home | 150 | 73.7 | 178.2 | 346.3 | 13937 |
| corridor | 230 | 21.1 | 36.4 | 68.3 | 5529 |
| pad approach | 230 | 19.4 | 42.8 | 110.6 | 5713 |
| descent + land | 230 | 27.2 | 29.5 | 38.2 | 6349 |
| other | 230 | 0.0 | 0.0 | 0.1 | 0 |
| **whole trip** | 230 | 148.4 | 215.8 | 424.6 | 34703 |

## What the next planner must absorb (p90 of the extra time, D60 a)

- **pad_wait: swaps.takeoff_overhead_s +97.5 s** - add the p90 pad wait to the take-off overhead.
- **ride: swaps.ride_slack_s +49.2 s** - a ride starting up to this late still catches its pass.
- **home: swaps.timing.home_extra_s +92.5 s** - the tired drone lands this much later than its modelled trip: its next job's spare is ready later.

## The 15 latest handovers, phase by phase

| run | job | kind pos | send late (why) | pad wait | climb/corridor extra | ride extra | handover late | home extra (causes) |
|---|---|---|---|---|---|---|---|---|
| b032/s8 | 21 | surveyor 0 | 0.7 (-) | 47.9 | -13.9 | 229.0 | 224.2 | None (-) |
| b032/s5 | 26 | surveyor 7 | 53.6 (on_station, repair:on_station) | 165.4 | -36.3 | None | 198.7 | None (-) |
| b032/s2 | 18 | relay 0 | 0.0 (-) | 218.4 | None | None | 184.9 | 50.4 (pad approach wait 36) |
| b032/s7 | 26 | surveyor 7 | 53.1 (on_station, repair:on_station) | 90.2 | -7.9 | None | 147.8 | None (-) |
| b032/s11 | 26 | surveyor 7 | 53.4 (in_place, repair:in_place) | 93.9 | -15.8 | None | 147.4 | None (-) |
| b032/s10 | 13 | surveyor 8 | 0.5 (-) | 126.8 | -15.1 | 48.2 | 135.9 | 39.4 (radio leash hold 1) |
| b032/s6 | 26 | surveyor 7 | 53.0 (on_station, repair:on_station) | 89.4 | -16.6 | None | 132.1 | None (-) |
| b032/s2 | 21 | surveyor 0 | 53.4 (swapping) | 56.1 | -14.1 | 61.4 | 131.1 | None (-) |
| b032/s3 | 26 | surveyor 7 | 53.2 (on_station, repair:on_station) | 48.2 | -13.2 | None | 127.3 | None (-) |
| b032/s2 | 26 | surveyor 7 | 53.3 (on_station, repair:on_station) | 78.1 | -15.8 | None | 127.2 | None (-) |
| b032/s1 | 26 | surveyor 7 | 53.3 (on_station, repair:on_station) | 10.5 | -11.0 | None | 126.5 | None (-) |
| b032/s10 | 18 | relay 0 | 0.2 (-) | 135.3 | None | None | 110.9 | 116.8 (pad approach wait 83, safety hold 4) |
| b032/s10 | 22 | surveyor 2 | 53.1 (job_out, repair:riding_out) | 71.3 | -18.4 | 52.3 | 105.6 | None (-) |
| b032/s8 | 18 | relay 0 | 0.0 (-) | 124.9 | None | None | 101.7 | 21.6 (pad approach wait 12) |
| b032/s3 | 24 | surveyor 1 | 0.0 (-) | 114.7 | -15.7 | 47.1 | 98.8 | None (-) |
