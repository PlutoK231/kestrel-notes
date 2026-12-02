# T9 timing feedback: every phase flown against the plan, why, and what the planner must absorb

317 jobs from 12 plain runs (b016). Extra = flown - planned (s); positive = slower than the plan. Causes: the drones' own waits inside that phase (s, or a count).

| phase | jobs | extra median | extra p75 | extra p90 | extra max | share > 2 s | main causes (total) | planner setting |
|---|---|---|---|---|---|---|---|---|
| send | 317 | 0.0 | 0.0 | 19.3 | 371.3 | 11 % | spare riding_out 13; spare repair:swapping 12; spare repair:riding_out 12; spare sweeping 11 | (a consequence: the spare was not ready - see its previous job's home + swap) |
| pad_wait | 314 | 8.5 | 20.0 | 35.1 | 157.2 | 61 % | pad/column wait before take-off 1252; take-off claim lost 88 | swaps.takeoff_overhead_s |
| climb_out | 224 | -7.6 | -1.5 | 11.8 | 1628.2 | 14 % | left the climb's top late 4315; ride started late 3062; wait for the plan's departure time 328; safety hold 117 | swaps.takeoff_overhead_s |
| ride | 195 | 32.2 | 52.9 | 76.1 | 309.1 | 59 % | ride started late 2071; safety hold 771; out-queue pause behind a rider 457; mutual hold yield 2 | swaps.ride_slack_s |
| in_place | 270 | 9.7 | 45.2 | 80.7 | 349.9 | 91 % | safety hold 34 | (beside the worker: rides that arrive late shorten the wait at 45 m) |
| handover | 279 | -0.8 | 28.5 | 59.1 | 420.8 | 48 % | - | (the sum of the phases before it) |
| home | 226 | 27.5 | 68.9 | 143.0 | 381.2 | 100 % | pad approach wait 3669; safety hold 1006; relieved relay climb wait 43; home queue for the corridor mouth 35 | swaps.timing.home_extra_s |
| swap | 225 | 0.0 | 0.0 | 0.0 | 0.2 | 0 % | - | mission.swap_s |

## What the next planner must absorb (p90 of the extra time, D60 a)

- **pad_wait: swaps.takeoff_overhead_s +35.1 s** - add the p90 pad wait to the take-off overhead.
- **climb_out: swaps.takeoff_overhead_s +11.8 s** - add the p90 extra climb/corridor time to the take-off overhead.
- **ride: swaps.ride_slack_s +76.1 s** - a ride starting up to this late still catches its pass.
- **home: swaps.timing.home_extra_s +143.0 s** - the tired drone lands this much later than its modelled trip: its next job's spare is ready later.

## The 15 latest handovers, phase by phase

| run | job | kind pos | send late (why) | pad wait | climb/corridor extra | ride extra | handover late | home extra (causes) |
|---|---|---|---|---|---|---|---|---|
| b016/s4 | 17 | surveyor 3 | 371.3 (riding_out, riding_out, sweeping, sweeping, sweeping, sweeping, sweeping, repair:sweeping) | 9.3 | -9.3 | 106.0 | 420.8 | None (-) |
| b016/s11 | 17 | surveyor 3 | 225.9 (riding_out, riding_out, riding_out, in_place, repair:in_place) | 10.9 | -16.0 | 44.3 | 225.2 | 36.5 (pad approach wait 11) |
| b016/s4 | 20 | surveyor 1 | 179.6 (on_station, on_station, on_station, repair:on_station) | 57.3 | -15.4 | 29.9 | 190.5 | None (-) |
| b016/s4 | 6 | surveyor 1 | 137.2 (repair:riding_out) | 1.5 | -19.3 | 91.8 | 159.5 | 37.9 (safety hold 16, pad approach wait 7) |
| b016/s8 | 21 | surveyor 2 | 0.0 (-) | 157.2 | -17.8 | None | 149.6 | None (-) |
| b016/s4 | 7 | surveyor 3 | 147.3 (repair:riding_out) | 38.5 | -17.7 | 97.0 | 141.7 | 27.5 (safety hold 3, home queue for the corridor mouth 1) |
| b016/s11 | 12 | surveyor 6 | 203.3 (repair:riding_out) | 1.5 | -16.6 | 76.1 | 118.5 | 31.7 (-) |
| b016/s2 | 21 | surveyor 2 | 0.0 (-) | 28.7 | None | None | 112.9 | None (-) |
| b016/s1 | 7 | surveyor 3 | 0.0 (-) | 49.0 | -17.5 | 127.5 | 111.9 | 46.2 (home queue for the corridor mouth 1, safety hold 1) |
| b016/s11 | 16 | relay 0 | 137.0 (swapping, taking_off, repair:riding_out) | 2.7 | None | None | 111.8 | 86.2 (-) |
| b016/s1 | 16 | relay 0 | 106.1 (swapping, swapping) | 1.5 | None | None | 105.1 | 9.4 (-) |
| b016/s11 | 14 | relay 1 | 117.1 (riding_out, sweeping, repair:sweeping) | 1.6 | None | None | 105.1 | 9.3 (-) |
| b016/s4 | 14 | relay 1 | 106.1 (sweeping, sweeping, repair:sweeping) | 1.5 | None | None | 105.1 | 9.7 (-) |
| b016/s4 | 16 | relay 0 | 106.1 (swapping, swapping) | 1.5 | None | None | 105.1 | 11.0 (-) |
| b016/s3 | 8 | surveyor 0 | 0.0 (-) | 24.7 | -17.1 | 151.5 | 90.1 | 1.8 (-) |
