# T6g evidence run: seed 12, full mission, calm landing (D31) — FAILED (TIMEOUT)

Committed (small files only, CLAUDE.md rule 9). The run was stopped by the runner's 105-minute
watchdog, so there is no summary.json and the runner's own checks did not run; the checks
below were run by hand after tools/sim_down.sh reported none.

- check_speed.txt, speed_check.json   kit-log speeds (analysis/speed_check.py): max 10.90 m/s
- turn_peaks.txt, turn_peaks.json     kit-log peaks after every sweep turn (analysis/turn_peaks.py)
- kit_pairs.txt                       closest airborne pair / landing-to-parked from the kit log
- landing_events.jsonl                queue and landing events after sim 700 s (our events.jsonl)
- pass3_events.jsonl                  leash / turn / speed events 540-580 s (the overspeed)
- table_d2_sees_d8.csv                drone 2's own neighbour table entry for drone 8 (the deadlock)
- pois.csv, plan.json, manifest.json
