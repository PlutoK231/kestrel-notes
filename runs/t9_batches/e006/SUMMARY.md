# Dry-run batch e006

e005 fix (a drone relieved by a finished swap never gets a first-wave GO HOME). T9 Review 8 / D63 end-of-mission shakedown: b016's plan and seeds 1-4, the mission end moved to ~906 s (mission.last_marker_s=800) so the D63 end (spare back / finish, first wave, T7r2 trickle) is flown in half the time. Not a pass candidate (a short mission).

| label | seed | result | failed checks | closest pair (m) | breaches COMMAND/PHYSICS | handovers | end | wall min | run |
|---|---|---|---|---|---|---|---|---|---|
| s4 | 4 | FAIL | battery, sweep_window | 23.08 | 0/0 | 8 | lab_end_time | 28.0 | mpstme_skyquest_T9_dry_s4_e006_s4_20261129T092218Z |
| s3 | 3 | FAIL | battery, sweep_window | 21.22 | 0/0 | 9 | lab_end_time | 28.1 | mpstme_skyquest_T9_dry_s3_e006_s3_20261129T092218Z |
| s2 | 2 | FAIL | battery, sweep_window | 20.8 | 0/0 | 8 | lab_end_time | 28.1 | mpstme_skyquest_T9_dry_s2_e006_s2_20261129T092218Z |
| s1 | 1 | FAIL | checker | None | None/None | None | None | 60.0 | mpstme_skyquest_T9_dry_s1_e006_s1_20261129T092218Z |
