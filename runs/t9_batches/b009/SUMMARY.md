# Dry-run batch b009

D57: plain seeds only; buffer 1.0 m; runs continue past breaches; COMMAND/PHYSICS tags

| label | seed | result | failed checks | closest pair (m) | breaches COMMAND/PHYSICS | handovers | end | wall min | run |
|---|---|---|---|---|---|---|---|---|---|
| s7 | 7 | FAIL | geofence, battery, connectivity, ended | 23.86 | 0/0 | 4 | SAFETY BREACH: [('geofence', 'ardupilot_iris_gimbal_18', 'outside geofence: (-28 | 11.5 | mpstme_skyquest_T9_dry_s7_b009_s7_20261128T061134Z |
| s4 | 4 | FAIL | separation, geofence, battery, connectivity, ended | 18.49 | 1/0 | 13 | SAFETY BREACH: [('separation', 'ardupilot_iris_gimbal_14', 'ardupilot_iris_gimba | 20.7 | mpstme_skyquest_T9_dry_s4_b009_s4_20261128T061134Z |
| s11 | 11 | FAIL | separation, geofence, hops, battery, connectivity, ended | 16.44 | 1/1 | 14 | SAFETY BREACH: [('separation', 'ardupilot_iris_gimbal_6', 'ardupilot_iris_gimbal | 22.8 | mpstme_skyquest_T9_dry_s11_b009_s11_20261128T061134Z |
| s12 | 12 | FAIL | separation, geofence, hops, battery, connectivity, ended | 17.33 | 1/0 | 14 | SAFETY BREACH: [('separation', 'ardupilot_iris_gimbal_5', 'ardupilot_iris_gimbal | 22.9 | mpstme_skyquest_T9_dry_s12_b009_s12_20261128T061134Z |
| s2 | 2 | FAIL | separation, hops, pads, landed, battery, connectivity, ended, coverage | 18.96 | 1/0 | 5 | lab_end_time | 69.0 | mpstme_skyquest_T9_dry_s2_b009_s2_20261128T061134Z |
| s8 | 8 | FAIL | separation, hops, pads, landed, battery, connectivity, ended, coverage | 17.86 | 3/1 | 5 | lab_end_time | 69.0 | mpstme_skyquest_T9_dry_s8_b009_s8_20261128T061134Z |
| s9 | 9 | FAIL | separation, hops, pads, landed, battery, connectivity, ended, coverage | 3.85 | 12/1 | 5 | lab_end_time | 69.1 | mpstme_skyquest_T9_dry_s9_b009_s9_20261128T061134Z |
| s5 | 5 | FAIL | separation, hops, landed, battery, connectivity, ended, coverage | 6.39 | 3/1 | 21 | lab_end_time | 69.1 | mpstme_skyquest_T9_dry_s5_b009_s5_20261128T061134Z |
| s3 | 3 | INVALID (heartbeats 0.855 s old (median; limit 0.6 s); would be FAIL) | separation, pads, landed, battery, sweep_window, ended, coverage | 17.23 | 1/2 | 15 | time limit 4000 sim s reached | 70.5 | mpstme_skyquest_T9_dry_s3_b009_s3_20261128T061134Z |
| s1 | 1 | INVALID (heartbeats 0.889 s old (median; limit 0.6 s); would be FAIL) | separation, landed, battery, sweep_window, ended, coverage | 18.06 | 1/2 | 15 | time limit 4000 sim s reached | 70.6 | mpstme_skyquest_T9_dry_s1_b009_s1_20261128T061134Z |
| s6 | 6 | FAIL | checker | None | None/None | None | None | 150.0 | mpstme_skyquest_T9_dry_s6_b009_s6_20261128T061134Z |
| s10 | 10 | FAIL | checker | None | None/None | None | None | 150.0 | mpstme_skyquest_T9_dry_s10_b009_s10_20261128T061134Z |
