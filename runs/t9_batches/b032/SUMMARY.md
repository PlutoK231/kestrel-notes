# Dry-run batch b032

b031 WITHOUT T9-178 (relay look-ahead) and WITHOUT T9-179 (the planner's braking-aware HOLD), every jam fix kept. The regression tables (analysis/t9_jams.py) showed both doing harm from b028 on: T9-178 the chain break at 790-850 s (0/36 runs before, 27/40 after); T9-179 the coverage gaps (coverage failed 3-5/12 before, 12/12 after: e.g. job 14's spare held on its pad 119 s by 90 s HOLDs against riders passing at 9 m/s - replayed without T9-179 it goes at 1,044 s, as in b026). The jam T9-179 was for (a spare climbing under a hovering lander) is now solved in the drones (T9-181, T9-185).

| label | seed | result | failed checks | closest pair (m) | breaches COMMAND/PHYSICS | handovers | end | wall min | run |
|---|---|---|---|---|---|---|---|---|---|
| s8 | 8 | FAIL | separation, geofence, hops, battery, connectivity, ended, coverage | 9.16 | 10/0 | 24 | lab_end_time | 43.0 | mpstme_skyquest_T9_dry_s8_b032_s8_20261130T221037Z |
| s10 | 10 | FAIL | separation, geofence, hops, battery, connectivity, ended, coverage | 15.48 | 5/0 | 25 | lab_end_time | 43.2 | mpstme_skyquest_T9_dry_s10_b032_s10_20261130T221037Z |
| s6 | 6 | FAIL | separation, geofence, hops, battery, connectivity, ended | 15.19 | 1/0 | 26 | lab_end_time | 44.3 | mpstme_skyquest_T9_dry_s6_b032_s6_20261130T221037Z |
| s3 | 3 | FAIL | separation, geofence, hops, battery, connectivity, ended | 17.97 | 2/0 | 27 | lab_end_time | 44.4 | mpstme_skyquest_T9_dry_s3_b032_s3_20261130T221037Z |
| s2 | 2 | FAIL | separation, geofence, hops, battery, connectivity, ended, coverage | 17.39 | 4/0 | 26 | lab_end_time | 44.5 | mpstme_skyquest_T9_dry_s2_b032_s2_20261130T221037Z |
| s7 | 7 | FAIL | separation, geofence, hops, battery, connectivity, ended | 18.06 | 4/0 | 26 | lab_end_time | 44.6 | mpstme_skyquest_T9_dry_s7_b032_s7_20261130T221037Z |
| s1 | 1 | FAIL | separation, geofence, hops, battery, connectivity, ended, coverage | 10.27 | 1/0 | 26 | lab_end_time | 44.7 | mpstme_skyquest_T9_dry_s1_b032_s1_20261130T221037Z |
| s9 | 9 | FAIL | separation, geofence, hops, battery, connectivity, ended | 19.94 | 0/1 | 26 | lab_end_time | 44.7 | mpstme_skyquest_T9_dry_s9_b032_s9_20261130T221037Z |
| s5 | 5 | FAIL | separation, geofence, hops, battery, connectivity, ended | 16.76 | 1/0 | 26 | lab_end_time | 45.1 | mpstme_skyquest_T9_dry_s5_b032_s5_20261130T221037Z |
| s11 | 11 | FAIL | separation, geofence, hops, battery, connectivity, ended, coverage | 12.0 | 9/0 | 26 | lab_end_time | 47.7 | mpstme_skyquest_T9_dry_s11_b032_s11_20261130T221037Z |
