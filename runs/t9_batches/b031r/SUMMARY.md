# Dry-run batch b031r

b031 WITHOUT T9-178 (swaps.accel_ahead_s / accel_ahead_only for relays on station), seeds 1-4. T9-178 (from b027) brought the radio chain break at 790-850 s: 0 of 36 runs before it (b024-b026), 27 of 40 after (b028-b030x) - relays on station held 43 times at 740-800 s against the spare descending beside them in the V swing (b026: 0) and fell 30-80 m behind.

| label | seed | result | failed checks | closest pair (m) | breaches COMMAND/PHYSICS | handovers | end | wall min | run |
|---|---|---|---|---|---|---|---|---|---|
| s3 | 3 | FAIL | separation, geofence, hops, battery, connectivity, ended, coverage | 11.33 | 5/1 | 25 | lab_end_time | 41.5 | mpstme_skyquest_T9_dry_s3_b031r_s3_20261130T220839Z |
| s1 | 1 | FAIL | separation, hops, battery, connectivity, ended, coverage | 10.04 | 10/0 | 24 | lab_end_time | 45.2 | mpstme_skyquest_T9_dry_s1_b031r_s1_20261130T220839Z |
