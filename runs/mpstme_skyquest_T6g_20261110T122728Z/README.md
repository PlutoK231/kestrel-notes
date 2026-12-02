# Run folder (UAV-X Stage 2, our mission logs)

Written by `mission/logs.py`. Every row carries two clocks:

* **Common clock** (`t_common_s`, `t_send_s`, `t_arrive_s`, `detect_time_s`, `receive_time_s`):
  each drone's autopilot boot clock (simulation time) minus an offset measured once at
  mission start, so all drones agree. All our decisions and latencies use it. It is our
  stand-in for GPS-synchronised clocks (FAQ Q29).
* **GPS time** (`gps_time_s`): the GPS time (MAVLink `SYSTEM_TIME`) of the drone named in
  `gps_source` at that moment. Rows written by the GCS use the drone the GCS last heard
  from. In this simulator the drones' GPS clocks start several seconds apart, so GPS
  times of different drones must not be compared with each other. Logged for
  correlation only.

Files: `events.jsonl` (events), `telemetry.csv` (drones), `links.csv` (pairs within
1.5 x R_COMM), `connectivity.csv` (radio path to the GCS), `packets.csv.gz` (every
fragment on the air, heartbeats included, with the 3D length of its hop; gzip, read it
with `zcat` or Python's `gzip` module), `pois.csv` (reports at the GCS),
`images/`, `tables.csv` (each agent's knowledge of every drone vs the truth),
`clock.csv` (clock agreement), `summary.json`.

Positions are ENU metres from the forest centre (x east, y north, z up).
