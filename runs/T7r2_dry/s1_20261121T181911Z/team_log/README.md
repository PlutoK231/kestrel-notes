# Team log (uavsim/docs/LOGGING.md records)

`mission.jsonl`: one JSON object per line. Every record has `kind`, `sim_time` (simulated
seconds: our common clock, the autopilot boot clock that runs in lock-step with Gazebo) and
`wall_time` (UNIX seconds, information only). Positions are `{"enu": [x, y, z]}` in world
ENU metres.

| kind | fields |
|---|---|
| mission | event (start / end / abort), note |
| report | marker_id, position, confidence (confirming frames), confidence_detail, vehicles, vehicle_pose, detect_time, confirm_time, images |
| detection | vehicle, marker_id, position, confidence (frames), vehicle_pose |
| state | vehicle, state (PARKED, TAKEOFF, TRANSIT_OUT, ON_STATION, SEARCH, WAIT_RETURN, RETURN, LAND, BATTERY_SWAP, JOIN_CHAIN, LOST, FAILED), task |
| command | vehicle, msg (MAVLink message name), fields (setpoints at most 1 per second per drone) |
| comms | from, to, type, summary (commands, reports, acknowledgements; not heartbeats) |

Produced automatically by the mission program (`mission/team_log.py`) on every run; check it
with `python3 -m analysis.team_log_check <run folder>`.
