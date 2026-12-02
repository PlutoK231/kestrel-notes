# Mission logging

Logging is kept minimal and is used for mission diagnosis only: scoring depends mostly on
the evaluation runs. Good logging helps the judges understand your mission and score it
fairly.

**The uavsim run log is mandatory.** Every `uavsim up` already records the true pose of
every drone in the world (10 Hz, sim time), and `uavsim down` packs it as
`uavsim_runs/<team>_<UTC start>.tar.gz`. You do not log poses yourself, but you **must
submit that `.tar.gz`** with every run, unmodified (MANUAL §7). End every run with
`uavsim down` so it is closed and checksummed.

Your solution must log the records below, either in a **ROS 2 bag** or in a **JSON Lines
file** (one JSON object per line). Every record carries `sim_time` (simulated seconds)
and, where a drone is involved, `vehicle` (its manifest name). Take sim time from
`/clock` (ROS nodes with `use_sim_time: true`) or from the header stamp of your drone's
camera images; wall-clock time differs between machines and simulation speeds, so it may
be added as `wall_time` but never replaces `sim_time`. Positions are world ENU metres
`{"enu": [x, y, z]}` or `{"geo": [lat, lon, alt_m]}`. Hand the log in next to the run's
`.tar.gz` in a separate log folder.

| record | required | ROS 2 bag (topics may be created as per requirement) | JSON (`kind` + fields) |
|---|---|---|---|
| Mission start / end | yes | `/team/mission` | `mission`: `event` (`start` / `end` / `abort`), `note` |
| Site report (one per site you claim) | yes | `/team/report` | `report`: `marker_id`, `image`, `vehicles if communication hops` |
| Messages between your drones / processes | yes | `/team/comms` | `comms`: `from`, `to`, `type`, `summary` |
| Commands sent to a drone | optional | `/<drone>/mavros/*`, `/<drone>/mavros/mission/*` | `command`: `vehicle`, `msg` (MAVLink name), `fields` |

What each record is for:

- **Mission start / end**: marks when your mission begins and finishes, so the judges know
  which part of the run to look at. Log `abort` instead of `end` if the mission is stopped
  early, with the reason in `note`.
- **Site report**: your claim that you found a site. Log one per marker, when you decide
  it is found: `marker_id` is the ArUco id, `iamge` is the image of the marker along with the associated visual. If the
  report reached the ground through other drones, list them in `vehicles` in relay order.
- **Messages between your drones / processes**: any information one drone or process
  passes to another (a detection, a task handover, a relay). `from` and `to` are the
  sender and receiver, `type` the kind of message, `summary` a short readable description.
- **Commands sent to a drone**: the MAVLink commands your solution sends (takeoff,
  setpoints, mode changes, missions). Optional, but it helps explain how a drone flew. If
  you record a bag, recording the MAVROS topics you use is enough.


You may use your own logging mechanism instead. If you do, your submission must say so
clearly: what is logged, in which format, and how to read it. The logging must also be
reproducible on the evaluation runs, producing the same records on the organisers'
machine without manual steps.
