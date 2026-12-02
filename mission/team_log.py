"""
team_log.py - the records the organisers ask for in uavsim/docs/LOGGING.md (task T7r2, D48 i).

One JSON Lines file, team_log/mission.jsonl in the run folder (hand it in next to the kit's
run .tar.gz, in its own folder, as LOGGING.md says). Every record has
  kind        mission | report | detection | state | command | comms
  sim_time    simulated seconds (our common clock: the autopilot boot clock, which runs in
              lock-step with Gazebo's /clock; CLAUDE.md rule 11)
  wall_time   wall-clock seconds (UNIX time), for information only
  vehicle     the manifest name, where a drone is involved
Positions are {"enu": [x, y, z]} (world ENU metres).

  mission    event start / end / abort, note
  report     marker_id, image (the marker image, team_log/images/), vehicles (the finder, then
             every relaying drone in relay order), position, confidence (one per site we claim)
  detection  vehicle, marker_id, position, confidence, vehicle_pose (each confirmed sighting)
  state      vehicle, state (SEARCH, RELAY, RETURN, ...), task
  command    vehicle, msg (MAVLink message name), fields (mode changes, arming, take-off,
             landing; position setpoints at most command_hz per drone)
  comms      from, to, type, summary (every command, report and acknowledgement the GCS
             and the drones exchange through our radio; heartbeats are not listed)

analysis/team_log_check.py validates every record.
"""

import collections
import json
import os
import threading
import time

KINDS = ("mission", "report", "detection", "state", "command", "comms")

# Our agent states -> the short behaviour names in the log (LOGGING.md examples SEARCH, RETURN).
STATE_NAMES = {
    "ground": "PARKED", "ready": "PARKED", "taking_off": "TAKEOFF", "outbound": "TRANSIT_OUT",
    "descending": "TRANSIT_OUT", "on_station": "ON_STATION", "sweeping": "SEARCH", "stopping": "SEARCH",
    "waiting_home": "WAIT_RETURN", "climbing": "RETURN", "to_pad": "RETURN", "at_gate": "RETURN",
    "pad_approach": "RETURN", "giving_way": "RETURN", "landing": "LAND", "landed": "PARKED",
    "swapping": "BATTERY_SWAP", "joining": "JOIN_CHAIN", "failed": "FAILED", "killed": "FAILED",
}


def _clean(v):
    if isinstance(v, (bytes, bytearray)):
        return f"<{len(v)} bytes>"
    if isinstance(v, dict):
        return {k: _clean(x) for k, x in v.items()}
    if isinstance(v, (list, tuple)):
        return [_clean(x) for x in v]
    if isinstance(v, float):
        return round(v, 4)
    return v


class TeamLog:
    def __init__(self, run_dir, command_hz=1.0):
        self.dir = os.path.join(run_dir, "team_log")
        os.makedirs(self.dir, exist_ok=True)
        self.path = os.path.join(self.dir, "mission.jsonl")
        self._f = open(self.path, "w")
        self._lock = threading.Lock()
        self.command_period = 1.0 / command_hz if command_hz else None
        self._last_setpoint = {}
        self.counts = {k: 0 for k in KINDS}
        # The control panel's live message feed (task 2.9): the important messages as they
        # are relayed (reports, acknowledgements, commands, losses and joins, recall, end).
        self.feed = collections.deque(maxlen=300)
        with open(os.path.join(self.dir, "README.md"), "w") as f:
            f.write(README)

    def write(self, kind, sim_time, **fields):
        rec = {"kind": kind, "sim_time": round(float(sim_time), 4) if sim_time is not None else None,
               "wall_time": round(time.time(), 3)}
        rec.update(_clean(fields))
        with self._lock:
            if self._f.closed:
                return
            self._f.write(json.dumps(rec, default=str) + "\n")
            self._f.flush()
            self.counts[kind] = self.counts.get(kind, 0) + 1
        text = feed_text(rec)
        if text:
            self.feed.append({"t": rec["sim_time"], "kind": kind, "text": text})

    def note(self, t, text):
        """A line for the panel's feed only (e.g. a relay joined)."""
        self.feed.append({"t": round(float(t), 2), "kind": "note", "text": text})

    def mission(self, t, event, note=""):
        self.write("mission", t, event=event, note=note)

    def report(self, t, p, images=(), relays=()):
        """T11 item 6 (LOGGING.md of 23-24 Nov): `image` = the marker image (the crop around the
        marker; `images` also has the whole camera frame), copied into team_log/images/ so the
        log folder stands alone; `vehicles` = the drone that found it, then every drone that
        relayed the report to the GCS, in relay order (from the radio message's route)."""
        conf = p.get("confidence") or {}
        files = [self._copy_image(f) for f in images]
        relays = [r for r in relays if r != p["drone"]]
        self.write("report", t, marker_id=p["id"], image=files[0] if files else None,
                   vehicles=[p["drone"]] + relays, relayed_by=relays,
                   position={"enu": [p["x"], p["y"], 0.0]},
                   confidence=conf.get("confirming_frames", p.get("n_frames")), confidence_detail=conf,
                   vehicle_pose=p.get("pose"), detect_time=p["detect_t"],
                   confirm_time=p.get("confirm_t"), images=files)

    def _copy_image(self, name):
        """The run's images/<name> -> team_log/images/<name>; returns the path inside team_log/
        (the name as given when the file is not there, e.g. a dry run without cameras)."""
        import shutil
        src = name if os.path.isabs(name) else os.path.join(os.path.dirname(self.dir), "images", name)
        if not os.path.exists(src):
            return name
        dst_dir = os.path.join(self.dir, "images")
        os.makedirs(dst_dir, exist_ok=True)
        shutil.copyfile(src, os.path.join(dst_dir, os.path.basename(src)))
        return "images/" + os.path.basename(src)

    def detection(self, t, vehicle, marker_id, x, y, frames, pose):
        self.write("detection", t, vehicle=vehicle, marker_id=marker_id, position={"enu": [x, y, 0.0]},
                   confidence=frames, vehicle_pose={"enu": list(pose)})

    def state(self, t, vehicle, state, task=""):
        self.write("state", t, vehicle=vehicle, state=STATE_NAMES.get(state, state.upper()), task=task or state)

    def command(self, t, vehicle, msg, fields, setpoint=False):
        """MAVLink commands to a drone. Position setpoints (5 Hz) are thinned to command_hz."""
        if setpoint and self.command_period:
            last = self._last_setpoint.get(vehicle)
            if last is not None and t - last < self.command_period:
                return
            self._last_setpoint[vehicle] = t
        self.write("command", t, vehicle=vehicle, msg=msg, fields=fields)

    def comms(self, t, frm, to, typ, payload):
        summary = {k: v for k, v in payload.items() if k not in ("crop", "frame")} if isinstance(payload, dict) else payload
        self.write("comms", t, **{"from": frm, "to": to if isinstance(to, str) else list(to)}, type=typ,
                   summary=summary)

    def close(self):
        with self._lock:
            self._f.close()


def feed_text(r):
    """One short line for the panel's live feed, or None (not shown)."""
    k = r["kind"]
    if k == "mission":
        return f"MISSION {r['event'].upper()}: {r.get('note', '')}"
    if k == "report":
        via = f" via {' > '.join(r['vehicles'][1:])}" if len(r.get("vehicles", [])) > 1 else ""
        return f"REPORT marker {r['marker_id']} from {r['vehicles'][0]}{via} at {r['position']['enu'][:2]}"
    if k == "state" and r["state"] in ("LOST", "FAILED"):
        return f"{r['vehicle']}: {r['state']} ({r['task']})"
    if k == "comms":
        s = r["summary"] if isinstance(r["summary"], dict) else {}
        c = s.get("cmd") or r["type"]
        if c == "GRANT":
            what = s.get("what")
            extra = " (REPLACEMENT for %s)" % s["replace"]["for"] if s.get("replace") else ""
            return f"GCS -> {', '.join(s.get('to', []))}: {'GO HOME' if what == 'home' else what.upper()} " \
                   f"(sortie {s.get('sortie')}){extra}"
        if c in ("START", "RECALL"):
            return f"GCS -> all: {c} (sortie {s.get('sortie')})"
        if c == "LOST":
            return f"GCS -> all: LOST {s.get('name')}"
        if c in ("TURNS", "TURNS_GO"):
            return f"GCS -> all: {c} y = +-{s.get('y')} (no. {s.get('num')})"
        if c == "MISSION_DONE":
            return "GCS -> all: MISSION DONE"
        if r["type"] == "POI_REPORT":
            return f"{r['from']} -> GCS: report marker {s.get('id')} (send)"
        if r["type"] == "REPORT_ACK":
            return f"GCS -> all: ack marker {s.get('id')}"
    return None


README = """# Team log (uavsim/docs/LOGGING.md records)

`mission.jsonl`: one JSON object per line. Every record has `kind`, `sim_time` (simulated
seconds: our common clock, the autopilot boot clock that runs in lock-step with Gazebo) and
`wall_time` (UNIX seconds, information only). Positions are `{"enu": [x, y, z]}` in world
ENU metres.

| kind | fields |
|---|---|
| mission | event (start / end / abort), note |
| report | marker_id, image (the marker crop, in `images/` next to this file), vehicles (the drone that found it, then the drones that relayed the report to the GCS, in relay order), relayed_by (the relays only), position, confidence (confirming frames), confidence_detail, vehicle_pose, detect_time, confirm_time, images (crop and whole frame) |
| detection | vehicle, marker_id, position, confidence (frames), vehicle_pose |
| state | vehicle, state (PARKED, TAKEOFF, TRANSIT_OUT, ON_STATION, SEARCH, WAIT_RETURN, RETURN, LAND, BATTERY_SWAP, JOIN_CHAIN, LOST, FAILED), task |
| command | vehicle, msg (MAVLink message name), fields (setpoints at most 1 per second per drone) |
| comms | from, to, type, summary (commands, TRACKs, reports, acknowledgements; not heartbeats) |

Produced automatically by the mission program (`mission/team_log.py`) on every run; check it
with `python3 -m analysis.team_log_check <run folder>`.
"""
