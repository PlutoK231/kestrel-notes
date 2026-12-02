"""
logs.py - the run logs the organisers will read (SPEC section 13, task T5).

One folder per run: runs/<team>_<UTC time>/ with

  events.jsonl      every event (take-off, grants, START, RECALL, radio parameter
                    changes, reports, landings, ...) one JSON object per line
  telemetry.csv     log_hz rows per drone: position, velocity, state, role, slot
                    (battery and relief columns stay empty until T7)
  links.csv         log_hz: every pair of nodes within 1.5 x R_COMM: distance, link up?
  connectivity.csv  log_hz: does each drone have a chain of up links to the GCS?
  packets.csv.gz    EVERY fragment put on the air (heartbeats included): message, hop,
                    hop 3D distance, size, times, result (delivered / ber / extra /
                    no_link). Written gzip-compressed DURING the run (decision D23); open
                    it with open_table() below, or 'zcat packets.csv.gz'
  pois.csv          every report received at the GCS, with latency
  images/           the report images as received by the GCS
  tables.csv        log_hz: each agent's neighbour-table estimate of every drone (D21)
                    next to that drone's own telemetry at the same moment
  clock.csv         log_hz: each drone's common clock minus the first drone's (drift check)
  summary.json      the numbers in SPEC 13 (written at the end)
  README.md         what the columns and the two clocks mean

TWO CLOCKS ON EVERY ROW (task T5, FAQ Q29-Q30):
  t_common_s / t_send_s ... our common clock: each drone's autopilot boot clock minus
                the offset measured at start (mission/fleet.py, Fleet.sync_clocks).
                Every decision and every latency uses this clock.
  gps_time_s    the GPS time (SYSTEM_TIME) of the drone named in gps_source at that
                moment. For a GCS row it is the drone the GCS last heard from. Logged
                ONLY so the organisers can correlate with GPS timestamps; GPS clocks of
                different drones start seconds apart in this kit (T3), so our code never
                uses them.
"""

import csv
import gzip
import json
import os
import threading

# Tables written gzip-compressed while the run goes on (D23: the full radio log is
# about 19 MB per 3-drone run raw, ~1 MB compressed).
COMPRESSED = {"packets"}


def table_path(run_dir, name):
    """Path of table `name` ('packets', 'telemetry', ...) in a run folder."""
    return os.path.join(run_dir, f"{name}.csv.gz" if name in COMPRESSED else f"{name}.csv")


def open_table(run_dir, name):
    """Open a table for reading, compressed or not (older runs may have a plain
    packets.csv)."""
    for path in (os.path.join(run_dir, f"{name}.csv.gz"), os.path.join(run_dir, f"{name}.csv")):
        if os.path.exists(path):
            return gzip.open(path, "rt", newline="") if path.endswith(".gz") else open(path, newline="")
    raise FileNotFoundError(f"no {name}.csv(.gz) in {run_dir}")

TABLES = {
    "telemetry": ["t_common_s", "gps_time_s", "gps_source", "drone", "role", "slot", "state",
                  "x", "y", "z", "vx", "vy", "vz", "heading_deg", "armed", "mode",
                  "battery_pct", "sortie_s", "pack_id",
                  # T6c: what the speed governor commands (point and velocity), for checking
                  "cmd_x", "cmd_y", "cmd_z", "cmd_vx", "cmd_vy", "cmd_vz"],
    "links": ["t_common_s", "gps_time_s", "gps_source", "a", "b", "distance_m", "up", "r_comm_m"],
    "connectivity": ["t_common_s", "gps_time_s", "gps_source", "drone", "path_to_gcs"],
    "packets": ["t_send_s", "t_arrive_s", "gps_time_s", "gps_source", "msg_id", "type", "kind",
                "src", "dst", "frag", "n_frags", "attempt", "hop_from", "hop_to", "hop_dist_m",
                "bytes", "result"],
    "pois": ["report_id", "detect_time_s", "receive_time_s", "latency_s", "gps_time_s", "gps_source",
             "detect_gps_s", "est_x", "est_y", "drone", "msg_id", "image_bytes", "image_file", "fake",
             "confirm_time_s", "latency_from_confirm_s", "n_images"],
    # T6b: every CONFIRMED sighting on a surveyor (one row per sighting, written when confirmed)
    "detections": ["t_common_s", "gps_time_s", "gps_source", "drone", "marker_id", "first_frame_t",
                   "confirm_t", "n_frames", "est_x", "est_y", "drone_x", "drone_y", "drone_z",
                   "camera_offset_s", "action"],
    # T6b: every sighting when it ends (confirmed or not), for checking misses after the run
    "sightings": ["t_common_s", "gps_time_s", "gps_source", "drone", "marker_id", "start_t", "end_t",
                  "n_frames", "confirmed", "est_x", "est_y"],
    "tables": ["t_common_s", "gps_time_s", "gps_source", "observer", "subject", "est_x", "est_y",
               "est_z", "age_s", "stale", "true_x", "true_y", "true_z", "error_m"],
    "clock": ["t_common_s", "gps_time_s", "gps_source", "drone", "offset_at_start_s",
              "common_minus_ref_s", "sim_rate"],
}

README = """# Run folder (UAV-X Stage 2, our mission logs)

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
"""


def _fmt(v):
    if isinstance(v, float):
        return f"{v:.4f}"
    if v is None:
        return ""
    return v


class RunLog:
    """All log files of one run. Thread-safe; every file is flushed regularly."""

    FLUSH_EVERY = 2000         # rows: packets.csv.gz is written very often, and each
                               # flush of a gzip stream costs a little compression

    def __init__(self, run_dir, gps_of):
        """gps_of(node) -> (gps_time_s or None, name of the drone whose GPS that is)."""
        self.dir = run_dir
        self.images = os.path.join(run_dir, "images")
        os.makedirs(self.images, exist_ok=True)
        self.gps_of = gps_of
        self._lock = threading.Lock()
        self._files, self._writers, self._rows = {}, {}, {}
        for name, fields in TABLES.items():
            path = table_path(run_dir, name)
            f = (gzip.open(path, "wt", newline="", compresslevel=6) if name in COMPRESSED
                 else open(path, "w", newline=""))
            self._files[name] = f
            self._writers[name] = csv.DictWriter(f, fieldnames=fields)
            self._writers[name].writeheader()
            self._rows[name] = 0
        self._events = open(os.path.join(run_dir, "events.jsonl"), "w")
        with open(os.path.join(run_dir, "README.md"), "w") as f:
            f.write(README)

    def _gps(self, node):
        try:
            return self.gps_of(node)
        except Exception:
            return None, ""

    def row(self, table, **values):
        """Write one row; gps_time_s / gps_source are filled from gps_node (or the row's
        own node column) if not given."""
        node = values.pop("gps_node", None)
        if "gps_time_s" not in values:
            g, src = self._gps(node)
            values["gps_time_s"], values["gps_source"] = (f"{g:.4f}" if g else ""), src
        with self._lock:
            if self._files[table].closed:
                return
            self._writers[table].writerow({k: _fmt(v) for k, v in values.items()})
            self._rows[table] += 1
            if table not in COMPRESSED or self._rows[table] % self.FLUSH_EVERY == 0:
                self._files[table].flush()

    def event(self, t, kind, **fields):
        node = fields.get("gps_node", fields.get("node"))
        g, src = self._gps(node)
        fields.pop("gps_node", None)
        rec = {"t_common_s": round(t, 4) if t is not None else None,
               "gps_time_s": round(g, 4) if g else None, "gps_source": src, "kind": kind}
        rec.update(fields)
        with self._lock:
            if self._events.closed:               # T7r2: a late write after the run closed
                return
            self._events.write(json.dumps(rec, default=str) + "\n")
            self._events.flush()

    # ----- called by the radio ---------------------------------------------------
    def packet(self, t, arrive, frag, typ, hop_from, hop_to, dist, result):
        m = frag.msg
        self.row("packets", gps_node=hop_from, t_send_s=t, t_arrive_s=arrive, msg_id=m.msg_id,
                 type=typ, kind=frag.kind, src=m.src, dst=m.dst if m.dst else "*", frag=frag.index,
                 n_frags=frag.count, attempt=frag.attempt, hop_from=hop_from, hop_to=hop_to,
                 hop_dist_m=dist, bytes=frag.nbytes, result=result)

    # ----- called by the GCS -------------------------------------------------------
    def poi(self, now, **fields):
        self.row("pois", gps_node="GCS", **fields)

    def save_image(self, name, data):
        with open(os.path.join(self.images, name), "wb") as f:
            f.write(data)

    def close(self):
        with self._lock:
            for f in self._files.values():
                f.close()
            self._events.close()

    def write_json(self, name, data):
        with open(os.path.join(self.dir, name), "w") as f:
            json.dump(data, f, indent=1, default=str)


# ---------------------------------------------------------------------------
# summary.json (SPEC 13), computed from the files above after the run.
# ---------------------------------------------------------------------------
def _read(run_dir, name):
    with open_table(run_dir, name) as f:
        return list(csv.DictReader(f))


def _stats(values):
    return ({"min": round(min(values), 4), "mean": round(sum(values) / len(values), 4),
             "max": round(max(values), 4), "n": len(values)} if values else None)


_TIMELINES = {}


def state_at(tele, drone, t):
    """The drone's state (telemetry.csv) at the latest row at or before time t."""
    import bisect
    key = (id(tele), drone)
    if key not in _TIMELINES:
        rows = sorted((float(r["t_common_s"]), r["state"]) for r in tele if r["drone"] == drone)
        _TIMELINES[key] = ([t for t, _ in rows], [s for _, s in rows])
    ts, states = _TIMELINES[key]
    i = bisect.bisect_right(ts, t) - 1
    return states[i] if i >= 0 else None


def summarise(run_dir, radio_summary, on_station_states, airborne_above_m, extra=None):
    """Build summary.json from the run's files plus the radio's own counters."""
    import math
    pois = _read(run_dir, "pois")
    tele = _read(run_dir, "telemetry")
    conn = _read(run_dir, "connectivity")
    # Was the drone on station at the time of each connectivity row? (its state in the
    # latest telemetry.csv row at or before that time; the two files tick separately)
    per_drone = {}
    for r in conn:
        if state_at(tele, r["drone"], float(r["t_common_s"])) in on_station_states:
            ok, n = per_drone.get(r["drone"], (0, 0))
            per_drone[r["drone"]] = (ok + int(r["path_to_gcs"] == "1"), n + 1)
    availability = {d: {"samples": n, "share_with_path": round(ok / n, 4) if n else None}
                    for d, (ok, n) in sorted(per_drone.items())}
    # Minimum separation between airborne drones, at each logged time (our telemetry).
    by_t = {}
    for r in tele:
        if float(r["z"]) > airborne_above_m:
            by_t.setdefault(r["t_common_s"], []).append((r["drone"], float(r["x"]), float(r["y"]), float(r["z"])))
    best = (math.inf, None, None)
    for t, ds in by_t.items():
        for i in range(len(ds)):
            for j in range(i + 1, len(ds)):
                d = math.dist(ds[i][1:], ds[j][1:])
                if d < best[0]:
                    best = (d, t, (ds[i][0], ds[j][0]))
    lat = [float(r["latency_s"]) for r in pois]
    # T7r2: streamed (a two-sortie run has millions of fragment rows; do not hold them all)
    longest = None
    with open_table(run_dir, "packets") as f:
        for r in csv.DictReader(f):
            if r["result"] == "delivered" and r["hop_dist_m"]:
                d = float(r["hop_dist_m"])
                longest = d if longest is None or d > longest else longest
    delivered_hops = [longest] if longest is not None else []
    out = {"packet_delivery": radio_summary,
           "report_latency_s": _stats(lat),
           "markers_reported": len(pois),
           "connectivity_availability": availability,
           "min_airborne_separation_our_telemetry": {
               "metres": round(best[0], 3) if best[1] else None, "t_common_s": best[1], "pair": best[2]},
           "longest_delivered_hop_m": round(max(delivered_hops), 3) if delivered_hops else None,
           "battery": None, "reliefs": None, "packs": None}     # T7
    out.update(extra or {})
    return out
