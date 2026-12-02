"""
status.py - builds the JSON the control panel shows (task T5b, SPEC 12).

This runs in the RUNNER (the test harness / mission program), not in any agent. It may
read every drone's telemetry and the radio's current links, because the panel is only a
display for people: nothing here is ever passed to an agent (CLAUDE.md rule 12).
"""

import itertools
import math

from mission.radio import GCS, LIVE_PARAMS


def num(v, nd=2):
    """A float rounded for display; None for missing / NaN (JSON has no NaN)."""
    if v is None:
        return None
    try:
        v = float(v)
    except (TypeError, ValueError):
        return None
    return round(v, nd) if math.isfinite(v) else None


class StatusBuilder:
    """Call it to get the status dict. `sortie` and `rtf` are kept up to date by the
    runner's log loop (sortie: drone -> sim time of its take-off, or None)."""

    def __init__(self, cfg, manifest, plan, fleet, medium, gcs, agents, sortie, rtf, loop_stats,
                 wait_for_start):
        self.cfg, self.plan, self.fleet, self.medium = cfg, plan, fleet, medium
        self.gcs, self.agents, self.sortie, self.rtf = gcs, agents, sortie, rtf
        self.loop_stats, self.wait_for_start = loop_stats, wait_for_start
        g = cfg["geofence"]
        if "polygon" in g:                     # T7r2: bounding box of the corridor polygon
            from mission.safety import fence_polygon       # (T9 Rev 2: the V for in-flight swaps, D55)
            g = dict(g, polygon=fence_polygon(cfg))
            g = dict(g, x_min=min(p[0] for p in g["polygon"]), x_max=max(p[0] for p in g["polygon"]),
                     y_min=min(p[1] for p in g["polygon"]), y_max=max(p[1] for p in g["polygon"]))
        xmin, xmax, ymin, ymax = manifest["roi"]["mission_extent_enu"]
        pads = [p for p in plan.pads.values()]
        apron_m = cfg["panel"]["apron_margin_m"]
        self.area = {
            "search": [xmin, xmax, ymin, ymax],
            "geofence": [g["x_min"], g["x_max"], g["y_min"], g["y_max"]],
            "gcs": list(plan.gcs_xyz[:2]),
            "pads": {n: list(p) for n, p in plan.pads.items()},
            # The apron zone of D25: the pad area plus 10 m around it.
            "apron": [min(p[0] for p in pads) - apron_m, max(p[0] for p in pads) + apron_m,
                      min(p[1] for p in pads) - apron_m, max(p[1] for p in pads) + apron_m],
            "sweep_y": [-plan.y_turn, plan.y_turn],
            # T7r2 (D48 c): the corridor geofence polygon
            "fence_polygon": [list(p) for p in g["polygon"]] if "polygon" in g else None,
        }

    def __call__(self):
        now = self.fleet.sim_time()
        drones = []
        for n in self.fleet.names:
            t = self.fleet.drone(n).telemetry()
            ag = self.agents[n]
            role, slot = getattr(ag, "role", "?"), getattr(ag, "index", None)
            t_off = self.sortie.get(n)
            drones.append({
                "name": n, "role": role, "slot": slot, "state": self.agents[n].state,
                "x": num(t.x), "y": num(t.y), "z": num(t.z),
                "speed": num(math.hypot(t.vx, t.vy)), "armed": bool(t.armed), "mode": t.mode,
                "sortie_s": num(now - t_off, 0) if t_off is not None and now is not None else None,
                "battery_pct": num(ag.battery_pct(), 1) if hasattr(ag, "battery_pct") else None,
                "killed": bool(getattr(ag, "killed", False)),
            })
        # Radio links: every pair within 1.5 x R_COMM, up or down (the radio's view now).
        med = self.medium
        with med.lock:
            pos, up, params = dict(med.positions), set(med.links), dict(med.params)
        links = []
        for a, b in itertools.combinations(sorted(pos), 2):
            d = math.dist(pos[a], pos[b])
            if d <= 1.5 * params["r_comm"]:
                links.append({"a": a, "b": b, "up": frozenset((a, b)) in up, "d": num(d, 1),
                              "pa": [num(pos[a][0], 1), num(pos[a][1], 1)],
                              "pb": [num(pos[b][0], 1), num(pos[b][1], 1)]})
        gcs = self.gcs
        pois = [{**{k: num(v, 3) if isinstance(v, float) else v for k, v in r.items()},
                 "image_url": "/images/" + r["image"],
                 "image_urls": ["/images/" + f for f in r.get("images", [r["image"]])]}
                for r in list(gcs.poi_rows)]
        radio = {"params": {k: params[k] for k in LIVE_PARAMS},
                 "ranges": {k: list(v) for k, v in LIVE_PARAMS.items()},
                 "delivery": med.recent_delivery()}
        phase = gcs.phase
        return {
            "team": self.cfg["team_name"], "sim_time": num(now, 1), "rtf": num(self.rtf(), 3),
            "mission_state": phase, "t0": num(gcs.t0, 1),
            "since_start_s": num(now - gcs.t0, 1) if gcs.t0 is not None and now is not None else None,
            "can_start": phase == "wait_start", "can_recall": phase in ("start", "sweep"),
            "wait_for_start": self.wait_for_start,
            "area": self.area, "drones": drones, "links": links, "gcs_name": GCS,
            "pois": pois, "radio": radio, "loop": dict(self.loop_stats),
            # T7r2: the live message feed (newest last) and the sortie
            "feed": list(getattr(gcs, "team", None).feed)[-60:] if getattr(gcs, "team", None) else [],
            "sortie": getattr(gcs, "k", None),
        }
