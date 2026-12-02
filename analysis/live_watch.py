#!/usr/bin/env python3
"""
live_watch.py - watch a RUNNING mission from the host, read-only (D80). It reads only the mission's own
logs in its run folder (telemetry.csv, events.jsonl, pois.csv); it feeds nothing back into the run, and
mission/ never imports it. Prints one line per thing worth a look, and nothing otherwise:

    python3 -m analysis.live_watch NAME=RUN_FOLDER [NAME=RUN_FOLDER ...] [--every 120]

  PHASE      the GCS's phase changed            REPORT   a marker report arrived at the GCS
  PAIR       two airborne drones under 22 m     LONG     a drone airborne over 1,000 s in one sortie
  STUCK      a drone in the same moving state for over 180 sim s without moving 2 m
  EVENT      a breach, lost drone, failed agent or plan warning in the event log
  STOPPED    the telemetry has not grown for three checks
"""
import csv
import json
import math
import os
import sys
import time

MOVING = {"taking_off", "outbound", "descending", "to_pad", "pad_approach", "returning", "leaving"}
BAD = ("breach", "lost", "failed", "plan_warning")


class Run:
    def __init__(self, name, path):
        self.name, self.path = name, path
        self.off = {"telemetry.csv": 0, "events.jsonl": 0, "pois.csv": 0}
        self.head, self.pos, self.mark, self.said, self.still = None, {}, {}, set(), 0

    def new_lines(self, f):
        p = os.path.join(self.path, f)
        if not os.path.exists(p):
            return []
        with open(p, "rb") as fh:
            fh.seek(self.off[f])
            data = fh.read()
        end = data.rfind(b"\n") + 1            # (only whole lines)
        self.off[f] += end
        return data[:end].decode(errors="replace").splitlines()

    def say(self, key, text):
        if key not in self.said:
            self.said.add(key)
            print(f"{time.strftime('%H:%M:%S', time.gmtime())} {self.name} {text}", flush=True)

    def check(self):
        rows = self.new_lines("telemetry.csv")
        if rows and self.head is None:
            self.head = rows.pop(0).split(",")
        self.still = 0 if rows else self.still + 1
        if self.still == 3:
            print(f"{self.name} STOPPED: no new telemetry in three checks", flush=True)
        snap_t, snap = None, {}
        for r in list(csv.reader(rows)) + [None]:
            d = dict(zip(self.head, r)) if r else None
            t = d["t_common_s"] if d else None
            if t != snap_t:
                self.pairs(snap_t, snap)
                snap_t, snap = t, {}
            if d:
                n, x, y, z = d["drone"], float(d["x"]), float(d["y"]), float(d["z"])
                if z > 1.0 and d["armed"] == "1":
                    snap[n] = (x, y, z)
                s = d.get("sortie_s") or "0"
                if z > 1.0 and float(s) > 1000.0:
                    self.say(("long", n, int(float(t)) // 900), f"LONG {n} has flown {float(s):.0f} s at {float(t):.0f} s")
                m = self.mark.get(n)
                if m is None or m[0] != d["state"] or math.dist(m[2], (x, y, z)) > 2.0:
                    self.mark[n] = (d["state"], float(t), (x, y, z))
                elif d["state"] in MOVING and float(t) - m[1] > 180.0:
                    self.say(("stuck", n, d["state"], int(m[1])), f"STUCK {n} in {d['state']} since {m[1]:.0f} s at {tuple(round(v) for v in m[2])}")
        for ln in self.new_lines("events.jsonl"):
            try:
                e = json.loads(ln)
            except ValueError:
                continue
            k = e.get("kind", "")
            if k == "gcs_phase":
                print(f"{time.strftime('%H:%M:%S', time.gmtime())} {self.name} PHASE {e.get('phase')} at {e.get('t_common_s', 0):.0f} s", flush=True)
            elif any(b in k.lower() for b in BAD):
                self.say((k, e.get("node"), json.dumps(e.get("pair", ""))), f"EVENT {ln[:260]}")
        for ln in self.new_lines("pois.csv"):
            if not ln.startswith("report_id"):
                print(f"{time.strftime('%H:%M:%S', time.gmtime())} {self.name} REPORT {ln[:110]}", flush=True)

    def pairs(self, t, snap):
        ns = sorted(snap)
        for i, a in enumerate(ns):
            for b in ns[i + 1:]:
                r = math.dist(snap[a], snap[b])
                if r < 22.0:
                    self.say(("pair", a, b, int(float(t)) // 30), f"PAIR {r:.1f} m {a} / {b} at {float(t):.0f} s")


if __name__ == "__main__":
    args = [a for a in sys.argv[1:] if "=" in a]
    every = float(sys.argv[sys.argv.index("--every") + 1]) if "--every" in sys.argv else 120.0
    runs = [Run(*a.split("=", 1)) for a in args]
    while True:
        for r in runs:
            r.check()
        if "--once" in sys.argv:
            break
        time.sleep(every)
