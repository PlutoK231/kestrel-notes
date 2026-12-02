#!/usr/bin/env python3
"""
t5b_panel_drive.py - presses the control panel's buttons during the T5b test flight,
through the panel's own web addresses (the same ones the page's buttons call).

Runs on the HOST (or in the container) while
    python3 -m mission.tools.t5_formation --profile t5b
flies. Needs only Python's standard library and PyYAML.

    python3 -m mission.tools.t5b_panel_drive [--url http://localhost:8080] [--out DIR]

What it does (mission.yaml, block t5b):
  * the 'drive' list: at START + s, set a radio parameter or press Recall;
  * two page screenshots at START + screenshots_s, with headless Firefox if found;
  * 'page open' / 'page closed' periods of open_closed_wall_s wall seconds: open = the
    status is fetched every second like an open page does; closed = no requests at all
    (the sim time is then estimated from the last status and the real-time factor).
    The runner's 'loop_rate' events count the panel requests in each window, so the
    mission loop speed can be compared open vs closed (T5b acceptance 4).
Writes <out>/drive_log.json (every request with wall time and the panel's reply).
"""

import argparse
import json
import os
import shutil
import subprocess
import tempfile
import time
import urllib.error
import urllib.request

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
CONFIG = os.path.join(HERE, "..", "config", "mission.yaml")


def call(url, path, body=None):
    """GET (body None) or POST JSON. Returns (HTTP code, reply as dict)."""
    data = None if body is None else json.dumps(body).encode()
    req = urllib.request.Request(url + path, data=data, method="GET" if body is None else "POST",
                                 headers={"Content-Type": "application/json"})
    try:
        with urllib.request.urlopen(req, timeout=10) as r:
            return r.status, json.loads(r.read())
    except urllib.error.HTTPError as e:
        return e.code, json.loads(e.read() or b"{}")


def screenshot(url, out_png, size="1400,960"):
    """Headless Firefox screenshot of the page. Returns a short result text."""
    ff = shutil.which("firefox")
    if not ff:
        return "no firefox found"
    # A fresh profile in the home folder (snap Firefox may not see /tmp).
    prof = tempfile.mkdtemp(prefix="t5b_ff_", dir=os.path.expanduser("~"))
    try:
        r = subprocess.run([ff, "--headless", "--no-remote", "--profile", prof, f"--window-size={size}",
                            "--screenshot", os.path.abspath(out_png), url],
                           capture_output=True, text=True, timeout=120)
        return f"exit {r.returncode}, {'saved' if os.path.exists(out_png) else 'NOT saved'}"
    except subprocess.TimeoutExpired:
        return "firefox timed out"
    finally:
        shutil.rmtree(prof, ignore_errors=True)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--url", default=None, help="panel address (default from mission.yaml)")
    ap.add_argument("--out", default=".", help="folder for drive_log.json and the screenshots")
    args = ap.parse_args()
    cfg = yaml.safe_load(open(CONFIG))
    pc, tb = cfg["panel"], cfg["t5b"]
    url = args.url or f"http://localhost:{pc['port']}"
    os.makedirs(args.out, exist_ok=True)
    todo = sorted(tb["drive"], key=lambda a: a[0])
    shots = sorted(tb["screenshots_s"])
    period = tb["open_closed_wall_s"]
    log = {"url": url, "requests": [], "periods": [], "screenshots": []}

    def record(kind, code, reply, **extra):
        log["requests"].append({"wall": round(time.time(), 3), "kind": kind, "code": code, "reply": reply, **extra})
        print(time.strftime("%H:%M:%S"), kind, code, json.dumps(reply)[:200], flush=True)

    # 1. Wait for the panel (the mission program starts it after connecting the drones).
    st = None
    while st is None:
        try:
            _c, st = call(url, "/api/status")
        except (urllib.error.URLError, OSError):
            time.sleep(2.0)
    print("panel is up; mission state", st["mission_state"], flush=True)

    last = (time.time(), st)            # last status seen, for estimating the sim time
    mode, mode_since = "open", time.time()
    log["periods"].append({"mode": mode, "wall": round(mode_since, 3)})
    started_sweep = False
    while True:
        now_w = time.time()
        # Alternate open / closed only once the line is sweeping (before: always open).
        if started_sweep and now_w - mode_since >= period:
            mode, mode_since = ("closed" if mode == "open" else "open"), now_w
            log["periods"].append({"mode": mode, "wall": round(now_w, 3)})
            print(time.strftime("%H:%M:%S"), "page", mode, flush=True)
        if mode == "open" or not started_sweep:
            try:
                _c, st = call(url, "/api/status")
            except (urllib.error.URLError, OSError) as exc:   # the mission program has ended
                print("panel gone:", exc, flush=True)
                break
            last = (time.time(), st)
            since = st["since_start_s"]
        else:
            w, s0 = last
            rtf = s0["rtf"] or 0.5
            since = None if s0["since_start_s"] is None else s0["since_start_s"] + rtf * (now_w - w)
        if last[1]["mission_state"] == "done":
            break
        if since is not None and last[1]["mission_state"] in ("sweep", "recall", "home"):
            started_sweep = True
        # 2. Scheduled panel actions.
        while since is not None and todo and since >= todo[0][0]:
            at, action, value = todo.pop(0)
            if action == "recall":
                code, reply = call(url, "/api/recall", {})
            else:
                code, reply = call(url, "/api/radio", {"name": action, "value": value})
            record(action, code, reply, planned_since_start_s=at, estimated_since_start_s=round(since, 2),
                   value=value, page_mode=mode)
        # 3. Screenshots.
        while since is not None and shots and since >= shots[0]:
            at = shots.pop(0)
            png = os.path.join(args.out, f"panel_{at:.0f}s.png")
            t = time.time()
            res = screenshot(url, png)
            log["screenshots"].append({"file": os.path.basename(png), "planned_since_start_s": at,
                                       "wall_start": round(t, 3), "wall_end": round(time.time(), 3), "result": res})
            print(time.strftime("%H:%M:%S"), "screenshot", png, res, flush=True)
        time.sleep(max(0.0, 1.0 - (time.time() - now_w)))
    log["end_wall"] = round(time.time(), 3)
    with open(os.path.join(args.out, "drive_log.json"), "w") as f:
        json.dump(log, f, indent=1)
    print("mission done; drive log written", flush=True)


if __name__ == "__main__":
    main()
