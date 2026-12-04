#!/usr/bin/env python3
"""
t8_topdown.py - a top-down animation of a run, made from OUR logs after the run (T8 item 5.3).

    python3 -m analysis.t8_topdown runs/<run folder> --out topdown.mp4
            [--t0 SIM_S] [--t1 SIM_S] [--speed 20] [--fps 25] [--zoom whole|apron|line]
            [--title "Launch: relays first, then the line"]

What it draws, frame by frame (1920 x 1080, H.264 MP4):
  the corridor geofence, the search area, the pads and the GCS; every drone at its telemetry
  position (surveyors blue circles, relays purple diamonds, spares teal triangles; a killed or lost
  drone red); radio links that were up (green, from links.csv); reported markers (orange crosses,
  from pois.csv, shown from the moment the GCS received them); a caption with the sim time,
  the mission phase, airborne / reported counts and the latest event (kills, losses, phases).
--speed is simulated seconds per video second (20 = a 10-minute stretch in 30 s).
Reads only our run folder (telemetry.csv, links.csv, pois.csv, events.jsonl, plan.json) and
mission.yaml for the fence: nothing from the kit's ground truth.
Needs matplotlib and imageio-ffmpeg (the container has matplotlib; the laptop venv has both).
"""

import argparse
import bisect
import collections
import csv
import json
import math
import os
import subprocess
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt                     # noqa: E402
from matplotlib.patches import Polygon, Rectangle    # noqa: E402

COL = {"surveyor": "#2457c5", "relay": "#8a3ffc", "spare": "#0e7c86", "dead": "#c4322b"}
MARK = {"surveyor": "o", "relay": "D", "spare": "^"}


def ffmpeg_exe():
    try:
        import imageio_ffmpeg
        return imageio_ffmpeg.get_ffmpeg_exe()
    except ImportError:
        return "ffmpeg"


def load_tracks(run):
    """drone -> (times, rows) sorted by time; rows are (x, y, z, role, state, armed)."""
    tr = collections.defaultdict(lambda: ([], []))
    with open(os.path.join(run, "telemetry.csv")) as f:
        for r in csv.DictReader(f):
            t, rows = tr[r["drone"]]
            t.append(float(r["t_common_s"]))
            rows.append((float(r["x"]), float(r["y"]), float(r["z"]), r["role"], r["state"], r["armed"] == "1"))
    return tr


def at(track, t):
    """The latest row at or before t (None before the first)."""
    ts, rows = track
    i = bisect.bisect_right(ts, t) - 1
    return rows[i] if i >= 0 else None


def load_links(run):
    """times, {time: [(a, b)]} of links that were up."""
    by_t = collections.defaultdict(list)
    path = os.path.join(run, "links.csv")
    if os.path.exists(path):
        with open(path) as f:
            for r in csv.DictReader(f):
                if r["up"] == "1":
                    by_t[float(r["t_common_s"])].append((r["a"], r["b"]))
    return sorted(by_t), by_t


def load_pois(run):
    out = []
    path = os.path.join(run, "pois.csv")
    if os.path.exists(path):
        with open(path) as f:
            for r in csv.DictReader(f):
                try:
                    out.append((float(r["receive_time_s"]), r["report_id"], float(r["est_x"]), float(r["est_y"])))
                except (KeyError, ValueError):
                    pass
    return sorted(out)


def load_events(run):
    """[(t, text)] for the caption: phases, kills, losses, swaps, mission end."""
    ev = []
    path = os.path.join(run, "events.jsonl")
    if not os.path.exists(path):
        return ev
    with open(path) as f:
        for line in f:
            try:
                e = json.loads(line)
            except ValueError:
                continue
            k, t = e.get("kind"), e.get("t_common_s")
            short = lambda n: "#" + str(n).rsplit("_", 1)[-1]          # noqa: E731
            if k == "gcs_phase":
                ev.append((t, f"GCS: {e.get('phase')} (sortie {e.get('sortie')})"))
            elif k == "kill":
                ev.append((t, f"KILLED: {short(e.get('drone') or e.get('node'))}"))
            elif k == "panel_kill" and e.get("accepted"):
                ev.append((t, f"KILL pressed on the panel: {short(e.get('drone'))}"))
            elif k == "drone_lost":
                ev.append((t, f"GCS confirms LOST: {short(e.get('drone'))}"))
            elif k == "battery_swap":
                ev.append((t, f"battery swap on the pad: {short(e.get('node'))}"))
            elif k == "mission_end":
                ev.append((t, f"MISSION END: {e.get('reason')}"))
    return sorted((t, x) for t, x in ev if t is not None)


def fence(run):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    from mission.settings import load_config
    from mission.world import apply_world
    cfg = load_config()
    man = os.path.join(run, "manifest.json")
    if os.path.exists(man):                       # (T12: the run's own world, so the 1 km fence is drawn there)
        cfg = apply_world(cfg, json.load(open(man)))
    g = cfg["geofence"]
    # the fence the mission flew: D72's rectangle in the 1 km world, the corridor polygon (D48 c) otherwise
    return g.get("rectangle") if g.get("area") == "rectangle" and g.get("rectangle") else g.get("polygon")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run")
    ap.add_argument("--out", required=True)
    ap.add_argument("--t0", type=float, default=None)
    ap.add_argument("--t1", type=float, default=None)
    ap.add_argument("--speed", type=float, default=20.0)
    ap.add_argument("--fps", type=int, default=25)
    ap.add_argument("--zoom", choices=["whole", "apron", "line"], default="whole")
    ap.add_argument("--title", default="")
    ap.add_argument("--frames", default=None,
                    help="T12: write every Nth frame as PNG here instead of piping to ffmpeg (a check without ffmpeg)")
    ap.add_argument("--every", type=int, default=25)
    a = ap.parse_args()

    plan = json.load(open(os.path.join(a.run, "plan.json")))
    tracks = load_tracks(a.run)
    link_ts, links = load_links(a.run)
    pois = load_pois(a.run)
    events = load_events(a.run)
    poly = fence(a.run)
    t_first = min(ts[0] for ts, _ in tracks.values())
    t_last = max(ts[-1] for ts, _ in tracks.values())
    t0 = a.t0 if a.t0 is not None else t_first
    t1 = a.t1 if a.t1 is not None else t_last
    xmin, xmax, ymin, ymax = plan.get("extent", [-250, 250, -250, 250])
    # T12: the views come from the run's own world (manifest.json: forest and GCS), not the 500 m
    # world's numbers; the T8 views stay as they were for a 500 m run
    try:
        man = json.load(open(os.path.join(a.run, "manifest.json")))
        fx0, fx1, fy0, fy1 = man["roi"]["mission_extent_enu"]
        gx, gy = (man.get("gcs") or {}).get("pose_enu", [fx0 - 115, 0.0])[:2]
    except (OSError, KeyError, ValueError):
        fx0, fx1, fy0, fy1, gx, gy = -250, 250, -250, 250, -365, 0
    if fx1 - fx0 > 600:
        whole = (min(gx, fx0) - 30, fx1 + 30, fy0 - 30, fy1 + 30)
        apron = (gx - 60, gx + 160, -90, 90)
    else:
        whole = (-395, 265, -265, 265)
        apron = (-400, -150, -80, 80)

    fig = plt.figure(figsize=(19.2, 10.8), dpi=100)
    ax = fig.add_axes([0.04, 0.15, 0.68, 0.82])        # bottom 12 % free for the caption band
    side = fig.add_axes([0.74, 0.15, 0.25, 0.82])
    side.axis("off")
    if a.frames:
        os.makedirs(a.frames, exist_ok=True)
        ff = None
    else:
      ff = subprocess.Popen([ffmpeg_exe(), "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgba",
                           "-s", "1920x1080", "-r", str(a.fps), "-i", "-", "-c:v", "libx264", "-pix_fmt", "yuv420p",
                           "-crf", "20", a.out], stdin=subprocess.PIPE)
    n_frames = int((t1 - t0) / a.speed * a.fps) + 1
    for k in range(n_frames):
        t = t0 + k * a.speed / a.fps
        ax.clear()
        ax.set_aspect("equal")
        ax.set_facecolor("#fbfbfc")
        if poly:
            ax.add_patch(Polygon(poly, closed=True, fill=False, ec="#c4322b", ls="--", lw=1.5))
        ax.add_patch(Rectangle((xmin, ymin), xmax - xmin, ymax - ymin, fill=True, fc="#e8f3ec", ec="#1f8a4c", lw=1.2))
        rows = {n: at(tr, t) for n, tr in tracks.items()}
        pads = [(r[0], r[1]) for n, (ts, rr) in tracks.items() for r in rr[:1]]
        for px, py in pads:
            ax.add_patch(Rectangle((px - 1.5, py - 1.5), 3, 3, fill=False, ec="#b7791f", lw=0.8))
        ax.plot([gx], [gy], "s", color="#1d2330", ms=10)
        ax.text(gx, gy - 12, "GCS", ha="center", va="top", fontsize=10, weight="bold")
        # links: the last logged set at or before t
        i = bisect.bisect_right(link_ts, t) - 1
        pos = {n: (r[0], r[1]) for n, r in rows.items() if r}
        pos["GCS"] = (float(gx), float(gy))
        air = {n for n, r in rows.items() if r and r[5] and r[2] > 1.0} | {"GCS"}
        if i >= 0:
            for a_, b_ in links[link_ts[i]]:
                if a_ in air and b_ in air and a_ in pos and b_ in pos:
                    ax.plot([pos[a_][0], pos[b_][0]], [pos[a_][1], pos[b_][1]], "-", color="#1f8a4c", lw=1.2, alpha=0.7)
        n_rep = 0
        for rt, mid, x, y in pois:
            if rt <= t:
                n_rep += 1
                ax.plot([x], [y], "P", color="#d9480f", ms=13)
                ax.text(x + 6, y + 6, f"#{mid}", color="#d9480f", fontsize=11, weight="bold")
        for n, r in rows.items():
            if not r:
                continue
            x, y, z, role, state, armed = r
            dead = state in ("failed", "lost")
            ax.plot([x], [y], MARK.get(role, "o"), color=COL["dead"] if dead else COL.get(role, "#555"),
                    ms=9 if z > 1 else 5, alpha=1.0 if z > 1 or dead else 0.5)
            if z > 1 and a.zoom != "whole":
                ax.text(x + 4, y + 4, "#" + n.rsplit("_", 1)[-1], fontsize=8)
        if a.zoom == "whole":
            ax.set_xlim(whole[0], whole[1]); ax.set_ylim(whole[2], whole[3])
        elif a.zoom == "apron":
            ax.set_xlim(apron[0], apron[1]); ax.set_ylim(apron[2], apron[3])
        else:
            xs = [p[0] for n, p in pos.items() if n in air] or [-365]
            ys = [p[1] for n, p in pos.items() if n in air] or [0]
            cx, cy, half = (min(xs) + max(xs)) / 2, (min(ys) + max(ys)) / 2, max(60, (max(xs) - min(xs)) / 2 + 40)
            ax.set_xlim(cx - half * 1.2, cx + half * 1.2); ax.set_ylim(cy - half * 0.8, cy + half * 0.8)
        ax.set_xlabel("x east (m)"); ax.set_ylabel("y north (m)")
        # side panel: clock, counts, recent events
        side.clear(); side.axis("off")
        n_air = len(air) - 1
        recent = [x for (te, x) in events if te <= t][-8:]
        phase = next((x for (te, x) in reversed(events) if te <= t and x.startswith("GCS:")), "")
        lines = [a.title, "", f"sim time {t:7.1f} s  ({int(t // 60)}:{int(t % 60):02d})", phase,
                 f"airborne {n_air}", f"markers reported {n_rep} / 10", "", "events:"] + recent
        side.text(0, 1, "\n".join(lines), va="top", fontsize=15, family="DejaVu Sans")
        fig.canvas.draw()
        if ff is None:
            if k % a.every == 0:
                fig.savefig(os.path.join(a.frames, f"frame_{k:05d}.png"))
            continue
        ff.stdin.write(fig.canvas.buffer_rgba().tobytes())
    if ff is not None:
        ff.stdin.close()
        ff.wait()
    print(f"{a.out}: {n_frames} frames, {n_frames / a.fps:.1f} s of video for sim {t0:.0f}-{t1:.0f} s")


if __name__ == "__main__":
    main()
