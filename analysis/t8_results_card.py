#!/usr/bin/env python3
"""
t8_results_card.py - the "RESULTS" card text of the demo video, from a finished run's check files
(T8, D58 c). After the run only; reads only our run folder's check outputs.

    python3 -m analysis.t8_results_card runs/<run folder> [--title "Laptop run, seed 504"]

Prints a few plain lines: overall PASS/FAIL of analysis.t7r2_check, markers reported (camera runs,
analysis.t6b_score), closest airborne pair vs R_SAFE, geofence, connectivity, battery, landing, and
the kit's peak speed (analysis.speed_check). Missing files are skipped, never guessed.
Use it as  --var RESULTS="$(python3 -m analysis.t8_results_card runs/<folder>)"  for t8_make_video.
"""

import argparse
import json
import os


def load(run, name):
    p = os.path.join(run, name)
    try:
        with open(p) as f:
            return json.load(f)
    except (OSError, ValueError):
        return None


def r_safe():
    """R_SAFE from test/params.yaml (never hard-coded, CLAUDE.md rule 5)."""
    import yaml
    p = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "test", "params.yaml")
    try:
        with open(p) as f:
            return yaml.safe_load(f).get("R_SAFE")
    except (OSError, AttributeError):
        return None


def lines_for(run):
    out = []
    c = load(run, "t7r2_check.json")
    if c:
        ch = c.get("checks", {})
        out.append("all mission checks: " + ("PASS" if c.get("pass") else "FAIL (" + ", ".join(
            k for k, v in ch.items() if isinstance(v, dict) and v.get("pass") is False) + ")"))
    s = load(run, "t6b_score.json")
    if s:
        lat = [r.get("latency_from_confirm_s") for r in s.get("reports", []) if r.get("latency_from_confirm_s") is not None]
        out.append(f"sites reported: {s.get('reported_total')} of {s.get('of')}, false reports: {len(s.get('false_reports', []))}"
                   + (f", at the GCS within {max(lat):.1f} s" if lat else ""))
    if c:
        ch = c.get("checks", {})
        sep = ch.get("separation", {})
        if "airborne_min_m" in sep:
            rs = r_safe()
            out.append(f"closest airborne pair: {sep['airborne_min_m']:.1f} m" + (f" (R_SAFE {rs} m)" if rs else ""))
        if "geofence" in ch:
            out.append("geofence: " + ("never left" if ch["geofence"].get("pass") else "LEFT"))
        con = ch.get("connectivity", {})
        if con.get("share"):
            out.append(f"connected airborne time: {100 * min(con['share'].values()):.1f} % (worst drone)")
        bat = ch.get("battery", {})
        if "lowest_battery_pct" in bat:
            out.append(f"lowest battery: {bat['lowest_battery_pct']:.0f} %, longest sortie {bat.get('longest_sortie_s', 0):.0f} s")
        if "landed" in ch:
            out.append("every drone landed on its own pad: " + ("yes" if ch["landed"].get("pass") else "NO"))
        kills, losses = c.get("kills") or [], c.get("losses") or []
        if kills or losses:
            out.append(f"drones killed: {len(kills)}, confirmed lost by the GCS: {len(losses)}")
    # Peak HORIZONTAL speed in the kit's 10 Hz log (the summary's figure). Not the 3D peak: a killed
    # drone's motors stop and it falls (seed 504: 19 m/s vertical), which nobody commanded.
    sp = load(run, "speed_check.json")
    peaks = [v.get("over_0.1s", {}).get("horizontal", {}).get("max_mps")
             for v in ((sp or {}).get("kit_pose_log") or {}).values()]
    peaks = [x for x in peaks if x is not None]
    cmd = ((c or {}).get("checks", {}).get("speed_cmd") or {}).get("max_commanded_mps")
    if peaks:
        out.append(f"peak horizontal speed in the kit's own log: {max(peaks):.2f} m/s"
                   + (f" (commanded at most {cmd:.2f})" if cmd is not None else ""))
    return out or ["(no check results found)"]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run")
    ap.add_argument("--title", default="")
    a = ap.parse_args()
    lines = ([a.title, ""] if a.title else []) + lines_for(a.run)
    print("\n".join(lines))


if __name__ == "__main__":
    main()
