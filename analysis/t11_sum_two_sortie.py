"""T11 (Dev 2): markdown table of 8 two-sortie dry runs (mission.tools.t7r2_dry_run run folders). Usage: python analysis/t11_sum_two_sortie.py <runs dir> <tag>, e.g. runs T11two_d2e270c4"""
import glob, json, os, sys
root = sys.argv[1]; tag = sys.argv[2]
print("| seed | end | closest airborne pair m | fence | max commanded m/s | radio (lowest share) | sorties over 1,080 s | longest sortie s | sweep s1 / s2 (s, sweeping + stopping) | all landed | check |")
print("|---|---|---|---|---|---|---|---|---|---|---|")
for s in range(1, 9):
    fs = sorted(glob.glob(os.path.join(root, f"*_T7r2_dry_s{s}_{tag}_*")))
    if not fs:
        print(f"| {s} | no run | | | | | | | | | |"); continue
    d = fs[-1]
    try:
        c = json.load(open(os.path.join(d, "t7r2_check.json"))); S = json.load(open(os.path.join(d, "summary.json")))
    except Exception as e:
        print(f"| {s} | unreadable: {e} | | | | | | | | | |"); continue
    ch = c["checks"]
    sep = ch.get("separation", {}); fen = ch.get("geofence", {}); sp = ch.get("speed_cmd", {})
    con = ch.get("connectivity", {}); share = con.get("share") or {}
    low = min(share.values()) if share else None
    bat = ch.get("battery", {})
    too = bat.get("too_long") or []
    # T12 Review 4 item 4: the line's real sweeping time per sortie ("sweeping" + "stopping", camera on)
    try:
        sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "tools", "t12"))
        from replay import sweep_times
        sws = " / ".join(str(x) for x in sweep_times(d))
    except Exception:
        sw = ch.get("sweep_window", {}).get("sweeps") or []
        sws = " / ".join(f"{b - a:.1f}" for a, b, _k in sw)
    tl = (c.get("timeline") or {}).get("drones", {})
    landed = all(v.get("landed") is not None for v in tl.values()) if tl else None
    print(f"| {s} | {S.get('end_reason', S.get('end'))} | {sep.get('airborne_min_m')} | {len(fen.get('outside') or [])} out | "
          f"{sp.get('max_commanded_mps')} | {'pass' if con.get('pass') else 'FAIL'} ({low}) | {len(too)} | {bat.get('longest_sortie_s')} | {sws} | "
          f"{'yes' if landed else 'no'} | {'pass' if c['pass'] else 'FAIL: ' + ', '.join(list(f.keys())[0] for f in c.get('failures') or [] if isinstance(f, dict))} |")
