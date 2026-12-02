#!/usr/bin/env python3
"""
t11_fleet_count.py - T11 part A item 2: how many drones does the 1 km mission need?
Dev 1's own calculation, written down (until Dev 2's planner gives the exact numbers).

    python -m analysis.t11_fleet_count [--usable ALT=HALF_WIDTH_M ...] [--pads 24] [--out FILE.json]

Everything is read from config or given here; R_SAFE and T_MAX_BATTERY come from test/params.yaml,
R_COMM is varied (50 / 75 / 100 / 150 m) because the organisers will change it.

THE MODEL (each line is an assumption the report repeats)
  footprint   across = 2 h tan(hfov / 2) (hfov 2.0 rad: 3.11 h); the usable half-width is the
              measured one (--usable, from analysis.t11_cam_score: out to where every pass found
              the marker) or, if not given, across / 2 minus the whole-plate margin (2.2 m).
  lanes       spacing = min(2 x usable half-width - overlap, hop_margin x R_COMM), and never
              under R_SAFE + margin; lanes = the fewest that cover the search area's width with
              the outer lanes' usable footprint reaching its edges.
  the line    all surveyors abreast, sweeping north-south between turn rows inside the forest
              (the footprint's along-track half reaches the edge).
  relays      column relays (fixed x, y = a share of the line's y) from the GCS antenna to the
              west lane at the line's furthest position: the straight distance, the first hop
              shortened by the height difference, every hop <= hop_margin x R_COMM; and the
              relays' x must be at least R_SAFE + margin apart (when the line is at y = 0 they
              are in one row).
  layers      three heights (work, OUT, HOME) at least R_SAFE + margin apart, lowest >= 12 m,
              highest <= 80 m: work lowest if it fits, else work in the middle, else work on top.
  85 m rule   (owner, 1 Dec; T11 Review 1 item 1) neighbours in any radio chain - surveyors in
              the line, relays in the backbone - are at most chain_frac x R_COMM apart in normal
              flight (0.85: 85 m at R_COMM 100), and when any ONE of them is lost the rest
              re-space to at most hop_margin x R_COMM (0.95) with no spare. For the lanes the
              camera must still cover the wider spacing after a loss (overlap_after_loss).
              --chain-frac 0.95 --no-loss-check gives the count without the rule.
  failure spare  one more drone on a pad for a second loss (both plans).
  two sorties everyone flies, everyone lands once to swap batteries: drones = lanes + relays.
  in flight   the working drones plus the spares that keep one handover every gap_s going:
              spares = ceil(turn-round / gap), turn-round = trip home + descent and landing +
              battery swap + arming + trip out + climb + wait beside (the time a relieved drone
              needs before it can relieve the next one). Handovers = how often a position must
              be relieved in the sweep: ceil(sweep time / time on station) - 1 per position,
              time on station = sortie limit - trip out - trip home - waits.
              This is the "rate" estimate. Beside it, the Manager's two time-ordered models
              (docs/plans/fleet_1km.py on main, ported here on this tool's own positions and
              trip times): "late" = every handover as late as its holder's battery allows, then
              the fewest spares that serve them in time order; "spread" = the fewest spares if a
              ready spare may relieve the earliest deadline up to a window ahead. Neither models
              refusals or lateness (optimistic); the rate estimate assumes one handover per gap_s.
"""
import argparse
import json
import math

from mission.settings import load_config, load_params


def layers(h, sep, lo=12.0, hi=80.0):
    """(work, OUT, HOME) or None. Transit layers may be below the work layer (owner, 1 Dec)."""
    if h + 2 * sep <= hi:
        return h, h + sep, h + 2 * sep                    # work lowest
    if h - sep >= lo and h + sep <= hi:
        return h, h - sep, h + sep                        # work in the middle: OUT below, HOME above
    if h - 2 * sep >= lo:
        return h, h - 2 * sep, h - sep                    # work on top
    return None


def spares_late(pos, cap, end, swap, prep, queue=20.0, pair_gap=15.0):
    """Manager's model 1. pos: [(name, trip_out_s, trip_home_s)]. (rotation spares, handovers) or None."""
    order = sorted(pos, key=lambda p: p[1])
    tko = {p[0]: pair_gap * (i // 2) for i, p in enumerate(order)}
    rec = sorted(pos, key=lambda p: -p[2])
    land_end = {p[0]: end + p[2] + queue + pair_gap * (i // 2) for i, p in enumerate(rec)}
    events = []
    for nm, out, home in pos:
        t_up = tko[nm]
        while t_up + cap < land_end[nm]:
            H = t_up + cap - home - queue
            lift = H - out - prep - 20.0
            if lift <= t_up:
                return None                               # (a sortie too short to reach the place and come back)
            events.append((lift, H + home + queue + swap))
            t_up = lift
    events.sort()
    for P in range(0, 80):
        ready, ok = [0.0] * P, True
        for lift, back in events:
            ready.sort()
            if not ready or ready[0] > lift:
                ok = False
                break
            ready.pop(0)
            ready.append(back)
        if ok:
            return P, len(events)
    return None


def spares_spread(pos, cap, end, swap, prep, queue=20.0, pair_gap=15.0, windows=(0, 30, 60, 90, 120, 180, 240, 300, 400)):
    """Manager's model 2 (earliest deadline first, a spare may go up to a window early).
    (rotation spares, handovers, window) or None."""
    order = sorted(pos, key=lambda p: p[1])
    tko = {p[0]: pair_gap * (i // 2) for i, p in enumerate(order)}
    rec = sorted(pos, key=lambda p: -p[2])
    land_end = {p[0]: end + p[2] + queue + pair_gap * (i // 2) for i, p in enumerate(rec)}
    out = {p[0]: p[1] for p in pos}
    home = {p[0]: p[2] for p in pos}

    def run(P, W, dt=2.0):
        holder_up, pending, ready, hand, t = dict(tko), {}, [0.0] * P, 0, 0.0
        t_stop = max(land_end.values())
        while t < t_stop:
            for nm in list(pending):
                if t >= pending[nm][0]:
                    holder_up[nm] = pending[nm][1]
                    ready.append(t + home[nm] + queue + swap)
                    del pending[nm]
                    hand += 1
            cands = []
            for nm in holder_up:
                if nm in pending or holder_up[nm] + cap >= land_end[nm]:
                    continue
                dl = holder_up[nm] + cap - home[nm] - queue
                if t + out[nm] + prep + 20.0 > dl:
                    return None
                cands.append((dl, nm))
            for dl, nm in sorted(cands):
                r = [x for x in ready if x <= t]
                if not r or dl - t > W + out[nm] + prep + 20.0:
                    break
                ready.remove(min(r))
                pending[nm] = (t + out[nm] + prep + 20.0, t)
            t += dt
        return hand
    for P in range(1, 60):
        for W in windows:
            hnd = run(P, W)
            if hnd is not None:
                return P, hnd, W
    return None


def count(h, r_comm, cfg, params, usable_half=None, overlap=50.0, pads=24, extent=(-500.0, 500.0, -500.0, 500.0),
          gcs=(-615.0, 0.0, 2.0), pad_x=-615.0, aspect=(16, 9), chain_frac=0.85, loss_check=True,
          overlap_after_loss=None, failure_spares=1):
    c, sw, m = cfg["conductor"], cfg["swaps"], cfg["mission"]
    hop = float(cfg["planner"]["hop_margin"]) * r_comm
    sep = float(params["R_SAFE"]) + float(c["margin_m"])
    v = float(cfg["speed_mps"])
    hfov = float(cfg["camera_hfov_rad"])
    plate = float(cfg["scoring"]["whole_plate_margin_m"])
    across = 2.0 * h * math.tan(hfov / 2.0)
    along = across * aspect[1] / aspect[0]
    use = usable_half if usable_half is not None else across / 2.0 - plate
    width = extent[1] - extent[0]
    chain = min(chain_frac, float(cfg["planner"]["hop_margin"])) * r_comm    # neighbours in normal flight
    ov2 = overlap if overlap_after_loss is None else overlap_after_loss
    by_camera = 2.0 * use - overlap
    spacing = min(by_camera, chain)
    out = {"alt_m": h, "r_comm_m": r_comm, "footprint_across_m": round(across, 1), "usable_half_width_m": round(use, 1),
           "overlap_m": overlap, "spacing_by_camera_m": round(by_camera, 1), "spacing_by_radio_m": round(chain, 1),
           "chain_frac": chain_frac, "loss_check": loss_check}
    if spacing < sep:
        out.update(fits=False, why=f"lane spacing {spacing:.0f} m is under R_SAFE + margin ({sep:.0f} m)")
        return out
    span = max(0.0, width - 2.0 * use)                    # between the outer lanes
    lanes = max(2, math.ceil(span / spacing - 1e-9) + 1)
    limit_by = "radio" if chain < by_camera else "camera"
    if loss_check:
        # one surveyor lost: lanes - 1 drones re-space over the same span
        while lanes > 2 and span / (lanes - 2) > min(hop, 2.0 * use - ov2) + 1e-9:
            lanes += 1
            limit_by = "one lost"
    spacing_used = max(span / (lanes - 1), sep)
    after = span / (lanes - 2) if lanes > 2 else None
    out.update(lanes=lanes, spacing_m=round(spacing_used, 1), limited_by=limit_by,
               overlap_got_m=round(2.0 * use - spacing_used, 1),
               spacing_after_loss_m=round(after, 1) if after else None,
               overlap_after_loss_m=round(2.0 * use - after, 1) if after else None)
    # the line: west lane x, turn rows
    x_w = extent[0] + use
    y_turn = extent[3] - along / 2.0 + plate
    # relays: straight from the antenna to the west lane at the line's far position, equal hops;
    # the first hop also climbs from the antenna to the work height
    dist = math.hypot(x_w - gcs[0], y_turn)
    dz = h - gcs[2]
    out.update(west_lane_x=round(x_w, 1), y_turn_m=round(y_turn, 1), gcs_to_west_end_m=round(dist, 1))
    if dz >= chain:
        out.update(fits=False, why=f"the first hop cannot reach {h:g} m with {chain:.0f} m")
        return out
    relays = 0
    while math.hypot(dist / (relays + 1), dz) > chain + 1e-9 or \
            (loss_check and relays >= 1 and math.hypot(dist / relays, dz) > hop + 1e-9) or (loss_check and relays == 0 and dist > 0 and False):
        relays += 1
        if relays > 60:
            out.update(fits=False, why="no relay chain found")
            return out
    dx = (x_w - gcs[0]) / (relays + 1) if relays else None
    out.update(relays=relays, relay_hop_m=round(math.hypot(dist / (relays + 1), dz), 1),
               relay_hop_after_loss_m=round(math.hypot(dist / relays, dz), 1) if relays else None,
               relay_x_gap_m=round(dx, 1) if dx else None, relays_ok=bool(dx is None or dx >= sep))
    work = lanes + relays
    lay = layers(h, sep)
    out.update(working=work, layers_work_out_home=lay, failure_spares=failure_spares,
               two_sorties_drones=work + failure_spares, two_sorties_fits=work + failure_spares <= pads and lay is not None)
    # in-flight swaps
    climb, descent = float(sw.get("climb_mps") or m["climb_mps"]), float(m["descent_mps"])
    lane_x = [x_w + i * spacing_used for i in range(lanes)]
    mean_trip = sum(math.hypot(x - pad_x, y_turn / 2.0) for x in lane_x) / lanes / v      # (line halfway out on average)
    far_trip = math.hypot(lane_x[-1] - pad_x, y_turn) / v
    out_alt, home_alt = (lay[1], lay[2]) if lay else (h, h)
    t_out = out_alt / climb + mean_trip + abs(out_alt - h) / descent + 20.0               # (+ settle and handover)
    t_home = abs(home_alt - h) / climb + mean_trip + home_alt / descent + 20.0            # (+ LAND)
    swap = float(sw.get("swap_s", m.get("swap_s", 90.0))) if isinstance(sw.get("swap_s", 0), (int, float)) else 90.0
    turn = t_home + swap + float(c["prep_lead_s"]) + t_out + 30.0                         # (+ the wait beside)
    gap = float(c["gap_s"])
    spares = math.ceil(turn / gap)
    limit = float(m["plan_fraction"]) * float(params["T_MAX_BATTERY"]) * 60.0 - float(sw.get("reserve_s", 30.0))
    worst_out = out_alt / climb + far_trip + abs(out_alt - h) / descent + 20.0
    worst_home = abs(home_alt - h) / climb + far_trip + home_alt / descent + 20.0
    on_station = limit - worst_out - worst_home - float(c["slack_s"])
    sweep = float(m["last_marker_s"]) + float(sw.get("plan_end_cycles", 1)) * 2.0 * (2.0 * y_turn / v)
    per_pos = max(0, math.ceil(sweep / on_station) - 1) if on_station > 0 else None
    # the Manager's time-ordered models on these positions (worst case: the line at its far turn row)
    def trips(x, y):
        dd = math.hypot(x - pad_x, y) / v
        return (out_alt / climb + dd + abs(out_alt - h) / descent + 20.0, abs(home_alt - h) / climb + dd + home_alt / descent)
    pos = [(f"S{i}", *trips(x, y_turn)) for i, x in enumerate(lane_x)]
    pos += [(f"C{i}", *trips(gcs[0] + (x_w - gcs[0]) * i / (relays + 1), y_turn * i / (relays + 1))) for i in range(1, relays + 1)]
    end = float(m["last_marker_s"]) + 2.0 * (2.0 * y_turn / v + 4.0) + 30.0
    late = spares_late(pos, limit, end, swap, float(c["prep_lead_s"]))
    spread = spares_spread(pos, limit, end, swap, float(c["prep_lead_s"]))
    out.update(spares_late=late[0] if late else None, handovers_late=late[1] if late else None,
               spares_spread=spread[0] if spread else None, handovers_spread=spread[1] if spread else None,
               in_flight_drones_late=work + late[0] + failure_spares if late else None,
               in_flight_drones_spread=work + spread[0] + failure_spares if spread else None)
    out.update(trip_out_s=round(t_out), trip_home_s=round(t_home), turn_round_s=round(turn), spares=spares,
               sortie_limit_s=round(limit), time_on_station_s=round(on_station), sweep_s=round(sweep),
               handovers=None if per_pos is None else per_pos * work,
               in_flight_drones=work + spares + failure_spares,
               in_flight_fits=bool(per_pos is not None and work + spares + failure_spares <= pads and lay is not None),
               in_flight_fits_spread=bool(spread and work + spread[0] + failure_spares <= pads and lay is not None),
               spares_left_on_pads=pads - work)
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--alts", default="25,30,32,35,36,40,45,50,55,56,60")
    ap.add_argument("--r-comm", default="100,50,75,150")
    ap.add_argument("--overlap", default="50,5")
    ap.add_argument("--usable", nargs="*", default=[], help="ALT=HALF_WIDTH_M, measured")
    ap.add_argument("--pads", type=int, default=24)
    ap.add_argument("--aspect", default="16:9")
    ap.add_argument("--chain-frac", type=float, default=0.85, help="neighbours in a radio chain at most this x R_COMM apart (owner's rule)")
    ap.add_argument("--no-loss-check", action="store_true", help="do not require re-spacing within 0.95 x R_COMM after one loss")
    ap.add_argument("--overlap-after-loss", type=float, default=None, help="camera overlap to keep after one surveyor is lost (default: --overlap)")
    ap.add_argument("--failure-spares", type=int, default=1)
    ap.add_argument("--out")
    a = ap.parse_args()
    cfg = load_config()
    params = load_params(cfg["params_file"])
    usable = {float(k): float(v) for k, v in (x.split("=") for x in a.usable)}
    aspect = tuple(int(x) for x in a.aspect.split(":"))
    rows = []
    for ov in (float(x) for x in a.overlap.split(",")):
        for rc in (float(x) for x in a.r_comm.split(",")):
            print(f"\nR_COMM {rc:g} m, overlap {ov:g} m, {a.pads} pads, R_SAFE {params['R_SAFE']:g} m")
            print(f"{'alt':>4} {'half':>6} {'space':>6} {'loss':>6} {'by':>8} {'lanes':>5} {'relays':>6} {'hop':>5} {'work':>5} {'layers':>12} "
                  f"{'2-sortie':>8} {'fits':>4} | {'in flight: rate':>15} {'late':>8} {'spread':>8} {'fits r/s':>8}")
            for h in (float(x) for x in a.alts.split(",")):
                r = count(h, rc, cfg, params, usable.get(h), ov, a.pads, aspect=aspect, chain_frac=a.chain_frac,
                          loss_check=not a.no_loss_check, overlap_after_loss=a.overlap_after_loss, failure_spares=a.failure_spares)
                rows.append(r)
                if "working" not in r:
                    print(f"{h:>4g} {r['usable_half_width_m']:>6} -- {r['why']}")
                    continue
                lay = "/".join(f"{x:g}" for x in r["layers_work_out_home"]) if r["layers_work_out_home"] else "none"
                f3 = lambda n, sp: f"{n}({sp})" if n is not None else "-"
                print(f"{h:>4g} {r['usable_half_width_m']:>6} {r['spacing_m']:>6} {str(r['spacing_after_loss_m']):>6} {r['limited_by']:>8} {r['lanes']:>5} "
                      f"{str(r['relays']) + ('' if r['relays_ok'] else '!'):>6} {r['relay_hop_m']:>5} {r['working']:>5} {lay:>12} "
                      f"{r['two_sorties_drones']:>8} {('yes' if r['two_sorties_fits'] else 'NO'):>4} | "
                      f"{f3(r['in_flight_drones'], r['spares']):>15} {f3(r['in_flight_drones_late'], r['spares_late']):>8} "
                      f"{f3(r['in_flight_drones_spread'], r['spares_spread']):>8} "
                      f"{('yes' if r['in_flight_fits'] else 'NO') + '/' + ('yes' if r['in_flight_fits_spread'] else 'NO'):>8}")
    if a.out:
        json.dump(rows, open(a.out, "w"), indent=1)


if __name__ == "__main__":
    main()
