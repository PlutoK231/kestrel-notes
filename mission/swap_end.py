"""
swap_end.py - T9 Review 8 / D63: the end of the mission, decided at the GCS (pure functions,
unit-tested in mission/tests/test_t9_end.py).

At the mission end (all 10 markers reported, or the lab end time) the drones are not all in the
formation: spares are riding out or waiting beside their workers, swaps are half done. D63:
  1. per position with a swap in progress decide ONCE (end_decisions):
       * surveyor: if the TIRED drone (the one now on that place) can wait for the whole end
         sequence - the first wave home, then its own turn in the formation's trickle, plus a
         reserve of at least 60 s, within its battery limit (take-off + 0.9 x T_MAX) - the SPARE
         goes home in the first wave ("back"); if not, the swap is FINISHED ("finish": the spare
         takes the place beside the stopped line, the tired drone goes home in the first wave);
       * relay: no swap after the mission is complete: the spare goes home ("back"). A relay that
         cannot last goes home in the first wave and the chain re-spaces to 3 (D50); a second one
         that cannot last moves to the front of the relays' turn in the trickle (the line stopped
         with 2 relays cannot be shown to keep every radio path, so it is not sent early);
       * a job already handed over keeps going ("handed": its tired drone is in the first wave);
       * a job whose spare is still on its pad is cancelled ("grounded").
  2. first wave (wave_order): everything not in the formation goes home first, the drone furthest
     from the GCS in radio terms first among those that are nobody's only link (T9-130's lesson);
     on pads the formation does not need (pair_pads reserves the formation's first).
  3. then the formation lands by the T7r2/T8 trickle, unchanged.

All times are sim seconds. Nothing here reads anything but the arguments.
"""

import math
from collections import deque

from mission.pads import can_pair, columns, rows


def wave_clear_s(n, gap_s, trip_s, lag_s):
    """How long after the mission end the first wave of n drones is clear of the corridor: the
    last of them is sent (n - 1) x gap_s after the first and needs trip_s to get low over its pad."""
    if n <= 0:
        return 0.0
    return lag_s + (n - 1) * gap_s + trip_s


def end_decisions(now, order, open_jobs, takeoff_t, land_rel, cap_s, gap_s, trip_s, lag_s, reserve_s):
    """The D63 end decision for every position, made once at the mission end.

    now        the mission end (sim s)
    order      [(kind, pos, holder)] the formation's T7r2 landing order (line east to west, then
               the relays far to near), with whoever holds each place now
    open_jobs  [{num, kind, pos, spare, status ("sent" | "in_place" | "handed"), spare_up (bool),
               tired (the holder for "sent"/"in_place", the relieved drone for "handed")}]
    takeoff_t  {name: real take-off time} (its battery started then)
    land_rel   {(kind, pos): s after the mission end when the drone on that place lands in the
               T7r2 trickle (the planner's landing model) - its own trip included}
    cap_s      the battery limit of one sortie (0.9 x T_MAX_BATTERY, s)
    gap_s, trip_s, lag_s  the first wave's model (wave_clear_s)
    reserve_s  the reserve that must be left (>= 60 s, D63)

    Returns {"jobs": [{num, kind, pos, branch, spare, tired, left_s, need_s}],
             "wave": [names going home in the first wave (not yet decided who goes first)],
             "relays_home": [relay holders sent home in the first wave],
             "relays_front": [relay holders moved to the front of the relays' turn],
             "short": [(kind, pos, holder, left_s, need_s)] other holders that cannot last (logged),
             "wave_s": the first wave's modelled length}"""
    jobs, wave = [], []
    up = [j for j in open_jobs if j["status"] == "handed" or j.get("spare_up")]
    n_wave = len(up)                                     # each such job sends exactly ONE drone home
    by_place = {(k, p): h for k, p, h in order}

    def left(name):
        return takeoff_t.get(name, now) + cap_s - now

    def need(kind, pos, n):
        return wave_clear_s(n, gap_s, trip_s, lag_s) + land_rel.get((kind, pos), 0.0) + reserve_s

    # relays first decide how many go home in the first wave (that lengthens the wave for everyone)
    relays_home, relays_front = [], []
    for kind, pos, h in order:
        if kind != "relay" or h is None:
            continue
        if left(h) >= need(kind, pos, n_wave + len(relays_home)):
            continue
        if not relays_home:
            relays_home.append(h)                     # chain re-spaces to 3 (D50)
        else:
            relays_front.append(h)                    # (never below 3 relays before the trickle)
    n_wave += len(relays_home)
    for j in open_jobs:
        kind, pos, num = j["kind"], j["pos"], j["num"]
        tired = j.get("tired") or by_place.get((kind, pos))
        row = {"num": num, "kind": kind, "pos": pos, "spare": j["spare"], "tired": tired,
               "left_s": round(left(tired), 1) if tired else None, "need_s": round(need(kind, pos, n_wave), 1)}
        if j["status"] == "handed":
            row["branch"] = "handed"
            if tired:
                wave.append(tired)
        elif not j.get("spare_up"):
            row["branch"] = "grounded"
        elif kind == "relay":
            row["branch"] = "back"
            wave.append(j["spare"])
        elif tired is not None and left(tired) >= need(kind, pos, n_wave):
            row["branch"] = "back"
            wave.append(j["spare"])
        else:
            row["branch"] = "finish"
            if tired:
                wave.append(tired)
        jobs.append(row)
    wave += [h for h in relays_home if h not in wave]
    # every other holder that would run short (no swap in progress there): logged, not acted on
    busy = {(j["kind"], j["pos"]) for j in jobs if j["branch"] in ("finish", "handed")}
    short = []
    for kind, pos, h in order:
        if h is None or (kind, pos) in busy or h in relays_home or h in relays_front:
            continue
        nd = need(kind, pos, n_wave)
        if left(h) < nd:
            short.append((kind, pos, h, round(left(h), 1), round(nd, 1)))
    return {"jobs": jobs, "wave": wave, "relays_home": relays_home, "relays_front": relays_front,
            "short": short, "wave_s": round(wave_clear_s(n_wave, gap_s, trip_s, lag_s), 1)}


def radio_hops(gcs_xy, pos, r_link, without=None):
    """{name: hops from the GCS} over links <= r_link between the GCS and the airborne drones in
    pos ({name: (x, y, z)}); without = one drone left out. Unreachable drones are missing."""
    names = [n for n in pos if n != without]
    hops = {}
    q = deque()
    for n in names:
        if math.dist(gcs_xy, pos[n][:3]) <= r_link:
            hops[n] = 1
            q.append(n)
    while q:
        a = q.popleft()
        for b in names:
            if b not in hops and math.dist(pos[a][:3], pos[b][:3]) <= r_link:
                hops[b] = hops[a] + 1
                q.append(b)
    return hops


def wave_order(cands, pos, gcs_xy, r_link):
    """D63 step 3: the first wave's order from what the GCS heard. cands: names waiting to go home
    in the first wave; pos: {name: (x, y, z)} of every airborne drone (formation included). First
    the candidates that are nobody's only link (taking them away leaves every other drone the GCS
    reaches now still reachable), furthest in radio hops first (then furthest in metres); then the
    rest the same way. Returns the candidates in that order."""
    gxyz = (gcs_xy[0], gcs_xy[1], gcs_xy[2] if len(gcs_xy) > 2 else 0.0)
    base = radio_hops(gxyz, pos, r_link)

    def key(n):
        return (-base.get(n, 10 ** 6), -math.dist(gxyz, pos[n][:3]) if n in pos else 0.0, n)

    free, links = [], []
    for c in cands:
        if c not in pos:
            free.append(c)
            continue
        after = radio_hops(gxyz, pos, r_link, without=c)
        lost = [n for n in base if n != c and n not in after]
        (links if lost else free).append(c)
    return sorted(free, key=key) + sorted(links, key=key)


def pair_pads(order, free_pads, sep_m, prefer_cols=(1, 2, 5, 6), grid=None):
    """D63 step 4 (T7r2's D51 pads, assigned at the end from the pads that are free): {name: pad}
    for the drones in landing ORDER, so that drones next to each other in the order are on pads
    at least sep_m apart (they may come down together), preferring the home columns (1, 2, 5, 6)
    and, within them, the row furthest from the forest. grid: every pad of the kit's grid (for the
    column numbers; default the free pads). Falls back to the plain order when no such
    assignment exists. Returns ({name: pad}, paired), or None if there are fewer pads than drones."""
    grid = list(grid or free_pads)
    col, row = columns(grid), rows(grid)
    pads = sorted({tuple(p) for p in free_pads},
                  key=lambda p: (col.get(p) not in prefer_cols, -row.get(p, 0), p[1]))
    if len(pads) < len(order):
        return None
    out, used = [], set()
    budget = [20000]                                  # (search steps; then the plain order)

    def dfs(i):
        if i == len(order):
            return True
        budget[0] -= 1
        if budget[0] < 0:
            return False
        for p in pads:
            if p in used or (out and not can_pair(out[-1], p, sep_m)):
                continue
            used.add(p)
            out.append(p)
            if dfs(i + 1):
                return True
            used.discard(p)
            out.pop()
        return False

    if not dfs(0):
        return dict(zip(order, pads)), False
    return dict(zip(order, out)), True
