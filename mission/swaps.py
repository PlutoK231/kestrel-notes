"""
swaps.py - task T9 (D53, D54): in-flight battery swaps. Pure functions and small classes,
no simulator, no radio; unit-tested in mission/tests/test_t9_swaps.py.

What is in here (all shared by the planner, the GCS and the drones, so they agree):
  * Line          the shared line schedule as a function of ABSOLUTE sim time (the line is
                  at rest on y = 0 before START, then sweeps between the turn rows).
  * Rider         the law a spare or a tired drone flies while the line keeps sweeping.
  * trip models   how long the corridor legs, climbs, descents and landings take (the same
                  trapezoids as the T7r2 launch model).
  * the schedule  (plan_swaps, further down) - every handover, which spare, when it takes
                  off and from which pad, where the tired drone lands, and the checks.

WHY a special law in the forest ("riding the scaled line"):
The line moves north and south at 9.5 m/s and we may never command more than 10 m/s, so a
drone cannot fly "along the line" sideways while the line moves: all its speed goes into
keeping up. Radio only reaches about 90 m round the line (and round the relay chain), so a
drone in transit must stay near the line. A rider therefore flies at y = c x (line's y)
(c = swaps.ride_scale, 0.7): it moves north-south at only 70 % of the line's speed, which
leaves sqrt(9.5^2 - 6.65^2) = 6.8 m/s for the east-west trip, and it is never further than
(1 - c) x 229 = 69 m (in y) from the line, so always within radio range of a surveyor (at
45 m or 70 m height over a lane the 3D distance stays under about 80 m). Near the west edge
(x < -235) the relay chain's path runs from the corridor exit to the line's west end, so a
rider there may slide along y freely between the exit and the line.
"""

import math

import numpy as np

from mission.planner import PlanError
from mission.sweep import LineSchedule


# ---------------------------------------------------------------------------
# Settings
# ---------------------------------------------------------------------------
def apply_inflight_layers(cfg):
    """T9 Rev 2 (Review 2 item 1, decision T9-58): the in-flight swap mission flies its transit
    layers swaps.layers_m = [out, home] (default 47 / 74 m) instead of 45 / 70 m, so a drone on
    one layer passing straight over a drone on the next is >= R_SAFE + 6 m away (the planner's
    margin; at 45 / 70 the vertical gap was 25 m < 26 m, and no schedule could keep + 6 m).
    Only for mission.mode inflight; the two-sortie mission keeps 45 / 70 (D53). Changes cfg in
    place (transit layers, the recall layer and the gate-wait height); returns it."""
    if cfg.get("mission", {}).get("mode") != "inflight":
        return cfg
    lay = (cfg.get("swaps") or {}).get("layers_m")
    if not lay:
        return cfg
    out, back = float(lay[0]), float(lay[1])
    cfg["transit_out_alt_m"], cfg["transit_back_alt_m"] = out, back
    m = cfg["mission"]
    if "recall_alt_m" in m:
        m["recall_alt_m"] = out
    if "gate_wait_alt_m" in m:
        m["gate_wait_alt_m"] = back
    return cfg


ALONG_EDGE_DEG = 180.0       # T9-106: this "angle" in relay_side_angles_deg = along the forest edge (+-y)


def side_offset_vec(u, sign, dist, deg=0.0):
    """T9-73 (relay beside handover): the offset from a relay's place to its spare's side point.
    u = unit vector along the chain (previous relay -> next relay); sign +1 / -1 = which side.
    deg = 0: square to the chain (as before). deg > 0: turned that many degrees toward the NEXT
    relay, on the same side; the length stays `dist` (so the slide into the place is as long)."""
    if deg >= ALONG_EDGE_DEG:
        # T9-106: "along the forest edge" - the side point is `dist` straight along the line's
        # direction of travel (+y for sign +1, -y for sign -1), same x as the relay. For the last
        # relay, which hugs the forest's west edge beside lane 0, the square side points were in
        # lane 0 ahead of surveyor 0 (T9-99) or outside the fence, and the -90 point (back along
        # the chain) was outside the fence too (search rev2_lb, fence probe: place 5-6 m inside).
        # The lane-ahead check of the planner keeps only the point BEHIND surveyor 0.
        return np.array((0.0, dist * sign), float)
    ux, uy = float(u[0]), float(u[1])
    a = math.radians(deg)
    nx, ny = -uy * sign, ux * sign                      # the square side direction
    return np.array((dist * (math.cos(a) * nx + math.sin(a) * ux),
                      dist * (math.cos(a) * ny + math.sin(a) * uy)), float)


def climb_top_speed(speed, z_now, z_top, z_max, guard_m, accel):
    """T9-192: the speed a climb's moving target may have at height z_now. A climb that ends within
    guard_m of the height limit z_max slows down before its top (planned at 80 % of accel, as the
    descent over the pad does), so neither our command nor the drone runs past the top. Other climbs,
    and guard_m / accel None, keep `speed`.
    b032: a relieved relay climbing to the 74 m home layer at the catch-up pace (7 m/s) had its target
    stop dead at 74 m; the governor's own braking carried the command to 78.5 m and the drone to
    80.1-81.4 m, over the 80 m limit, in 9 of 10 runs."""
    if guard_m is None or accel is None or z_top < z_max - guard_m:
        return speed
    return min(speed, max(0.3, math.sqrt(2.0 * 0.8 * accel * max(0.0, z_top - z_now))))


class SwapCfg:
    """The swaps section of mission.yaml (with the other values the swaps need)."""

    def __init__(self, cfg, params):
        s = cfg.get("swaps", {})
        m = cfg["mission"]
        self.r_safe = float(params["R_SAFE"])
        self.r_comm = float(params["R_COMM"])
        self.cap_s = m["plan_fraction"] * params["T_MAX_BATTERY"] * 60.0
        self.v = float(cfg["speed_mps"])                   # cruise (sweep, legs)
        if cfg.get("swaps", {}).get("transit_speed_mps"):
            # T12-7 (D74): spares going out and tired drones going home fly their legs faster than
            # the line sweeps (every use of sc.v in the track builders is such a leg)
            self.v = float(cfg["swaps"]["transit_speed_mps"])
        self.a = float(cfg["accel_mps2"])
        self.start_a = float(m.get("start_accel_mps2") or self.a)
        # D64 a: every commanded climb at 5 m/s in the in-flight mission (swaps.climb_mps; 2-drone simulator
        # test 29 Nov: commanded 5 m/s the autopilot climbs at 5.7-6.1 m/s with its own limits, peak 6.4 m/s 3D)
        self.climb = float(s.get("climb_mps") or m["climb_mps"])
        self.descent = float(m["descent_mps"])
        # T10 Review 2 (3c): after a climb the track stands this long before its next leg begins (the real
        # autopilot is 1.1-1.7 s late at the top of a 5 m/s climb; 0 = T9's tracks exactly as before)
        self.top_settle = float(s.get("top_settle_s", 0.0))
        self.lift_hover = float(s.get("lift_hover_s", 0.0))          # T12-41 (swap_plan.lift_z)
        self.lift_hover_z = float(s.get("lift_hover_z_m", 2.0))
        # T12-4: the 3D speed of a tired surveyor's track while it climbs home with the line (None = T9's
        # track: line speed plus the climb, 10.7 m/s in 3D, which the governor cuts to 10)
        self.tired_v3d = float(s["tired_v3d_mps"]) if s.get("tired_v3d_mps") else None
        # T9-112 (D60 a): the swaps' own measured value when set, else the mission's
        self.overhead = float(s.get("takeoff_overhead_s") or m["takeoff_overhead_s"])
        self.settle = float(m["settle_s"])
        # D64 b: the battery swap on the pad is 90 s in the in-flight mission (swaps.swap_s; a trained
        # crew hot-swaps a pack in about 90 s); the two-sortie mission keeps mission.swap_s (120 s)
        self.swap_s = float(s.get("swap_s") or m["swap_s"])
        # D64 d: the fixed-rhythm timetable's local adjustment: each handover may move by these (s)
        self.rhythm_shifts = [float(x) for x in (s.get("rhythm_shifts_s") or [0, 2, -2, 4, -4, 6, -6, 8, -8, 10, -10])]
        # T9-145: a position that misses its beat may wait while the next ones go (how many at once),
        # and a beat may stay empty (how many in a row); 0 / 0 = the strict rhythm
        self.rhythm_defer_max = int(s.get("rhythm_defer_max", 0) or 0)
        self.rhythm_empty_beats = int(s.get("rhythm_empty_beats", 0) or 0)
        self.queue_v = float(m["queue_speed_mps"])
        self.queue_a = float(m["queue_accel_mps2"])
        self.land_descent = float(m["recall_descent_mps"])
        self.land_descent_a = float(m["recall_descent_accel_mps2"])
        self.land_from = float(m["land_from_m"])
        self.land_s = float(m["land_s"])
        self.c = float(s.get("ride_scale", 0.7))           # rider y = c x line y
        self.ride_v = float(s.get("ride_speed_mps", self.v))         # rider's own top speed
        self.ride_ramp = bool(s.get("ride_ramp", False))             # T12-21 (see Rider.step)
        self.join_direct = bool(s.get("join_direct", False))         # T12-33 (see Rider.target)
        self.ride_wait_m = float(s.get("ride_wait_m", 15.0))         # ... and the target waits only when the point is this far behind
        self.catch_v = float(s.get("catch_speed_mps", 9.9))          # pursuit cap (<= 10)
        self.gain = float(s.get("ride_gain", 0.6))                   # pursuit gain (1/s)
        from mission.world import forest_west_x
        self.forest_x = forest_west_x(cfg)                           # T11: the forest's west edge (manifest)
        self.west_x = float(s.get("west_zone_x", self.forest_x + 12.0))   # rider leaves / joins the line here
        self.exit_x = float(s.get("corridor_x", self.forest_x - 8.0))     # the corridor point at the exit
        self.exit_y = float(s.get("exit_y_m", 12.0))                 # |y| inside the corridor exit
        # T9 Rev 2 (D55, "no single mouth point"): in the V corridor a ride HOME ends anywhere
        # within +-home_exit_y_v_m at the corridor point (where the scaled line is), so drones going
        # home at once fan out across the V instead of queuing for one point (dry run 61)
        from mission.safety import corridor_shape, fence_area
        wide = fence_area(cfg) == "rectangle" or corridor_shape(cfg) == "v"     # T11: the rectangle is wider still
        self.home_exit_y = float(s.get("home_exit_y_v_m", 60.0)) if wide else self.exit_y
        self.trail_m = float(s.get("trail_m", 30.0))                 # spare behind (or ahead of) the worker
        self.close_mps = float(s.get("close_mps", 0.3))              # the spare closes its offset this fast
        self.safe_z = float(s.get("tired_safe_z_m", 40.0))           # tired drone above this before its turn
        self.reserve_s = float(s.get("reserve_s", 30.0))
        self.handover_s = float(s.get("handover_s", 3.0))            # duty change at 20 m, both steady
        self.launch_slack_s = float(s.get("launch_slack_s", 15.0))   # spare arrives this early (at least)
        self.max_wait_s = float(s.get("max_wait_s", 30.0))           # ... and at most this much more
        self.deadline_slack_s = float(s.get("deadline_slack_s", 60.0))   # H may pass the worst-case deadline
                                                                     # by this if the real trip home allows
        self.margin_m = float(s.get("sep_margin_m", 3.0))            # planner keeps R_SAFE + this
        # T9-83: a lander waits over its pad while a DEPARTING drone below 50 m is within R_SAFE +
        # this of the pad (the T9-45 rule). None = the plan's margin (sep_margin_m): the plan lets a
        # take-off and a descent run together on pads that far apart. Was a fixed R_SAFE + 10 m,
        # stricter than the plan: dry batch b004, every run's first tired relay hovered 58-162 s.
        d = s.get("depart_block_extra_m")
        self.depart_block_m = self.r_safe + (self.margin_m if d is None else float(d))
        # T9-141: ... and at T9-140's column limit when that is set (switch; default on)
        self.depart_block_at_column_limit = bool(s.get("depart_block_at_column_limit", True))
        self.relay_gap_s = float(s.get("relay_gap_s", 60.0))
        self.max_early_s = float(s.get("max_early_launch_s", 40.0))  # a pad clash may move a launch this much earlier
        self.gate_waits = [float(x) for x in s.get("gate_waits_s", [0, 4, 8, 12, 16, 20, 25, 30])]
        self.any_kind = bool(s.get("any_kind", False))              # one spare pool for every position
        self.step_s = float(s.get("plan_step_s", 3.0))               # list scheduler time step
        self.early_lead_s = float(s.get("early_lead_s", 400.0))      # first round: relieve this early
        self.late_lead_s = float(s.get("late_lead_s", 40.0))         # later rounds
        self.cands_n = int(s.get("plan_candidates", 5))              # most urgent positions tried
        self.cand_window_s = float(s.get("plan_candidate_window_s", 200.0))   # ... due within this of the first
        self.round1_even = bool(s.get("round1_even", True))         # decision T9-9
        self.round1_end_margin_s = float(s.get("round1_end_margin_s", 40.0))
        self.round1_jitter_s = float(s.get("round1_jitter_s", 0.0))  # search variants: first-round targets +- this
        self.round1_far_first = int(s.get("round1_far_first", 0))    # T9-68: east-most lanes first in round 1
        self.round1_backtracks = int(s.get("round1_backtracks", 0))  # T9-69: undo budget in round 1 (0 = off)
        self.round1_backtrack_jump_s = float(s.get("round1_backtrack_jump_s", 15.0))  # ... retry this far from old times
        self.later_backtracks = int(s.get("later_backtracks", 0))    # T9-79: undo budget after round 1 (0 = off)
        self.rescue_window_s = float(s.get("rescue_window_s", 0.0))  # T9-70: a late position may look this far before its deadline (0 = off)
        self.land_options = int(s.get("land_options", 1))           # T9-72: landing (pad, wait) choices checked per job
        self.early_first = bool(s.get("early_first", False))
        self.min_gap_s = float(s.get("min_gap_s", 20.0))
        self.pad_use_max = float(s.get("pad_use_max", 0.7))
        self.pad_window_s = float(s.get("pad_window_s", 300.0))
        self.relay_room_m = float(s.get("relay_room_m", self.r_safe + 6.0))
        self.leave_z = float(s.get("relay_leave_z_m", 42.0))
        # T12-9: the same two heights as distances from the relay's own height (42 - 20 and 36 - 20 in
        # the 500 m world, where every relay worked at 20 m): the 1 km world has relays on two heights
        # and a HOME layer that may be BELOW the work layer
        self.leave_dz = float(s.get("relay_leave_dz_m") or self.leave_z - 20.0)
        # Review 1 item 1 (D51 clarified): a take-off or landing occupies its pad only while the
        # drone is airborne and below this height (R_SAFE + pad_low_extra_m); above it the
        # planner's R_SAFE check covers every pair like any other airspace
        self.low_z = self.r_safe + float(s.get("pad_low_extra_m", 1.0))
        # Review 1 item 2 (option b): the safety hold of a T9 drone looks at the closest approach
        # over this horizon (mission/safety.py braking_conflict); 0 / null = the old hold
        self.hold_cpa_horizon_s = float(s.get("hold_cpa_horizon_s") or 0.0) or None
        self.hold_cpa_margin_m = float(s.get("hold_cpa_margin_m", 2.0))
        # ... and a relay still climbing out stops counting at once when 5 no longer fit for this long
        self.leave_fit_s = float(s.get("relay_leave_fit_s", 4.0))
        self.relay_span_margin_s = float(s.get("relay_span_margin_s", 5.0))
        self.relay_join_quiet_s = float(s.get("relay_join_quiet_s", 15.0))
        self.degrade_margin_s = float(s.get("degrade_margin_s", 10.0))  # Review 1 item 3b
        self.column_predict_s = float(s.get("column_predict_s", 10.0))  # T9-31
        # T9-121: a column check ignores a drone our move never brings closer than now (by this)
        self.column_no_closer_eps_m = float(s.get("column_no_closer_eps_m", 0.5))
        # T9-140 (timing feedback, owner 29 Nov): the column check's limit as the REAL R_SAFE + this
        # (no run-time buffer, no planned margin). The planner puts pads in use >= pad_sep_m (24 m)
        # apart; two drones straight over such pads are >= 24 m apart at any heights, but the old
        # limit R_SAFE + 1 m buffer + 4 m = 25 m held them for each other (b015: 56 landers waited
        # 52 s each over their pads). None = the old limit (R_SAFE + buffer + sep_margin_m).
        cx = s.get("column_limit_extra_m")
        self.column_limit_extra_m = None if cx is None else float(cx)
        # T9-122: a spare recalled while still riding out on the scaled line rides HOME to the
        # corridor exit (in the GCS's radio range) instead of hovering out in the field
        self.recall_ride_home = bool(s.get("recall_ride_home", True))
        # T9-125: ... in every part of the ride out (also waiting over the lane), on a stopped line
        # (the reference keeps our own y, not the line's), and not at all from the corridor mouth
        self.recall_home_all_phases = bool(s.get("recall_home_all_phases", True))
        # T9-125b: the end-of-mission trickle never hands out a pad booked by a drone outside it
        self.trickle_keeps_booked_pads = bool(s.get("trickle_keeps_booked_pads", True))
        # T9-128: a spare recalled beside its worker (in place, coming down, waiting at 45 m) with
        # no HANDOVER yet climbs to the ride height and rides home to the corridor exit
        self.recall_home_beside = bool(s.get("recall_home_beside", True))
        # T9-129: a spare recalled after its HANDOVER (early handover: the lane is empty) flies to
        # its lane's place at the line's stop and waits there with the line
        self.recall_lane_holder = bool(s.get("recall_lane_holder", True))
        # T9-130: the landing trickle sends the spares out of the GCS's direct radio reach home
        # FARTHEST first (a nearer one is often the farther one's only link); then the rest nearest first
        self.trickle_far_first = bool(s.get("trickle_far_first", True))
        self.trickle_far_margin_m = float(s.get("trickle_far_margin_m", 10.0))
        # T9-131: after the RECALL no spare lifts off for a job, and a spare flying out along the
        # corridor stops where it is (then waits for GO HOME) instead of flying on to the exit
        self.recall_no_late_launch = bool(s.get("recall_no_late_launch", True))
        # T9-133: the landing trickle picks free pads from the WHOLE pad grid (not only the pads in
        # its booking table, which can hold one pad twice and then runs out)
        self.trickle_full_grid = bool(s.get("trickle_full_grid", True))
        # T9 Review 8 / D63: the end of the mission. At the mission end the GCS decides ONCE per
        # swap in progress: the spare goes back, or the swap is finished beside the stopped line
        # (mission/swap_end.py); then the first wave (everything not in the formation) goes home,
        # furthest in radio terms first; then the formation lands by the T7r2 trickle unchanged.
        # T9 Review 8 item 1 (run time): the radio leash of a spare / relieved drone in transit
        # (SwapDrone.radio_leash): never fly to where no connected drone hears us
        self.radio_leash = bool(s.get("radio_leash", True))
        self.leash_link_m = float(s.get("leash_link_frac", 0.95)) * float(params["R_COMM"]) - \
            float(s.get("leash_margin_m", 3.0))
        self.leash_heard_s = float(s.get("leash_heard_s", 2.0))
        self.leash_ahead_s = float(s.get("leash_ahead_s", 2.0))
        e = s.get("end") or {}
        self.end_d63 = bool(e.get("d63", True))
        self.end_reserve_s = max(60.0, float(e.get("reserve_s", 60.0)))       # (D63: at least 60 s)
        # T9-164: what the planner assumes about this end (saved plans carry their own: schedule_end_plan)
        ep = e.get("plan") or {}
        self.end_plan_wave_s = float(ep.get("wave_s", 0.0))
        self.end_plan_reserve_s = None if ep.get("reserve_s") is None else float(ep["reserve_s"])
        self.end_plan_relays_by_end = bool(ep.get("relays_by_end", False))
        self.end_plan_home_by_end = bool(ep.get("home_by_end", False))
        self.end_wave_trip_s = float(e.get("wave_trip_s", 240.0))   # first-wave drone: sent -> low over its pad
        self.end_wait_s = float(e.get("wait_s", 15.0))              # spare waits this long for its END decision
        self.end_finish_timeout_s = float(e.get("finish_timeout_s", 300.0))   # finish not in place -> back
        self.end_finish_self_back_s = None if e.get("finish_self_back_s") is None else float(e["finish_self_back_s"])   # T9-187
        self.end_relay_respace_s = float(e.get("relay_respace_s", 30.0))      # chain re-spaces before a relay leaves
        self.end_relay_stay_s = float(e.get("relay_stay_s", 120.0))           # T9-147: no radio path without it by then: it stays
        self.end_relay_wait_high = bool(e.get("relay_wait_high", True))        # T9-155b: the leaving relay waits above the chain
        self.end_relay_wait_gap_m = float(e.get("relay_wait_gap_m", 4.0))      # ... this much more than R_SAFE + buffer under the home layer
        self.end_wave_timeout_s = float(e.get("wave_timeout_s", 900.0))       # formation goes anyway (logged)
        self.end_clear_z_m = float(e.get("clear_z_m", 21.0))        # "clear of the corridor": below this over its pad
        self.end_link_frac = float(e.get("link_frac", 0.95))        # radio link for the wave order (D46)
        # T9-174: a first-wave drone heard low (below the home layer) within this of a free pad lands there
        # from its height, no climb to the home layer (None = off: the old way)
        self.end_near_pad_m = None if e.get("near_pad_m") is None else float(e["near_pad_m"])
        # T9-126: a job's battery deadline (degrade / early handover) counts only once every earlier
        # job for the same position has handed over (before that, the holder is not its drone)
        self.degrade_in_turn = bool(s.get("degrade_in_turn", True))
        self.climb_wait_s = float(s.get("climb_wait_s", 20.0))          # T9-41
        self.queue_battery_s = float(s.get("queue_battery_s", 150.0))    # T9-43
        self.takeoff_claim_s = float(s.get("takeoff_claim_s", 1.5))      # T9-44
        self.yield_margin_m = float(s.get("yield_margin_m", 2.5))        # T9-48
        self.yield_climb_descent = bool(s.get("yield_climb_descent", True))   # T9-146
        self.yield_descent_climb_m = s.get("yield_descent_climb_m")   # T9-182 (None: yield_climb_m)
        self.yield_step_down_climb = bool(s.get("yield_step_down_climb", True))   # T9-156
        self.hold_reaction_s = float(s.get("hold_reaction_s", 1.0))      # T9-50
        self.hold_margin_m = float(s.get("hold_margin_m", 5.0))          # T9-54
        self.takeoff_guard_z_m = float(s.get("takeoff_guard_z_m", 3.0))  # T9-55
        self.accel_ahead_s = float(s.get("accel_ahead_s", 1.0))          # T9-56
        self.descent_abort_min_z_m = None if s.get("descent_abort_min_z_m") is None else float(s["descent_abort_min_z_m"])   # T9-185
        self.end_wave_pad_fresh = bool(s.get("end_wave_pad_fresh", False))   # T9-186
        self.hold_point_move_min_mps = None if s.get("hold_point_move_min_mps") is None else float(s["hold_point_move_min_mps"])   # T9-188
        self.slide_old_landed = bool(s.get("slide_old_landed", False))   # T9-189
        # T9-192: a climb that ends within climb_top_guard_m of the height limit slows down before its top
        # at climb_top_accel_mps2 (None = off: the climb's target stops dead at the top, as before)
        self.z_max = float(cfg.get("geofence", dict()).get("z_max", 80.0))
        self.climb_top_guard_m = None if s.get("climb_top_guard_m") is None else float(s["climb_top_guard_m"])
        self.climb_top_accel = None if s.get("climb_top_accel_mps2") is None else float(s["climb_top_accel_mps2"])
        self.degrade_holder_on_ground = bool(s.get("degrade_holder_on_ground", False))   # T9-190
        self.pads_heard_occupied = bool(s.get("pads_heard_occupied", False))   # T9-191
        self.end_form_pads_kept = bool(s.get("end_form_pads_kept", False))   # T9-194
        self.end_low_first = bool(s.get("end_low_first", False))   # T9-183
        self.hold_leg_end = bool(s.get("hold_leg_end", False))   # T9-181
        self.accel_ahead_only = [tuple(x) for x in (s.get("accel_ahead_only") or [])]   # T9-178
        self.respace_catchup_mps = float(s.get("respace_catchup_mps", 2.5))
        self.relay_window_s = float(s.get("relay_window_s", 35.0))   # a relay spare joins only if 5 fit this long
        self.lane0_side = bool(s.get("lane0_beside", True))          # decision T9-3
        self.all_beside = bool(s.get("all_beside", True))            # decision T9-6: every lane
        self.slide_v = float(s.get("slide_mps", 2.5))                # sideways onto the lane at most this
        self.slide_a = float(s.get("slide_accel_mps2", 1.0))
        self.slide_wait_s = float(s.get("slide_wait_s", 3.0))        # after the tired one starts up
        self.respace_s = float(s.get("relay_respace_s", 8.0))        # relays re-space over about this long         # a leaving relay stops counting here
        # T9 Rev 2 (Review 2 item 1, D55): the relay handover "beside" - no 5th relay. The spare
        # comes down relay_side_m to the side of the relay's place (across the chain), works as a
        # relay from there, takes the duty; the old relay climbs straight up; once it is above
        # relay_slide_after_z_m the spare slides into the place. "insert" = the old T9-7 handover.
        self.relay_beside = str(s.get("relay_handover", "insert")) == "beside"
        self.relay_side_m = float(s.get("relay_side_m", 28.0))
        # T12-13 (Dev 1, 1 km world): the VERTICAL relay handover. One-height column relays stand 24 m
        # apart, so no spare can slide in from beside. The spare waits straight ABOVE the place on the
        # OUT layer; at the handover the old relay goes down to the HOME layer and the new one comes
        # down into the place relay_vertical_lag_s later, at the same rate: always more than the layer
        # gap apart, never sideways. Needs the OUT layer above and the HOME layer below the work height.
        self.relay_vertical = bool(s.get("relay_vertical", False))
        self.relay_vertical_lag = float(s.get("relay_vertical_lag_s", 1.0))
        self.relay_slide_z = float(s.get("relay_slide_after_z_m", 36.0))
        self.slide_dz = float(s.get("relay_slide_dz_m") or self.relay_slide_z - 20.0)     # (T12-9, as leave_dz)
        # T9-87: after the handover the spare's side point moves with the chain's computed place
        # (+ the old relay's lag frozen at the handover), not with the climbing old relay
        self.slide_anchor = bool(s.get("relay_slide_anchor", True))
        # T9-88: a spare leaves the top of its climb on the PLAN's clock (not before the
        # planned start of its gate leg) and flies pad -> track -> gate as one smoothed route
        self.out_on_plan = bool(s.get("out_on_plan", True))
        self.ride_slack_s = float(s.get("ride_slack_s", 0.0))            # T9-111 (0 = off, as before)
        # T9-166: the lock-on offsets (m east of the west zone's edge) a lane spare's ride may use;
        # the planner tries them in order (0 first: plans that fit without stay as they were)
        self.ride_lock_dx = [float(v) for v in (s.get("ride_lock_dx_m") or [0.0])]
        # T9-168: how far back from the corridor exit a lane spare may wait for its ride (tried in order)
        self.ride_wait_back = [float(v) for v in (s.get("ride_wait_back_m") or [0.0])]
        # T9-170: a job's spare lost on its way out keeps the job this long (it is usually only out of contact)
        self.job_lost_grace_s = float(s.get("job_lost_grace_s", 30.0))
        # Owner, 29 Nov (timing feedback, analysis/t9_timing_feedback.py): a relieved drone lands this
        # much later than its modelled trip home (pad approach waits, holds, the home queue): the
        # plan counts it for the battery and for when that drone is a ready spare again (0 = as before)
        self.home_extra_s = float((s.get("timing") or {}).get("home_extra_s", 0.0))
        # ... and pads: a take-off blocks the pads < pad_sep_m away for its whole climb + column_leave_s,
        # a landing from the start of its descent (the run-time column check; False = as before)
        self.column_ops = bool((s.get("timing") or {}).get("column_ops", False))
        self.column_leave_s = float((s.get("timing") or {}).get("column_leave_s", 10.0))
        # Review 6 item 2 (rule pruning): switches for run-time rules that had none (default on = as before)
        rules = s.get("rules") or {}
        self.rule_out_queue = bool(rules.get("out_queue", True))       # T9-38 / 47 / 49 / 53: riders queue (and step aside) on the way out
        self.rule_home_queue = bool(rules.get("home_queue", True))     # T9-33 / 36 / 42 / 43 / 53 / 60: riders queue for the corridor mouth
        self.rule_pad_occupied = bool(rules.get("pad_occupied", True))  # T9-117: no descent onto a pad another drone sits on
        self.pad_occupied_m = float(s.get("pad_occupied_m", 3.0))
        # T9-123 (plain deadlock): a lander checks its descent again right after its pad claim
        self.rule_recheck_after_claim = bool(rules.get("recheck_after_claim", True))
        # T9-89: a relieved relay's climb check moves with its place (as it climbs, T9-74)
        self.follow_climb_check = bool(s.get("relay_climb_check_moving", True))
        # T9-107 (plain deadlock): a relieved relay's climb check ignores ITS OWN replacement (the
        # beside spare), whose slide waits for our climb (T9-90) - else each waited for the other
        self.climb_skip_replacement = bool(s.get("relay_climb_skip_replacement", True))
        # T9-90: the slide's time-out only when the old relay is no longer heard (this long)
        self.slide_wait_heard = bool(s.get("relay_slide_wait_heard", True))
        self.slide_unheard_s = float(s.get("relay_slide_unheard_s", 3.0))
        self.relay_fence_m = float(s.get("relay_side_fence_m", 4.0))   # the beside point stays this far inside
        # T9-105: a relay spare that would arrive late is launched earlier by its lateness and
        # re-planned, at most this many times (0 = off, as before)
        self.relay_late_retries = int(s.get("relay_late_retries", 0))
        # T9-78: every new flight of a handover (spare and tired drone, the whole track) must stay
        # this far inside the fence when the handover is PLACED (None = off: only the final check)
        self.track_radio = bool(s.get("track_radio", False))         # T9-80: radio check at placement
        # T9-99: a relay job's spare, while at the survey layer, must never be in a lane's strip
        # (|x - lane x| < lane_strip_m) less than lane_ahead_clear_m AHEAD of that lane's surveyor
        # (in its direction of travel). b009: relay 3's side point / slide lay on lane 0's track
        # ~30 m ahead of surveyor 0 in every run; surveyor 0 held ~12 s, fell ~110 m behind the
        # line and the radio chain broke (707-736 s). None = off.
        la = s.get("lane_ahead_clear_m", None)
        self.lane_ahead_m = None if la is None else float(la)
        self.lane_strip_m = float(s.get("lane_strip_m", 24.0))
        # T9-109: which lane rule the planner uses: "strip" (T9-99 above: no relay spare in the strip
        # ahead) or "hold" (SwapPlanner.tracks_lane_hold: the plan must never wake a sweeping
        # surveyor's run-time hold against a relay spare, with lane_hold_slack_m to spare)
        self.lane_rule = str(s.get("lane_rule", "strip"))
        self.lane_hold_slack_m = float(s.get("lane_hold_slack_m", 3.0))
        self.runtime_buffer_m = float((cfg.get("safety") or {}).get("runtime_buffer_m", 0.0)) \
            if m.get("mode") == "inflight" else 0.0
        self.hold_brake_accel = float(cfg["accel_mps2"])
        tf = s.get("track_fence_m", None)
        self.track_fence_m = None if tf is None else float(tf)
        # T9-73: the side point may also be turned this many degrees toward the next relay (tried
        # in this order, each on both sides); [0] = square only (as before)
        self.relay_side_angles = [float(x) for x in (s.get("relay_side_angles_deg") or [0.0])]
        # T9-74: the old relay keeps following its (moving) place until it is at the back layer,
        # instead of hovering where it was at relay_leave_z_m (the chain's far end moves with the
        # line: a hovering tired relay at 74 m was > 95 m from everyone - planner radio check)
        self.relay_follow_climb = bool(s.get("relay_follow_climb", False))
        self.retime_margin_s = float(s.get("retime_margin_s", 30.0))   # Review 2 item 2
        # T9-85 (run only): before START the GCS's schedule shift follows the formation's real
        # take-offs (and extrapolates their stretch to the take-offs still to come)
        self.shift_from_takeoffs = bool(s.get("shift_from_takeoffs", False))
        self.shift_extrapolate = bool(s.get("shift_extrapolate", True))
        self.out_alt = float(cfg["transit_out_alt_m"])
        self.back_alt = float(cfg["transit_back_alt_m"])
        self.alt = float(cfg["survey_alt_m"])
        self.dt = float(s.get("plan_dt_s", 0.5))                     # planner sample step


# ---------------------------------------------------------------------------
# The shared line schedule in absolute sim time
# ---------------------------------------------------------------------------
class Line:
    """y(t), vy(t) of the line (every lane) at ABSOLUTE sim time t: at rest on y = 0 before t0
    (START), then the shared schedule. A table at dt_tab, linearly interpolated: the planner
    samples it hundreds of thousands of times. Agents use the same class (same numbers).
    The table is filled LAZILY, chunk by chunk, and identical schedules share their chunks
    within one program (pure arithmetic on the shared schedule; T9 dry run: nine surveyors
    building a full 80,000-point table each at START held the program for seconds, the
    heartbeats stopped and the relays took each other for silent)."""

    CHUNK = 2000
    _shared = {}

    def __init__(self, plan, t0, horizon_s=4000.0, dt_tab=0.05, sched=None):
        self.t0 = float(t0)
        self.sched = sched or LineSchedule(plan.x_near, plan.y_turn, *plan.route_args)
        self.y_turn = plan.y_turn
        self.dt = dt_tab
        self.n = int(horizon_s / dt_tab) + 2
        key = (round(self.sched.x, 3), round(self.sched.y_turn, 3), len(self.sched.segs), self.sched.base,
               tuple(sorted(self.sched.speeds.items())), self.sched.a, self.sched.tau, dt_tab)
        self._chunks = Line._shared.setdefault(key, {})
        if len(Line._shared) > 64:
            Line._shared.clear()
            Line._shared[key] = self._chunks

    def _chunk(self, c):
        ch = self._chunks.get(c)
        if ch is None:
            end = self.sched.duration
            ys, vys = [], []
            for i in range(c * self.CHUNK, (c + 1) * self.CHUNK + 1):
                tau = min(i * self.dt, end)
                r = self.sched.ref(tau)
                ys.append(r[1])
                vys.append(r[3] if tau < end else 0.0)
            ch = self._chunks[c] = (ys, vys)
        return ch

    def _at(self, i):
        c, k = divmod(i, self.CHUNK)
        ys, vys = self._chunk(c)
        return ys[k], vys[k]

    def yv(self, t):
        tau = t - self.t0
        if tau <= 0:
            return 0.0, 0.0
        f = tau / self.dt
        i = int(f)
        if i + 1 >= self.n:
            return self._at(self.n - 1)[0], 0.0
        w = f - i
        y0, v0 = self._at(i)
        y1, v1 = self._at(i + 1)
        return y0 * (1 - w) + y1 * w, v0 * (1 - w) + v1 * w

    def y(self, t):
        return self.yv(t)[0]

    def seg_starts_abs(self):
        return [self.t0 + s for s in self.sched.starts]


# ---------------------------------------------------------------------------
# The rider: the law flown while the line sweeps
# ---------------------------------------------------------------------------
def _cap(vx, vy, vmax):
    s = math.hypot(vx, vy)
    if s > vmax and s > 0:
        return vx * vmax / s, vy * vmax / s
    return vx, vy


class Rider:
    """A reference point flown on the scaled line (module doc). Deterministic: the planner and
    the drone step the same law; the drone flies the point (position + velocity) through its
    speed governor, the planner samples it.

    mode "out":  from the corridor point (exit_x, +-exit_y) to over lane x_goal, then to the
                 trailing point (x_goal, line y at t - delay) ["trail" when there]. The trailing
                 point is the worker's own schedule `delay` seconds late (delay > 0: behind it;
                 < 0: ahead of it), so it follows the worker's path exactly, turns included.
    mode "home": from over the drone's lane (x_goal = west_x) to the corridor exit point
                 (exit_x, +-exit_y) ["exit" when there; the drone then flies fixed legs].
    The point moves east-west only once it is on the scaled line ("locked"), at what speed
    the north-south motion leaves (ride_v), and slows down for its goal x."""

    def __init__(self, sc, line, mode, t, x, y, x_goal, delay=0.0, vx=0.0, vy=0.0, lock_dx=0.0):
        self.sc, self.line, self.mode = sc, line, mode
        self.t, self.x, self.y, self.vx, self.vy = float(t), float(x), float(y), float(vx), float(vy)
        self.x_goal, self.delay = float(x_goal), float(delay)
        # T9-166: an out-rider may lock onto the scaled line lock_dx metres east of the west zone's
        # edge - a second lock-on point, so two lane spares of the same pass do not chase the same
        # point (only for a lane east of that point; 0 = as before)
        self.lock_dx = float(lock_dx) if mode == "out" and float(x_goal) > sc.west_x + float(lock_dx) + 5.0 else 0.0
        # the target's x (moves only once locked): out from the west zone's edge, home from here
        self.xt = max(self.x, sc.west_x + self.lock_dx) if mode == "out" else self.x
        self.y_exit = None                     # home: the corridor y chosen when the exit starts
        self.locked = False
        self.phase = "ride"                    # ride -> (out) join -> trail | (home) exit -> done
        self.done = False

    def target(self):
        """(Tx, Ty, Tvx, Tvy) the point pursues now."""
        sc, t = self.sc, self.t
        yl, vyl = self.line.yv(t)
        c = sc.c
        if self.mode == "out":
            if self.phase == "trail":
                yd, vyd = self.line.yv(t - self.delay)
                return self.x_goal, yd, 0.0, vyd
            if self.phase == "join":
                # Wait on the scaled line over our lane until the trailing point (the worker's
                # path, `delay` late) comes past us, then take it: it moves only 2.85 m/s faster
                # than we do then. Chasing it from behind at the 10 m/s limit takes minutes.
                yd, vyd = self.line.yv(t - self.delay)
                if abs(yd - self.y) < 4.0 or sc.join_direct:
                    # T12-33 (join_direct): with ride_scale 0.9 the scaled line is at most 44 m from the
                    # worker's own path, and the rider may fly 14 m/s against the line's 9.5: it takes
                    # the trailing point at once. Waiting for the two to cross (T9, scale 0.7, 10 m/s)
                    # meant one arrival per sweep of the line, 98 s apart, for every lane at the same
                    # moments: the reason handovers came in "moments" and their spares in convoys.
                    self.phase = "take"
                return self.x_goal, c * yl, 0.0, c * vyl
            if self.phase == "take":
                yd, vyd = self.line.yv(t - self.delay)
                return self.x_goal, yd, 0.0, vyd
            if self.x < sc.west_x - 9.0:       # still at the corridor exit: straight east first
                return sc.west_x - 5.0, max(-sc.exit_y, min(sc.exit_y, self.y)), 0.0, 0.0
            return self.xt, c * yl, 0.0, c * vyl
        # home
        if self.phase == "exit":
            return sc.exit_x, self.y_exit, 0.0, 0.0
        if self.xt <= sc.west_x + 0.5 and self.locked:
            ye = max(-sc.home_exit_y, min(sc.home_exit_y, c * yl))
            return sc.west_x, ye, 0.0, (c * vyl if abs(c * yl) < sc.home_exit_y else 0.0)
        return self.xt, c * yl, 0.0, c * vyl

    def step(self, dt):
        sc = self.sc
        tx, ty, tvx, tvy = self.target()
        # the target's own east-west motion (ride phase, once locked onto the scaled line)
        if self.phase == "ride":
            if not self.locked and abs(self.y - ty) < 4.0 and self.x >= sc.west_x + self.lock_dx - 9.0:
                self.locked = True
                self.xt = self.x
            if self.locked:
                budget = math.sqrt(max(0.0, sc.ride_v ** 2 - tvy ** 2))
                gap = self.x_goal - self.xt
                w = min(budget, math.sqrt(2.0 * 0.8 * sc.a * abs(gap)))
                if sc.ride_ramp:
                    # T12-21: the target's own east-west speed builds up at 0.8 x the acceleration
                    # limit. Without this it jumped to its full speed, the point (which can only speed up
                    # at accel_mps2) fell 8 m behind within a second, the target then waited for it, and
                    # so on for the whole ride: 5 m/s west on average where 11 m/s was allowed.
                    w = min(w, getattr(self, "_w", 0.0) + 0.8 * sc.a * dt)
                if math.hypot(self.x - self.xt, self.y - ty) > (sc.ride_wait_m if sc.ride_ramp else 8.0):
                    w = 0.0                    # wait for the point to catch the target
                self._w = w
                self.xt += math.copysign(min(w * dt, abs(gap)), gap)
                tvx = math.copysign(w, gap) if abs(gap) > 1e-6 else 0.0
                tx = self.xt
        k = sc.gain
        vx, vy = _cap(tvx + k * (tx - self.x), tvy + k * (ty - self.y), sc.catch_v)
        # never faster toward the goal x than we can still stop for it (no overshoot past the
        # lane, or past the west zone's edge on the way home: 12 m too far is outside the fence)
        gx = self.x_goal if self.phase != "exit" else sc.exit_x
        dxg = gx - self.x
        if vx * dxg > 0:
            vx = math.copysign(min(abs(vx), math.sqrt(2.0 * 0.4 * sc.a * abs(dxg)) + 0.2), vx)   # (0.4: the y motion shares the accel)
        # acceleration limit (the governor's): the point never asks for more than accel_mps2
        dvx, dvy = vx - self.vx, vy - self.vy
        dv = math.hypot(dvx, dvy)
        amax = sc.a * dt
        if dv > amax:
            vx, vy = self.vx + dvx * amax / dv, self.vy + dvy * amax / dv
        self.x += 0.5 * (self.vx + vx) * dt
        self.y += 0.5 * (self.vy + vy) * dt
        self.vx, self.vy = vx, vy
        self.t += dt
        # phase changes
        if self.phase == "ride" and self.locked and abs(self.xt - self.x_goal) < 1e-6:
            if self.mode == "out" and abs(self.x - self.x_goal) < 1.0:
                self.phase = "join"
            elif self.mode == "home" and math.hypot(self.x - tx, self.y - ty) < 1.5 \
                    and (abs(self.vy) < 1.0 or sc.home_exit_y > sc.exit_y + 1e-6) \
                    and abs(self.y) <= sc.home_exit_y + 0.5:
                self.phase = "exit"                 # straight west into the corridor from here
                # (T9 Rev 2, the V: we leave WHERE WE ARE in the +-home_exit_y band - fanning out -
                # aimed at where our north-south motion stops, so we never turn back)
                ys = self.y + self.vy * abs(self.vy) / (2.0 * 0.8 * sc.a)
                self.y_exit = max(-sc.home_exit_y, min(sc.home_exit_y, ys))
        elif self.phase == "take":
            tx, ty, _vx, tvy = self.target()
            if math.hypot(self.x - tx, self.y - ty) < 0.5 and abs(self.vy - tvy) < 0.3:
                self.phase = "trail"
                self.done = True
        elif self.phase == "exit":
            tx, ty, _vx, _vy = self.target()
            if math.hypot(self.x - tx, self.y - ty) < 1.0 and math.hypot(self.vx, self.vy) < 0.6:
                self.phase = "done"
                self.done = True
        return self

    def state(self):
        return self.t, self.x, self.y, self.vx, self.vy


def ride(sc, line, mode, t, x, y, x_goal, delay=0.0, vx=0.0, vy=0.0, dt=0.1, max_s=900.0, sample_dt=None):
    """Run a Rider to its end. Returns (end time, samples [(t, x, y)] every sample_dt (or
    every step), the rider). Raises PlanError if it does not arrive within max_s."""
    r = Rider(sc, line, mode, t, x, y, x_goal, delay, vx, vy)
    out = [(r.t, r.x, r.y)]
    nxt = t + (sample_dt or dt)
    t_end = t + max_s
    while not r.done:
        r.step(dt)
        if r.t >= nxt - 1e-9:
            out.append((r.t, r.x, r.y))
            nxt += sample_dt or dt
        if r.t > t_end:
            raise PlanError(f"rider ({mode}) from ({x:.0f}, {y:.0f}) at {t:.0f} s did not arrive in {max_s:.0f} s")
    return r.t, out, r
