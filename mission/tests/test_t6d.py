"""
Tests for task T6d: the turn fix (D29 b, c) and the overnight queue runner's pieces that
need no simulator.

The turn fix: at every turn point a surveyor re-anchors its command to where it really is,
then wins any lag back at most catchup_mps (0.1 m/s) faster than the cruise, and the speed
loop keeps the cruise at least catchup_mps below the ceiling.
"""

import math

from mission.tests.t6_config import load_t6_config
from mission.settings import load_config
from mission.speed_loop import next_cruise
from mission.sweep import LineSchedule, PassResync
from mission.tests.test_t6c import Clock, SimDrone, make_gov

CFG = load_t6_config()   # T7r2: the T6-era values (mission/tests/t6_config.py)
CATCHUP = CFG["mission"]["catchup_mps"]
CEILING = CFG["mission"]["speed_ceiling_mps"]


def test_config_has_d29_values():
    assert CEILING == 8.8
    assert CATCHUP == 0.1


def test_speed_loop_keeps_cruise_catchup_below_ceiling():
    m = CFG["mission"]
    v = m["speed_floor_mps"]
    for _ in range(20):                                   # many quiet passes: only up
        v = next_cruise(v, 9.0, m)
    assert abs(v - (CEILING - CATCHUP)) < 1e-9            # 8.7, never 8.8
    assert next_cruise(v, 9.6, m) < v                     # a high peak still cuts at once


def test_resync_wins_lag_back_at_catchup_rate():
    """1 m behind at a pass that cruises at 8.7: the command is never more than 0.1 m/s
    over the schedule's speed, and the lag is gone after 10 s."""
    r = PassResync(CATCHUP)
    lag = r.anchor(1, (0.0, 60.0), (0.0, -60.0), (0.0, 60.0), (0.0, 61.0))
    assert abs(lag - 1.0) < 1e-9                          # 1 m north of a southbound turn
    t, dt = 0.0, 0.2
    while t < 12.0:
        x, y, vx, vy, *_ = r.target(0.0, 60.0 - 8.7 * t, 0.0, -8.7, 0.0, 0.0, dt)
        assert math.hypot(vx, vy) <= 8.7 + CATCHUP + 1e-9
        t += dt
    assert r.lag == 0.0


def test_resync_ahead_slows_but_never_flies_backwards():
    r = PassResync(CATCHUP)
    r.anchor(1, (0.0, 0.0), (0.0, 100.0), (0.0, 0.0), (0.0, 0.5))   # 0.5 m ahead
    assert r.lag < 0
    # the schedule is still at rest: the command must not move back
    x, y, vx, vy, *_ = r.target(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.2)
    assert vy >= 0.0 and abs(y - 0.5) < 1e-9
    x, y, vx, vy, *_ = r.target(0.0, 1.0, 0.0, 5.0, 0.0, 0.0, 0.2)
    assert 5.0 - CATCHUP - 1e-9 <= vy <= 5.0


def _fly_sweep(resync_on, y_turn=60.0, cruise=8.7, passes=4, overrun_m=1.0):
    """Mimic MissionSurveyor's sweep loop at 5 Hz with a fake autopilot. At the first turn
    the drone is pushed overrun_m past the turn point (T6c's drift, made worse).
    Returns (commanded speeds, drone peak per pass, lags at each turn, schedule)."""
    clock = Clock()
    sched = LineSchedule(0.0, y_turn, passes, cruise, CFG["accel_mps2"], CFG["fleet"]["route_smoothing_s"])
    d = SimDrone(clock, (0.0, 0.0, 20.0))
    gov = make_gov(clock, d, ceiling=CEILING)
    rs = PassResync(CATCHUP)
    lags, peaks, last_t, pushed = [], {}, None, False
    while clock.t < sched.duration:
        x, y, vx, vy, ax, ay, seg, _c = sched.ref(clock.t)
        if seg != rs.seg:
            if seg == 1 and not pushed and overrun_m:      # the drone overran the turn:
                d.ap.p[1] = y_turn + overrun_m             # put it overrun_m past it, still
                d.ap.v[1] = max(d.ap.v[1], 0.0)            # moving the old way (north)
                pushed = True
            if resync_on:
                sg = sched.segments[seg]
                lags.append(rs.anchor(seg, sg.start, sg.end, sg.start, d.ap.p[:2]))
                gov.reanchor()
            else:
                rs.seg = seg
            dt = 0.0
        else:
            dt = clock.t - last_t
        last_t = clock.t
        if resync_on:
            x, y, vx, vy, ax, ay = rs.target(x, y, vx, vy, ax, ay, dt)
        gov.send(x, y, 20.0, velocity=(vx, vy, 0.0), acceleration=(ax, ay, 0.0))
        d.run(0.2)
        peaks[seg] = max(peaks.get(seg, 0.0), math.hypot(*d.ap.v[:2]))
    cmd = [math.hypot(v[0], v[1]) for _t, _p, v, _a in d.sent]
    return cmd, peaks, lags, sched


def test_turn_overrun_by_1m_command_never_catches_up_faster_than_cruise_plus_catchup():
    """T6d acceptance: a fake drone that overruns the turn by 1 m. The command never asks
    for more than cruise + catchup_mps (8.8 = the ceiling), and the drone is back on the
    schedule (lag 0) long before the next turn."""
    cmd, peaks, lags, _s = _fly_sweep(True)
    assert max(cmd) <= 8.7 + CATCHUP + 1e-6
    assert max(cmd) <= CEILING + 1e-6
    assert lags[1] > 0.9                                   # the 1 m overrun was measured
    # The following turns are exactly as in a flight without the overrun: the 1 m error is
    # won back within the pass and does not carry over. (The fake drone normally stops
    # about 0.7 m SHORT of a turn, so a lag of about -0.7 m is its normal state.)
    _c, _p, normal, _s2 = _fly_sweep(True, overrun_m=0.0)
    for k in range(2, len(lags)):
        assert abs(lags[k] - normal[k]) < 0.05, (lags, normal)


def test_lag_never_grows_from_one_turn_to_the_next():
    _cmd, _p, lags, _s = _fly_sweep(True, overrun_m=0.0, passes=6)
    later = [abs(l) for l in lags[1:]]
    for a, b in zip(later, later[1:]):
        assert b <= a + 0.05, lags


def test_resync_keeps_the_fake_drone_peak_low():
    """With the re-anchor, a normal sweep's fake-drone peak is no higher than without it, and
    after a 1 m overrun the peak stays within the autopilot's usual ~4% over cruise +
    catch-up (8.8 x 1.045 = 9.2). NOTE: the fake autopilot does NOT reproduce T6c's real
    9.865 m/s after a 0.5 m overrun; only the real small flight can show that."""
    _c0, p_old, _l0, _s0 = _fly_sweep(False, overrun_m=0.0)
    _c1, p_new, _l1, _s1 = _fly_sweep(True, overrun_m=0.0)
    assert max(p_new.values()) <= max(p_old.values()) + 1e-6
    _c2, p_over, _l2, _s2 = _fly_sweep(True, overrun_m=1.0)
    assert max(p_over.values()) <= (8.7 + CATCHUP) * 1.045


# ---------------------------------------------------------------------------
# The queue runner's judging and summary (tools/batch/run_queue.py), on T6b's committed
# evidence run (it broke two limits, so it must come out as FAIL naming them).
# ---------------------------------------------------------------------------
def _runner():
    import importlib.util
    import os
    from mission.settings import REPO_ROOT
    spec = importlib.util.spec_from_file_location("run_queue", os.path.join(REPO_ROOT, "tools", "batch", "run_queue.py"))
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


def test_runner_judges_t6b_as_fail_with_the_broken_limits(tmp_path):
    import os
    import shutil
    rq = _runner()
    src = os.path.join(rq.REPO, "runs", "mpstme_skyquest_T6b_20261108T091150Z")
    run = tmp_path / "run"
    shutil.copytree(src, run)
    shutil.copy(run / "speed_check_kit.json", run / "speed_check.json")
    row = {"label": "t6b", "seed": 11}
    judge_dir = os.path.relpath(run, rq.REPO)
    rq.judge(row, judge_dir, 1, False, False)
    assert row["result"].startswith("FAIL:")
    assert "separation" in row["result"] and "speed" in row["result"]
    assert abs(row["closest_pair_m"] - 16.92) < 1e-6
    assert row["max_speed_drone"] == "ardupilot_iris_gimbal_0" and row["max_speed"] > 9.9
    assert row["markers"] == "6/6/0"
    # timeout and crash
    r2 = {"label": "x", "seed": 1}
    rq.judge(r2, None, None, True, False)
    assert r2["result"] == "TIMEOUT"
    r3 = {"label": "y", "seed": 1}
    rq.judge(r3, None, 1, False, False)
    assert r3["result"].startswith("CRASH")
    state = {"batch": "test", "first_start": 0.0, "starts": [0.0], "rows": [row, r2, r3], "boot": 0.0, "end": 3600.0}
    out = tmp_path / "SUMMARY.md"
    rq.write_summary(str(out), state, [{}, {}, {}], done=True)
    text = out.read_text()
    assert "| t6b | 11 | **FAIL:" in text and "**QUEUE DONE**" in text and "TIMEOUT" in text


def test_runner_judges_a_run_with_an_empty_pair_zone(tmp_path):
    """T6d self-test bug: t6a_check gives metres = null for a zone where no two drones flew
    together (the T6d small flight has no airborne pair in the apron zone). Judging must
    skip it, not crash the whole queue."""
    import os
    import shutil
    rq = _runner()
    src = os.path.join(rq.REPO, "runs", "mpstme_skyquest_T6d_20261109T182144Z")
    run = tmp_path / "run"
    shutil.copytree(src, run)
    row = {"label": "small", "seed": 23}
    # dry=True: this folder has no t6b_score.json (the small flight's markers are not scored)
    rq.judge(row, os.path.relpath(run, rq.REPO), 0, False, True)
    assert abs(row["closest_pair_m"] - 29.243) < 1e-6
    assert row["result"] == "PASS"
    assert abs(row["max_speed"] - 9.71) < 1e-6  # 3D peak (horizontal 9.707) and row["max_speed_drone"] == "ardupilot_iris_gimbal_2"
