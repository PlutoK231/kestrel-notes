"""
speed_loop.py - the fleet-wide cruise-speed rule (D20, task T6a item 8). Pure function.

After each pass the GCS takes the highest peak speed any surveyor measured (its own
telemetry) and sets the cruise for the next pass:
  * peak over speed_down_above_mps (9.5): cut by speed_step_down_mps (0.3) at once;
  * peak under speed_up_below_mps (9.4): raise by speed_step_up_mps (0.1);
  * otherwise keep it;
always within [speed_floor_mps (8.5), speed_ceiling_mps - catchup_mps].
T6d (D29 b): a surveyor that lags behind the schedule after a turn may fly catchup_mps
(0.1) faster than the cruise to win the lag back, so the cruise itself stays at least
catchup_mps below the ceiling (8.8 - 0.1 = 8.7): cruise + catch-up never goes over it.
"""


def next_cruise(current, highest_peak, m):
    if highest_peak > m["speed_down_above_mps"]:
        v = current - m["speed_step_down_mps"]
    elif highest_peak < m["speed_up_below_mps"]:
        v = current + m["speed_step_up_mps"]
    else:
        v = current
    top = m["speed_ceiling_mps"] - m.get("catchup_mps", 0.0)
    return round(min(top, max(m["speed_floor_mps"], v)), 3)
