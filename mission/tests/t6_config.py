"""
The T6-era settings, for the T6 regression tests (T7r2).

T7r2 changed several settings by decision (D46 hop margin 0.95, D48 c corridor fence,
D48 g speeds: cruise 9.5, ceiling 10.0, trip home 8.5). The T6 tests check MECHANISMS
(governor leash, turn catch-up, trickle recall rules, the T6 planner) with the values they
were written for. They now load those values from here, so every assertion stays exactly
as strict as before; the new values have their own tests (test_t7r2_*.py).
"""

import copy

from mission.settings import load_config

T6_VALUES = {
    ("speed_mps",): 8.5,
    ("speed_limit_mps",): 9.9,
    ("mission", "speed_ceiling_mps"): 8.8,
    ("mission", "speed_floor_mps"): 8.5,
    ("mission", "recall_speed_mps"): 7.0,
    ("planner", "hop_margin"): 0.8,
    ("mission", "follow_lateral_m"): 26,
    ("mission", "catchup_mps"): 0.1,
    ("geofence",): {"x_min": -380, "x_max": 265, "y_min": -265, "y_max": 265, "z_max": 80},
}


def load_t6_config():
    cfg = copy.deepcopy(load_config())
    for path, value in T6_VALUES.items():
        node = cfg
        for k in path[:-1]:
            node = node[k]
        node[path[-1]] = copy.deepcopy(value)
    return cfg
