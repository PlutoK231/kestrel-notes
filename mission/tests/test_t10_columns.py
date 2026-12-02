"""T10 Review 1 item 3 (Dev 2): column relays written into T9's planner (mission/conductor/columns.py)."""
import copy
import math

import numpy as np

from mission.conductor.columns import apply_columns
from mission.conductor.geometry import build_planner
from mission.settings import load_config, load_params
from mission.tools.t6a_dry_run import kit_manifest


def test_columns_replace_the_chain_and_free_the_fourth_relay():
    cfg = copy.deepcopy(load_config())
    cfg["conductor"]["relays"] = "chain"       # (columns are the default since Review 2: start from the chain here,
    params = load_params(cfg["params_file"])   #  so that this test applies the columns itself)
    man = kit_manifest(24)
    sp, spares, ccfg = build_planner(cfg, params, man)
    keys = sorted(sp.roster["relay"])
    fourth = sp.roster["relay"][keys[-1]]
    new = apply_columns(sp, spares, ccfg, man)
    assert len(sp.roster["relay"]) == 3 and fourth in new and len(new) == len(spares) + 1
    gcs = np.array(sp.plan.gcs_xyz[:2], float)
    hop = 0.0
    for i in range(0, sp.grid.n, 7):
        P = [sp.relay_place(i, k) for k in sorted(sp.roster["relay"])]
        assert [round(float(p[0]), 1) for p in P] == [-310.0, -278.0, -247.0]      # fixed x
        assert math.isclose(float(P[2][1]), 0.65 * float(sp.ly[i]), abs_tol=1e-6)  # y follows the line
        chain = [gcs] + P + [np.array((sp.plan.x_near, sp.ly[i]))]
        hop = max(hop, max(float(np.hypot(*(b - a))) for a, b in zip(chain, chain[1:])))
        # the beside points come from the same arrays (T9's relay_side_xy)
        s = sp.relay_side_xy(i, keys[0], +1)
        assert abs(float(np.hypot(*(s - P[0]))) - sp.sc.relay_side_m) < 1e-6
    assert hop <= float(params["R_COMM"])
