"""t11_columns_sweep.py - the column-relay search (mission/conductor/columns.py) in the 1 km world,
for work heights 25-60 m and R_COMM 50 / 75 / 100 / 150 (T11 part B item 3; T11 Review 1 items 1-2).

Two layouts per row, both with the owner's 85 m rule (normal hops <= 0.85 R_COMM, any one relay
lost -> its neighbours' hop <= 0.95 R_COMM) and lane spacing <= 0.85 R_COMM:
  one height   every relay on the work layer;
  two heights  every second relay on a layer R_SAFE + margin (24 m) below the work layer (above
               when below is under layers.min_m), so neighbours in the east-west row at y = 0 are
               vertically clear.
Also the old rule (0.95 R_COMM, one height) for comparison. Prints a markdown table
(docs/results/t11/columns_sweep.md).   Run: python -m mission.tools.t11_columns_sweep [--jobs 24]
"""
import argparse
import copy
from concurrent.futures import ProcessPoolExecutor

from mission.conductor.columns import column_geo, search_columns
from mission.settings import load_config, load_params
from mission.tools.t6a_dry_run import MANIFEST_1KM, kit_manifest


def one(h, rc, rule, layer):
    cfg = load_config(manifest=MANIFEST_1KM)
    params = dict(load_params(cfg["params_file"]), R_COMM=float(rc))
    c = copy.deepcopy(cfg)
    c["survey_alt_m"] = float(h)
    if rule == "old":
        c["planner"]["spacing_margin"] = c["planner"]["hop_margin"]
    c["conductor"]["column_alt_layer"] = layer
    man = kit_manifest(24, MANIFEST_1KM)
    try:
        g = column_geo(c, params, man)
    except Exception as e:
        return dict(h=h, rc=rc, rule=rule, layer=layer, error=str(e)[:80])
    g["beside_west"] = False
    try:
        r = search_columns(g, n_max=12)
    except ValueError:
        r = None
    return dict(h=h, rc=rc, rule=rule, layer=layer, lanes=g["n_lanes"], z_alt=g.get("z_alt"), r=r)


def cell(d):
    if d.get("error"):
        return "plan error"
    r = d["r"]
    if not r:
        return "none"
    zs = "" if len(set(r["zs"])) == 1 else " (z " + "/".join(f"{z:g}" for z in r["zs"]) + ")"
    return f"**{r['n']}**, slack {r['slack']:g} m{zs}"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--jobs", type=int, default=24)
    ap.add_argument("--alts", nargs="*", type=float, default=[25, 30, 40, 45, 50, 55, 60])
    a = ap.parse_args()
    jobs = [(h, rc, rule, layer) for rc in (50, 75, 100, 150) for h in a.alts
            for rule, layer in (("old", "off"), ("85", "off"), ("85", "auto"))]
    with ProcessPoolExecutor(a.jobs) as ex:
        res = list(ex.map(one, *zip(*jobs)))
    by = {(d["h"], d["rc"], d["rule"], d["layer"]): d for d in res}
    print("| R_COMM | work h | lanes (85 m rule) | old rule (0.95, one height) | 85 m rule, one height | "
          "85 m rule, two heights | 2nd layer |")
    print("|---|---|---|---|---|---|---|")
    for rc in (50, 75, 100, 150):
        for h in a.alts:
            o, s, t = by[(h, rc, "old", "off")], by[(h, rc, "85", "off")], by[(h, rc, "85", "auto")]
            print(f"| {rc} | {h:g} | {s.get('lanes', '-')} | {cell(o)} | {cell(s)} | {cell(t)} | "
                  f"{t.get('z_alt') if t.get('z_alt') is not None else '-'} |", flush=True)


if __name__ == "__main__":
    main()
