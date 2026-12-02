"""Compare a dry / simulator run with its swap plan (T9 loop diagnostics, after a run only).

For every planned handover prints: planned launch, when the GCS sent the job (and how much later
than planned), the spare's actual takeoff (and its lateness against the sent time + the planned
lead), planned and actual handover time, and planned and actual landing of the tired drone.
A run whose spares take off late against the plan's spacing is off the plan: that is where the
planned separation margin is lost (T9-83).

Usage: python3 tools/t9loop/plan_vs_run.py <run folder> [max rows]
"""
import json
import re
import sys


def main(run, nmax=40):
    ev = [json.loads(line) for line in open(f"{run}/events.jsonl")]
    plan = []
    for line in open(f"{run}/swap_schedule.txt"):
        m = re.match(r"\s*(\d+) (\S+) beside\s+(\S+)\s+(\d+)\s+(\d+)\s+(\d+) (\S+)\s+\d+s\s+(\d+)", line)
        if m:
            plan.append(m.groups())
    sent = {e["num"]: e["t_common_s"] for e in ev if e["kind"] == "job_sent"}
    ho = {e["num"]: e["t_common_s"] for e in ev if e["kind"] == "handover"}
    takeoffs, lands = {}, {}
    for e in ev:
        if e["kind"] == "takeoff":
            takeoffs.setdefault(e["node"], []).append(e["t_common_s"])
        if e["kind"] == "landed":
            lands.setdefault(e["node"], []).append(e["t_common_s"])

    def f(v):
        return "   -" if v is None else f"{v:5.0f}"

    print(" #  pos spare plan_off sent (late) takeoff (wait) plan_H  H (late) tired plan_land land")
    for n, pos, spare, off, _inp, hov, tired, land in plan[:nmax]:
        n = int(n)
        s, h = sent.get(n), ho.get(n)
        tk = [x for x in takeoffs.get(spare, []) if s is not None and x >= s - 1]
        ld = [x for x in lands.get(tired, []) if h is not None and x >= h]
        print(f"{n:2d} {pos:>3} {spare[-2:]:>5} {int(off):5d} {f(s)} ({f(s - int(off) if s else None)})"
              f" {f(tk[0] if tk else None)} ({f(tk[0] - s if tk else None)})"
              f" {int(hov):5d} {f(h)} ({f(h - int(hov) if h else None)}) {tired[-2:]:>5}"
              f" {int(land):5d} {f(ld[0] if ld else None)}")


if __name__ == "__main__":
    main(sys.argv[1], int(sys.argv[2]) if len(sys.argv) > 2 else 40)
