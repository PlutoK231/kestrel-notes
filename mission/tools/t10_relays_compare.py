#!/usr/bin/env python3
"""
t10_relays_compare.py - T10 Review 1 item 3 (Dev 2): chain vs column relays with Dev 1's runner.

    python -m mission.tools.t10_relays_compare chain 4      -> one JSON line (Dev 1's evaluate()
    python -m mission.tools.t10_relays_compare columns 4       plus relay / lane handover counts)

Dev 1's runner (mission.tools.t10_conductor_fast: make / run / evaluate) is used unchanged. For
"columns", geometry.build_planner applies mission/conductor/columns.py (Dev 1's T10-A15; the
Review 1 table at cb21cc47 was made with the same wiring put around build_planner from outside). The handover counts wrap try_handover (they only count, nothing changes).
"""
import json, sys, time
import numpy as np
import mission.tools.t10_conductor_fast as F
layout, seed = sys.argv[1], int(sys.argv[2])
t0 = time.time()
# both layouts through the one switch (geometry.build_planner applies columns.py for "columns", T10-A15)
c = F.make([f"conductor.relays={layout}"])
ho = {"relay": [0, 0], "surveyor": [0, 0]}          # [granted, refused] per position kind
own_try = c.try_handover
def counted(j, *a, **k):
    r = own_try(j, *a, **k)
    ho[j["pos"][0]][0 if r else 1] += 1
    return r
c.try_handover = counted
ms = F.run(c, seed)
m = F.evaluate(c)
m.update(relay_handover_granted=ho["relay"][0], relay_handover_refused=ho["relay"][1],
         lane_handover_granted=ho["surveyor"][0], lane_handover_refused=ho["surveyor"][1],
         relay_jobs=sum(1 for j in c.jobs if j["pos"][0] == "relay"),
         relay_jobs_done=sum(1 for j in c.jobs if j["pos"][0] == "relay" and j["state"] == "done"))
m.update(seed=seed, layout=layout, tick_ms_mean=round(sum(ms) / len(ms), 1), tick_ms_max=round(max(ms), 1),
         tick_ms_p99=round(float(np.percentile(ms, 99)), 1), wall_s=round(time.time() - t0, 1))
print(json.dumps(m, default=str))
