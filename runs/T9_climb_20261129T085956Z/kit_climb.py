# After the run only: climb rates from the kit's own 10 Hz pose log (true positions), D64 climb test.
import json, sys
from analysis.speed_check import read_kit_bag, summarise
kit, out = sys.argv[1], sys.argv[2]
tr = read_kit_bag(kit)
res = {"kit_pose_log": summarise(tr, 0.1)}
json.dump(res, open(out, "w"), indent=1)
print(json.dumps(res, indent=1)[:3000])
