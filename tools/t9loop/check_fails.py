import json, sys
c = json.load(open(sys.argv[1] + "/t9_check.json"))
w = int(sys.argv[2]) if len(sys.argv) > 2 else 900
for f in c["failures"]:
    for k, v in f.items():
        print(k, json.dumps(v)[:w])
print("breach_tags", json.dumps(c.get("breach_tags"))[:1500])
