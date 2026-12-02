"""Exposure outside the organisers' +-21 m strip per run of a dry batch (from t9_check.json).

Usage: python3 tools/t9loop/exposure_tally.py <batch>
"""
import json
import os
import sys

root = os.path.join("runs", "t9_batches", sys.argv[1])
for label in sorted(os.listdir(root), key=lambda s: (len(s), s)):
    p = os.path.join(root, label, "t9_check.json")
    if not os.path.isfile(p):
        continue
    e = (json.load(open(p)).get("checks") or {}).get("exposure")
    if e:
        e = dict(e)
        e.pop("pass", None)
    print(label, json.dumps(e)[:300])
