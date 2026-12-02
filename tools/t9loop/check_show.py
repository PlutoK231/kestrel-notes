"""T9 diagnosis (after a run only): print a run's t9_check.json, one line per check, cut short.

Usage: python3 tools/t9loop/check_show.py <batch run folder with t9_check.json> [max chars per line]
Example: python3 tools/t9loop/check_show.py runs/t9_batches/b019/s2 500
"""
import json
import sys


def main():
    path = sys.argv[1].rstrip("/") + "/t9_check.json"
    width = int(sys.argv[2]) if len(sys.argv) > 2 else 400
    check = json.load(open(path))
    for key, value in check.items():
        if isinstance(value, dict) and "checks" not in key and len(json.dumps(value)) > width:
            # a long section: one line per item inside it
            print(key + ":")
            for k2, v2 in value.items():
                print("   ", k2, json.dumps(v2)[:width])
        else:
            print(key, json.dumps(value)[:width])


if __name__ == "__main__":
    main()
