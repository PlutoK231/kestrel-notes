"""T9 diagnosis (after a run only): landers that began an approach wait and never ended it.

Usage: python analysis/t9_stuck_landers.py <run folder> [<run folder> ...]
For each run: every approach_wait with no later approach_wait_end for the same drone, with its
first logged reason and time, plus the run's last logged time (so a gridlock at the end shows up).
"""
import json
import sys


def main():
    for run in sys.argv[1:]:
        open_w, last_t = {}, 0.0
        for line in open(run + "/events.jsonl"):
            try:
                e = json.loads(line)
            except ValueError:
                continue
            last_t = max(last_t, e.get("t_common_s", 0.0))
            k, n = e.get("kind"), e.get("node")
            if k == "approach_wait":
                open_w[n] = (round(e["t_common_s"], 1), e.get("reason"))
            elif k == "approach_wait_end":
                open_w.pop(n, None)
        print(run.split("/")[-1][-40:], "last t", round(last_t), "stuck:",
              {n[-2:].strip("_"): v for n, v in open_w.items()})


if __name__ == "__main__":
    main()
