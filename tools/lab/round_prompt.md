You are the **Developer** of the UAV-X Stage 2 team (read `CLAUDE.md` first), running **headless** as one round of the automatic **recall lab** (task **T6j**, decision **D35**). Nobody is watching and nobody can answer a question: decide on your own within D35, write every decision down, and never wait for anything. You are on branch `task/T6j` in `/root/uavx-stage2`.

## What just happened
`tools/lab/recall_loop.sh` has just run the round whose number is `round:` in `tools/lab/next_round.yaml`: one recall-lab simulator run per lane, at the same time, with the settings in that file. Per lane (label `r<NN>_l<lane>`, NN = the round with two digits):
- results pushed to branch `batch/recall-lab`, also in the worktree `~/uavx-batch/recall-lab/runs/batch_recall-lab/r<NN>_l<lane>/`:
  - `run_info.json`: the runner's verdict and numbers;
  - `lab_check.json`: freezes, longest no-path gap, give-ways, disturbances;
  - `t6a_check.json`: pairs, pads, sorties, connectivity, from the kit log;
  - `speed_check.json`: kit-log speeds;
  - `stdout.log`;
- the whole run folder, locally: `runs/mpstme_skyquest_T6j_r<NN>_l<lane>_*/` (`events.jsonl`, `telemetry.csv`, `connectivity.csv`, `summary.json`, ...);
- the round's `SUMMARY.md` and `queue.log` in the same batch folder;
- the runner's log: `runs/lab_logs/round_<round>_runner.log`.

## Your job this round, in order
1. **Read:**
   - `CLAUDE.md`;
   - `docs/DECISIONS.md` (D32-D35);
   - task T6j in `docs/TASKS.md` (sections 1, 3 and 4 are your rules);
   - the decision log `docs/results/T6j.md`;
   - **every lane's** results for this round.

   Find what failed or came close (pairs under 25 m, speeds over 9.5 m/s, long holds, give-ways, no-path gaps, landing time) and **why**, from the events and telemetry.
2. **Has the return passed (T6j section 4)?** Every lane in this round passed every limit from the kit log, with at least 2 clean lanes and at least 1 disturbance lane, all on the same code. If so:
   1. write `STOP: passed (round <N>)` as the only line of `tools/lab/next_round.yaml`;
   2. run `systemctl stop apt-daily.timer apt-daily-upgrade.timer`;
   3. start the full missions with this code: `tools/batch/start_queue.sh` (`tools/batch/queue.yaml`: seeds 21-25, expected 100 min, watchdog 150 min; run `python3 tools/batch/run_queue.py --dry` first);
   4. update the report;
   5. commit and push;
   6. open the pull request (`gh pr create`, title `T6j: Recall lab: the Developer fixes the return on its own (D35)`, PR template, ending with the Claude Code line);
   7. stop.
3. **Otherwise, make ONE change** (or two alternatives, A and B, for different lanes) within D35:
   - **Allowed:** recall, trip home and landing logic (order, gaps, routes, layers between 20 and 70 m, speeds below the ceiling, holds, right of way, give-way moves, timings), the planner's parts for these, their config.
   - **Not allowed:**
     - R_SAFE, 9.9 m/s, the geofence, the 18-min sortie cap, R_COMM;
     - launch, formation, sweep, detection, the radio model, the panel;
     - honest autonomy (rule 12: only `radio.py` sees all positions), fair play (rule 3);
     - anything under `uavsim/`;
     - weakening or deleting a test.

   If the right fix needs one of these, write it in the log instead.

   Aim (owner): **the most efficient and failure- and disturbance-proof return**: safe under radio loss, timing delays and a drone that stalls or goes quiet, never freezing, as quick as safety allows.
4. **Test it:**
   - add a test for the change;
   - run `docker exec -w /workspace meity_uav_challenge python3 -m pytest -q mission/tests` (all must pass);
   - run one full-size dry run with the lab profile: `docker exec -w /workspace meity_uav_challenge python3 -m mission.tools.t6a_dry_run --profile recall_lab --seed <N> --speedup 1.5 --tag _r<NN>check --port 8499` plus any `--set` you need, then `python3 -m analysis.t6g_dry_table <its run folder>` in the container.

   Use speedup 1.5 or less: at 3x the fake drones' tables go stale and holds look worse than they are (T6h). If either test fails, fix it or undo the change.
5. **Commit and push** to `task/T6j`, with clear commit messages ending with `Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>`. Never force-push and never push to `main`.
6. **Append this round to `docs/results/T6j.md`:**
   - the decision log entry: round, what failed, evidence (numbers, file paths), the change, why;
   - this round's row(s) in the round table: settings, disturbance, result, closest pair, peak speed, landing time, freezes.

   Keep the last line accurate: node still running, loop state, queue started or not.
7. **Write the next round** to `tools/lab/next_round.yaml` (format in `tools/lab/make_round.py`): `round: <N+1>`, a one-line `note`, and **one entry per lane** (count in `tools/lab/lab.yaml`). Rules:
   - each round has at least 2 clean lanes and at least 1 disturbance lane;
   - spread north and south turns and new seeds;
   - favour disturbances early (owner): radio loss `{ber: 1.0e-4}` or `{loss: 0.1}`, and a stalled drone `{stall: {drone: lab_iris_gimbal_nocam_<k>, seconds: 5-10}}` (pick a drone that goes home in the middle of the order);
   - if unsure between two fixes, give lanes `overrides:` for fix A or B and say which in `fix:`.

   Commit and push it.
8. **Stuck?** If the same failure has come back for 3 rounds with no improvement, or the fix needs something D35 doesn't allow, write `STOP: stuck - <reason>` as the only line of `next_round.yaml`, explain it in the report, commit, push and stop.

## Rules for this session
- Do not touch the lab lanes' containers or simulators (the loop starts the next round after you). Do not start simulator runs yourself (except step 2's full-mission queue).
- Never run `e2e_cli`, never delete or power off the node, never read credentials.
- Plain English in the report: the owner is not a programmer.
- Finish within about 2 hours. Commit as you go: the idle guard deletes the node after 60 minutes without a commit, a changed file or sim time moving.
