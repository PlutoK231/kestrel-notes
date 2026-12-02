# The submission package (the organisers' Q4 list)

The organisers ask for the source, scripts, models, communication model, config and parameter files,
and logs. `tools/package.sh [RUN_FOLDER ...]` makes all of it in `dist/`:
- the source archive (the repo at one commit);
- the logs of the runs named;
- the Docker image.

| Q4 item | Where it is | In the image | In the source archive |
|---|---|---|---|
| **Source** | `mission/`: the planner `mission_plan.py`, the agents `agents/`, detection `detect.py`, radio `radio.py`, safety `safety.py`, fleet `fleet.py`, the panel `panel/` | yes, `/workspace` | yes |
| **Scripts** | `tools/demo.sh` (one command per mission), `tools/check_run.sh`, `tools/sim_down.sh`, `start_container.sh`, `tools/t12/plan_fleet.py` (the fleet from `test/params.yaml`), `analysis/` (checks after a run) | yes | yes |
| **Models** | The kit's registry plus our two vehicle types: `uavsim/registry/vehicles/iris_gimbal_4k.yaml` (4K camera, on the surveyors) and `lab_iris_gimbal_nocam.yaml` (camera-free, on the relays and the spare). The scenario is made per run from the plan: `tools/t12/plan_fleet.py`. | yes, with the kit's built plugins | yes |
| **Communication model** | `mission/radio.py`: range R_COMM in 3D, bit errors, packet loss, latency, multi-hop relaying; settings in `mission/config/mission.yaml` (`radio:`) | yes | yes |
| **Config and parameter files** | `test/params.yaml` (R_SAFE, R_COMM, T_MAX_BATTERY, read at every start) and `mission/config/mission.yaml` (everything else) | yes | yes |
| **Logs** | Per run, our `runs/mpstme_skyquest_<tag>_<time>/`: `summary.json`, `events.jsonl`, `telemetry.csv`, `connectivity.csv`, `packets.csv.gz` (every hop with its 3D distance), `team_log/` (the LOGGING.md records), `t7r2_check.json`. Plus the kit's own log `uavsim/uavsim_runs/<team>_<time>.tar.gz`. | written at run time | `tools/package.sh RUN` adds them |

**Changing R_COMM, R_SAFE or the battery:** edit `test/params.yaml`. `tools/demo.sh` then makes the fleet that plan needs. If two sorties do not fit, the planner flies a smaller plan and says on its first line (`PLAN: ...`) what is not swept (T12-33).

**Image check (2 Dec, `2bb80310`):**
- `docker build` took 124 s, with the organisers' image already pulled.
- Inside the image, without the repo folder, every file above was present and the kit's plugins were built.
- `plan_fleet.py` planned 18 drones; `mission/tests/test_t12_two_sortie.py` passed 9 of 9.
