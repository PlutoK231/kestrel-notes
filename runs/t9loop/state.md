# T9 loop state (read and update every round; D56)

## Ladder position
- **Rung 1 (dry runs): STARTED 28 Nov 06:15 IST** - first complete schedules (rev2_t80_106 gap 50 seed 106;
  rev2_m4g gap 45 seeds 9, 14), rebuild passes. Clean consecutive seeds so far: **0** (b001-b003 INVALID,
  T9-82; b004 16 VALID runs, all FAIL -> T9-83 fixed; b005 = b004 on the T9-83 code: 16 FAIL (6 geofence
  at the V's narrow end, 9 separation, 1 ran to lab end off-plan) -> T9-84 searches + T9-85 fixed).
- **Dry-batch sizing rule (T9-82): at most 16 full-size dry runs at once, speed 1.0, and nothing else heavy
  (no search) while they run. Check the health column (INVALID rows do not count).**
- V width in use: **+-100 m (D55 step 2, T9-86, from b007 on); +-120 m (step 3, T9-108) in search
  rev2_ma from 28 Nov 22:00 IST**. Exposure: no full runs yet.
- b007 READ: 16 FAIL at 680-695 s (11x 0 vs 23 = T9-87, 4x _4 vs 22 = T9-88, s2 10 vs 16 at 1071).
- b008 (= b007 on T9-87 + T9-88 code): stopped by the owner 11:15 IST, 15/16 FAIL (see below). b009 running.

## Round 10:22-10:50 IST 1 Dec (backstop after a machine restart at 10:17 IST; Fable 5.2) - THE NEWEST, READ THIS ONE FIRST
- Watcher check 10:23 IST: the restart had killed every watcher; the backstop had restarted b031, b031r, b031x, b032 (20 runs
  at once). b031 + b031x stopped again (STOPPED files; backstop.sh now skips STOPPED batches, T9-195). b031r stopped 10:31
  (b032 answered it). Watchers re-armed and checked alive: watch-b032 pid 4102 (target runs/t9_batches/b032/DONE), watch-b033
  pid 5662 (target runs/t9_batches/b033/DONE). Backstop timer: next run within 10 min - OK. Disk 33 GB free (87 % used:
  run tools/t9loop/compress_old_runs.sh soon; see memory disk-full-recovery).
- b032 READ at 10 of 12 (s4, s12 re-flying after the restart; no READ file yet - it has no DONE): 0/10 at 20 m and 19 m, but
  landed 10/10, pads 10/10, coverage 5/10 failed (b030: 12/12). T9-178/179 off confirmed -> mission.yaml hold_brake false,
  hold_extra_m 1.0 (T9-193). READ files written for b024 b025 b026 b028 b029 b030 b030x r007 (all read by the interactive
  sessions before).
- Fixed: T9-192 (climb to 74 m slows before its top; 9/10 runs over the 80 m limit), T9-194 (end: reserved formation pads
  not given to a late handover + trickle pad check; s7/s8 landed on a parked drone). Tests 589. Commit 0a097811.
- b033 RUNNING from 10:32 IST = b032 + T9-192 + T9-194, seeds 1-16, procs 14 (+ b032's last 2 = 16). tmux batch-b033.
- NOT DONE: replay r008 on T9-192/194 (would exceed 16 runs at once) - run `replay.py batch r008 --quick --procs 4` when
  b033 is read and fewer than 12 runs fly.
- NEXT: read b033 + b032's last two: `bash tools/t9loop/py.sh tools/t9loop/batch_read.py b033` (every failed check per run, in short).
  `t9_jams.py b024 b025 b026 b028 b029 b030 b030x b032 b033` (takes ~5 min: run it in the background). Expect: no z > 80
  geofence rows, no "monitor" breaches at the pads. Then, in this order:
  1. Relay handovers in the V swing (hops 10/10, relay pair 19-22 10-19 m at ~880-915 s in 4/10): d56 has handover 6
     (place 2, plan 654 s) and handover 8 (place 1, plan 714 s) both mid-swing (line turns at plan 630 / 683 / 736 s) and
     60 s apart on neighbouring places. The on-station relay 19 was held 4 times in 35 s by spare 22 coming down beside
     place 1, fell behind even place 1, then accelerated at 22 (hold fired at 32.6 m, fake autopilot flew 15 m past the
     hold's stop point). Design change to try: neighbouring relay places' handovers far apart in time, the spare's side
     point on the side away from the neighbouring relay; and a catching-up relay must not accelerate toward a still drone.
  2. Battery 10/10: drone 5's last sortie (take-off ~1,340 s) 1,170-1,540 s: the end lands the last drones at ~2,400-2,600 s.
  3. Home riders 15-19 m apart at 74 m along x = -240 (6/10); riders out 0 vs 11 near (-88, 17) at ~1,580-1,620 s (4/10).
  4. Coverage lane 3 at ~1,690-1,735 s (gap 45-205 s in 4 runs, 3-6 s in the rest).

## Interactive 03:35- IST 1 Dec
- REGRESSIONS FOUND (t9_jams.py check tables): T9-178 -> chain break 790-850 s (27/40 runs from b028, 0/36 before);
  T9-179 (live.hold_brake) -> coverage 12/12 failed (3-5/12 before; spares held 90 s on pads vs passing riders). Both OFF
  in b032 (batch file only; mission.yaml still has hold_brake true - flip it if b032 confirms).
- b032 RUNNING from 22:10 UTC (seeds 1-12), b031r (T9-179 still on, seeds 1-4) from 22:08. b031/b031x stopped.
- NEXT: t9_jams.py b024 b025 b026 b028 b029 b030 b030x b031r b032 (all three tables). If b032 confirms: hold_brake false
  in mission.yaml (+ test update NOT weakening: set the T9-179 test to switch it on explicitly).

## Interactive 02:05- IST 1 Dec (same owner instruction; Opus 5.5)
- b030/b030x READ: 0/12, 0/4. Regression table: climb-top and lander-vs-departing now 0 (also on new seeds). T9-188 (hold
  point ratchet, 0.3 m pairs), T9-189 (slide after old relay landed), T9-190 (degrade with stale clock), T9-191 (heard-occupied
  pads) fixed; tests 586.
- b031 + b031x RUNNING from 22:05 UTC; waiter bz1osaypb prints both summaries.
- NEXT: read b031/b031x: t9_jams.py b024..b031x, SUMMARY, the end_summary pad lists (T9-191's bookkeeping fault).
  Then the structural failures: relay handover 6->19 at 777 s in the V swing (hop break 810-830 s, all seeds) - move it
  out of the swing (D69 handover times); battery 1,100-1,175 s; geofence 0.1-0.3 m. Scratch: relayplaces.py b lab t1 t2.

## Interactive 00:50- IST 1 Dec (same owner instruction; Opus 5.5)
- OWNER (1 Dec): "make sure you are testing in such a manner that u don't unfix previous fixes". -> after EVERY batch run
  `analysis/t9_jams.py b024 b025 b026 b028 b029 b030 ...` (jam kinds batch by batch) and the full test suite.
- b029 READ: 0/12. T9-185 (lander climbs back up when a spare departs near its pad), T9-186 (fresh end wave pad), T9-187
  (finishing spare gives up by itself) fixed; tests 582. T9-184 (planner rule, off) still waiting.
- b030 (seeds 1-12) + b030x (seeds 13-16) RUNNING from 20:34 UTC; tmux batch-b030 / batch-b030x / watch-b030. r007 done.
- NEXT: read b030 + b030x: SUMMARY, t9_jams.py (all batches), longwait.py, the s4 1.05 m COMMAND pair if it recurs.

## Interactive 23:15- IST 30 Nov (same owner instruction; Opus 5.5)
- b028 READ: 0/12. b026's jams gone; three new ones: T9-181 (climb held for braking room past its own end; 6 runs),
  T9-182 (yielding lander stepped up only 12 m; s4/s9), T9-183 (end order: low near-pad spare last; s5). All fixed, tests 577.
- T9-179's cost: HOLD time doubled, spare take-off waits x5 (s2: 2,026 vs 376 s); handovers still on time.
- b029 RUNNING from 19:04 UTC = b028 + T9-181 + T9-182 (NOT T9-183); tmux batch-b029/watch-b029. r007 4 runs: 16 total.
- NEXT: read b029 (scratch longwait.py b029, frozen.py b029 3500, holdobey.py, t9_live_lag b029 b028). Then b030 with T9-183.
  If take-off waits stay x5: teach live_plan's pen() T9-181's rule (still drone beside a climb's end = no conflict).

## Interactive 22:00- IST 30 Nov (same owner instruction; Opus 5.5)
- b026 READ: 0/12; all HOLDs obeyed now; one lander jam per run -> T9-179 (planner braking-aware conflict) + T9-180 (pad
  booked while its tired drone flies home). Commit ea695a10, 574 tests.
- b027 STOPPED at 17:43 UTC (superseded). b028 RUNNING from 17:44 UTC = b026 + T9-178/179/180; tmux batch-b028/watch-b028.
  r007 runs 4 at a time (not 1): 12 + 4 = 16, add nothing.
- NEXT: read b028 (holdobey.py, long approach waits from the start of the run - stuck.py only looks after the end,
  t9_live_lag b028 b026, relay 19-22 breaches at ~870 s, job 21's ride).

## Interactive 21:30- IST 30 Nov (same owner instruction; Opus 5.5)
- b025 READ: 0/12. Better than b024 (26 handovers in 10/12 runs, worst pair 13.8 m, home lag median 5.7 s), but every
  run jams at the pads after the mission end. Cause T9-177 (FIXED, ed574b59): 79/80 take-off HOLDs arrived after the gate.
- T9-178 (428f85ef): look-ahead for relays on station only (relay 19 vs 22 at ~870 s in 5 runs). Not on in b026.
- b026 RUNNING from 21:55 IST (b025 + T9-177 + hold_extra_m 1.0), tmux batch-b026 + watch-b026.
- b027 QUEUED (file only: tools/t9loop/batches/b027.yaml = b026 + accel_ahead relays on station). Launch when b026 DONE
  (12 + 12 > 16). r007 still running (1 run at a time).
- NEXT: read b026 (holdobey: scratch holdobey.py, stuck.py, t9_live_lag b026 b025). Then launch b027.

## Interactive 20:15- IST 30 Nov (same owner instruction; Opus 5.5)
- b024 READ: 0/12 (20 m and 19 m), landed everyone 1/12, lag out 11->1.7 s median, home/pad worse. Cause: pad DEADLOCKS
  (s2/s10/s11 spare 12 vs drone 1 at ~970 s; s1/s5-s8 end: just-launched spare climbs into a lander waiting at 74 m).
- Review 12 did not pass -> Review 13 (D69) STARTED in mission/live_plan.py: step 1 = HOLD family (T9-175), T9-174 end fix.
  Commit b9506ce0, 569 tests. Replay tool (scratch, not in repo yet): GCS view rebuilt from a run's logs.
- b025 RUNNING (d56, seeds 1-12, holds + T9-174), watch-b025 armed. r007 still running (mixed code since ~19:00).
- NEXT: read b025 - SUMMARY.md, `analysis/t9_live_lag.py b025 b024`, count live_hold / hold_received, stuck pairs
  (drones still for > 300 s). Then D69 families: spare/pad choice, handover times, re-plan next handovers, GPU path.

## Interactive 18:50- IST 30 Nov (owner: "pull main, do T9 Review 12 (D67); build Review 13 (D69) ONLY if Review 12's dry batches do not pass"; Opus 5.5)
- main merged (D67, D68, D69). Review 12 item 4 done: docs/results/T9_speed_test.md (climb ~6.0 cap, descent 8.4 at 7, brake 7 m).
- T9-172 fixed (governor capped climbs at 3 m/s; fake caps now 6.1 / 8.7). T9-173: live planner mission/live_plan.py, swaps.live.enabled true.
- analysis/t9_live_lag.py <batch>: lag before/after. b023 (no live planner): median 27 s, p90 333 s.
- b024 RUNNING (d56, seeds 1-12, live planner on) + r007 = 16 runs. watch-b024 armed.
- NEXT: read b024 (t9_live_lag.py b024 b023, pass counts). If no pass -> Review 13: grow live_plan.py (candidate families
  spares/pads/holds/handover times, re-plan next handovers, GPU path) - do NOT write a second planner.

## Round 16:07-16:20 IST 30 Nov (backstop: r006, rev3_a unread; Opus 5.5) 
- Watcher check 16:08 IST: watch-b023 pid 674376 alive (target runs/t9_batches/b023/DONE); backstop timer next run in 9 min;
  disk 78 GB free - OK. 16:09 IST: r007 started (tmux batch-r007, 4 procs, 40 cases, one code), watch-r007 pid 676518 armed
  and checked alive (target runs/t9_batches/r007/DONE). 12 + 4 = 16 runs at once (T9-82 limit): do not add more.
- r006 READ: 0/148; gone 107, remains 1, new 169; 6/17 end cases landed; all valid. MIXED code (20 cases with the keep, 128
  without), so nothing kept or dropped on it (T9-170). Earlier lines saying "r006 WITH the keep" are wrong.
- rev3_a READ: 0 of 42.
- T9-171 OPEN: no planner radio check for the line stopping at any moment; d56 is not checked for it.
- NOTE: DO NOT edit mission code while r007 / b023 fly if it can wait: each case loads the code when it starts.
- NEXT (b023 round): as in the 05:10-16:00 entry below; check cut-offs at the end of the runs (T9-171).
- NEXT (r007 round): `replay.py compare r007`; compare the repeats with r006 for run-to-run noise.

## Round 02:42- IST 30 Nov (backstop: b022 finished, unread; Fable out of credits -> Opus 5.5) - THE NEWEST, READ THIS ONE FIRST
- Watcher check 02:43 IST: watch-r006 pid 559674 alive (target runs/t9_batches/r006/DONE; r006 at ~56 of 148);
  watch-b022 had fired (its file is gone); backstop timer next run in 9 min; disk 94 GB free - OK.
- b022 READ: **0/12 at 20 m, 0/12 at 19 m; landed everyone 6 of 12** (b021 2, b020 8). Breaches 8 COMMAND / 8
  PHYSICS (all PHYSICS at the forced landing after the 4,000 s lab limit); 5 runs no breach. Battery fails in all 12.
  The 6 runs that did not land: after the end (1,906 s) the relay chain is down to 2-3 relays (re-spaced at
  1,539 and 1,694 s), the far lanes (5-8) lose their radio path to the GCS (s20: drone 10 from 1,853 s to the
  end), never hear the RECALL or their HANDOVER (s13/s20/s24: job 24's early handover went to drone 10 while
  its spare 17 was still on the pad - GCS marked it "handed"), keep sweeping, and the GCS's end waits for them
  (end_wave_timeout at 2,806 s) while 9 drones queue on the 74 m home layer. = the old plan's tail (T9-147 /
  T9-164), fixed by the design (relays' last reliefs lasting the end), not by a run-time rule -> T9-165 logged.
- Timing feedback b022 -> TIMING.md (pad wait p90 +34, climb +11, ride +53, home +108; old plan, same as b021).
  Atlas b022. replay.py BATCHES/END_BATCHES + b022, library rebuilt.
- Design d43 (lever (b) of the design notes item 28, lanes 8-6 with two reliefs like lanes 5-2): building.

## Interactive 05:10-16:00 IST 30 Nov (owner: "go ahead with whatever you recommend until you get the solution to the full run"; Opus 5.5) - THE NEWEST, READ THIS ONE FIRST

- Design notes "Sixth try" (items 29-34): every lane lasts with two reliefs; the relays decide (at most two can have a
  third relief); d56 (relays 1 and 2 with two reliefs) is being built by tools/t9loop/design_reorder.py.
- Fixed: T9-167 pad use by its definition, relay gap enforced in designs; T9-166/T9-168 spare-flight options.
- Backup search rev3_a: 0 of 42 complete (best 27).
- DONE 16:00 IST: d56 COMPLETE AND PASSING (full_check + verify_saved). b023 = d56 on b020's seeds 1-12, watcher armed.
- b023 READ (17:15 IST, interactive): 0/12, landed everyone 1/12 - d56's spare chain breaks: tired drones home +150 s (p90)
  later than modelled, 99 job repairs. T9-170 fixed (lost-spare grace 30 s).
- WHY the trip home is late (TIMING.md, b020+b023): waits over the pad before landing 4,552 s, safety holds 2,678 s,
  pad/column waits before take-off 1,996 s - the run-time 24 m column check, because a run that falls behind makes the
  plan's spaced pad operations overlap (a feedback loop). So slack in the DESIGN is the lever, not one rule.
- NEXT: (1) cut the trip home's extra time at its causes; (2) redesign with the MEASURED timings (home_extra ~150 s p90,
  pad wait +34, ride slack +85) keeping d56's structure; (3) dry runs. See T9.md State 16:05-17:15.

## Interactive 01:10-02:40 IST 30 Nov (owner: "make the entire mission plan yourself"; Opus 5.5)

- Design d42: 30 of 33 handovers (both rounds + lanes 1/0 moved + all four relays' last reliefs, lasting the D63 end with
  a clean end). Open: last reliefs of lanes 8, 7, 6. Why and the levers: T9_design_notes.md "Fifth try" (items 26-28).
- NEXT: lever (a) - a second waiting point for lane spares - is the Developer's to build (D52); then retry lanes 8-6 on d42.

## Interactive 00:35-01:05 IST 30 Nov (owner: "b020 is the best, fix its battery yourself"; Opus 5.5) 

- T9-164 (planner): end need = trickle after D63's first wave + 60 s; clean end (`swaps.end.plan.home_by_end`); no relay
  handover after the end. New plans only (saved plans carry `end_plan`; rev2_ne flies unchanged).
- b020's plan cannot be patched at its tail (8 reliefs needed, 6 spares free) - see T9_design_notes.md "Fourth try".
- NEXT (design): third round in the trickle order S8 ... S0, R3 ... R0 (~52 s apart; needs from `t9_design.py --info`),
  starting from d37 rows 1-13 or so (b020's first round, rebuilt exactly with its own timings), then round 2 earlier.
- b022 and r006 still running with watchers; their rounds read them as usual.

## Round 00:03-00:50 IST 30 Nov (watcher: b021 finished; Opus 5.5)
- Watcher check 00:04 IST: watch-r006 pid 559674 alive (target r006/DONE); backstop timer next run in 7 min;
  disk 102 GB free - OK. 00:12 IST: b022 started (tmux batch-b022, 12 procs), watch-b022 pid 566142 armed and
  checked alive (target runs/t9_batches/b022/DONE).
- b021 READ: **0/12 at 20 m, 0/12 at 19 m; landed everyone 2 of 12 (b020: 8)**. Breaches 6 COMMAND / 9
  PHYSICS, 7 runs with none. 7 runs: 16/14 frozen at the gates from ~1,630 s (16 kept 90 s, lander 2 waited
  for 16 silently, 14's follow cap behind 2 = 0.47 m/s, then 16 climbed back into the tie) -> **T9-162:
  T9-161 OFF** (mission.yield_keep_s null). Lane 8 gap 35 s @~1,305 s in 9/12 (b020 7/12) = drone 4 waits
  for landers 11 then 5 next to its pad (old plan predates column_ops) -> T9-163 logged, design matter.
- Tests 553 pass. Commit 951f051 (+ report commit). replay.py BATCHES/END_BATCHES + b021, library rebuilt;
  timing feedback b021 -> TIMING.md (pad wait p90 +31, climb +11, ride +53, home +127); atlas b021.
- Running: **b022** (seeds 13-24, keep off, ~70 min), **r006** (148 cases, WITH the keep - started before
  T9-162; read its compare with that in mind).
- NEXT (b022 round): landed-everyone count; count 14/16-type gate ties (mutual_hold_yield in home_corridor
  near x -326); pass counts at 20/19 m. NEXT (design): the home layer at the gates (two drones at 74 m
  cannot pass at the gate x = -326) + lane 7's third relief on d34 + end battery T9-147.

## Round 23:21-23:30 IST 29 Nov (watcher: r005 finished; Opus 5.5)
- Watcher check 23:21 IST: watch-b021 pid 556513 alive (target b021/DONE), backstop timer next run in 9 min,
  disk 103 GB free - OK. 23:22 IST: r006 started (tmux batch-r006, 148 cases, 8 procs, ~10 h),
  watch-r006 pid 559674 armed and checked alive (target runs/t9_batches/r006/DONE).
- r005 READ (mixed code): 0/108 pass; old first breach gone 84, remains 1, 105 new; end cases 7/9 landed.
  Repeating new near-miss: 11 vs 13 at 1,925-2,002 s (~10 cases, 19.6-19.97 m), 13 vs 14 @1,443 s (2).
  REPLAY.md in runs/t9_batches/r005/. No code change this round.
- NEXT (b021 round): as below. NEXT (r006 round): `replay.py compare r006`; keep/drop T9-146..161 on it;
  check whether 11 vs 13 just after 1,906 s is still there (end phase, relay leaving vs relay staying).

## Round 22:44-23:00 IST 29 Nov (watcher: b020 finished; Fable out of credits -> Opus 5.5)
- Watcher check 22:45 IST: watch-r005 pid 470779 alive (target r005/DONE; r005 at 107 of 108, still
  writing at 17:21 UTC); watch-b020 had fired; backstop timer next run in 5 min - OK. Disk 107 GB free
  (r005.runner.log shows an old ENOSPC traceback from the 29 Nov 12:50 UTC disk-full; r005 carried on).
  22:53 IST: b021 started (tmux batch-b021, 12 procs), watch-b021 pid 556513 armed and checked alive
  (target runs/t9_batches/b021/DONE).
- b020 READ: **0/12 at 20 m, 0/12 at 19 m. 8 of 12 landed everyone** (b019: 3). 6 of 12 no breach at all
  (s2, s6, s7, s8, s11, s12). Breaches 14 COMMAND / 8 PHYSICS. EVERY run fails battery (8-10 drones over
  1,080 s, worst 1,540 s: the end takes ~850 s after 1,906 s; = T9-147, Manager finding, not changed).
  s5/s9 (+ s1/s11 partly): home-corridor live-lock relay 14 / surveyor 16 from 1,524 s -> T9-161 FIXED
  (stepped yielder keeps height + yield; mission.yield_keep_s 90, yield_keep_m 4). Hops 86-87 m at
  ~1,450-1,500 s (3 runs); 10 s radio losses of spares riding out just after the end (s2 #16, s7 #14/#8).
- Tests 552 pass. Commit b7806b8. replay.py BATCHES + b020, END_BATCHES + b020; library rebuilt.
  Timing feedback b020 -> TIMING.md (pad wait p90 +34 s, ride +53, home +154; old plan). Atlas updated.
- Running: **b021** (b020 seeds 1-12 on T9-161, 12 procs, ~70 min), **r005** (last case).
- NEXT (b021 round): do s5/s9 land everyone; look for `yield_keep_end` events (kept_s) and any new breach
  near a kept yielder; pass counts; then **T9-159** (radio_leash "back" through the hold); then the
  battery at the end (T9-147) in the DESIGN (last reliefs earlier / late launches home first).
- NEXT (r005 round): `replay.py compare r005` (mixed code), then `replay.py batch r006 --quick --procs 8`
  on the current code (now incl. T9-161) + watcher.

## Round 20:40-21:10 IST 29 Nov (watcher: b019 finished; Fable)
- Watcher check 20:41 IST: watch-r005 pid 470779 alive (target r005/DONE), r005 at 95 of 108 and flying;
  watch-b019 had fired; backstop timer next run in 8 min - OK. 20:49 IST: b020 started (tmux batch-b020,
  9 processes seen), watch-b020 pid 544718 armed and checked alive (target runs/t9_batches/b020/DONE).
- b019 READ: **0/12 at 20 m, 0/12 at 19 m. 3 of 12 landed everyone** (s2, s4, s11: first wave 295-329 s,
  last landing ~2,783 s). Breaches 28 COMMAND / 3 PHYSICS. Four groups of three:
  s5/s8/s9 = 1,290 s tie, relay 13 climbing out vs home rider 10 (T9-156 FIXED), then the radio leash flew the
  three queued riders into each other at 3,230 s, 0.74 m (T9-159 OPEN);
  s2/s4/s11 = relay 11 re-spaced to 15 m beside the leaving relay 13 (T9-157 FIXED: it waits at 49 m);
  s1/s6/s12 = three-way block over the pads at 870 s on the old plan (T9-160 OPEN, not patched by choice);
  s3/s7/s10 = 24 handovers, queue in the home corridor - NOT read in detail (do it if b020 shows it again).
- Fixes (tests 549 pass; PROVISIONAL until replay r006): T9-156 flight.climb_yield_rate + _vertical
  (swaps.yield_step_down_climb); T9-157 swap._end_wait_height in relay_work (swaps.end.relay_wait_high,
  relay_wait_gap_m); T9-158 analysis/t9_check.py reads end_wave_go as a pad booking. Commit ff84291.
- New tools: `python3 tools/t9loop/check_fails.py runs/t9_batches/<b>/<label> [width]` (each failed check
  + breach tags), `python3 tools/t9loop/check_show.py <same> [width]` (the whole t9_check.json, cut short).
- Shell: heredocs containing braces AND quotes are refused too - write the file with the Write tool to /tmp,
  then `cat /tmp/x >> file` or `python3 /tmp/x.py`. `timeout N bash tools/...` alone on a line is allowed.
- replay.py BATCHES + b019, END_BATCHES + b019; library rebuilt. Timing feedback b019: TIMING.md (pad wait
  p90 +35 s, home +152 s, ride +53 s; old plan - into the design). Atlas updated (b019).
- Running: **b020** (b019 seeds 1-12 on T9-156..158, 8 procs because r005 flies, ~100 min), **r005** (95/108).
- DESIGN: not touched this round (d34 = 28 placed, stops at lane 7's third relief). No search started.
- NEXT (b020 round): `python3 tools/t9loop/batch_kinds.py runs/t9_batches/b020 1900 end_summary,
  end_wave_done,end_wave_timeout,end_relay_wait_high,sortie_landed`; how many land everyone; is 11-13 gone;
  does the relay waiting at 49 m meet a spare riding out at 47 m (risk logged in T9-157)? Then **T9-159**:
  mission/agents/swap.py radio_leash "back" - its move must go through the hold with its real velocity and
  never start while home_queue says we are behind someone. Then s3/s7/s10's group if still there.
- NEXT (r005 round): `replay.py compare r005` (mixed code), then `replay.py batch r006 --quick --procs 8`
  on the current code + watcher; T9-146/147/152..154/156/157 are kept only if no old failure returns.
- NEXT (design, any round): as in the 19:18 round below (lane 7's third relief on d34, ideas a and c).

## Round 19:18-19:50 IST 29 Nov (watcher: b018 finished; Fable)
- Watcher check 19:18 IST: watch-r005 pid 470779 alive (target r005/DONE); watch-b018 had fired; backstop
  timer running (next run within 10 min) - OK. 19:30 IST: b019 started, watch-b019 pid 533185 armed and
  checked alive (target runs/t9_batches/b019/DONE); watch-r005 still alive; backstop next run in 8 min.
- b018 READ: **0/12 at 20 m, 0/12 at 19 m.** 11 runs reached the end (1,906 s) and every one hit
  end_wave_timeout (900 s), then lab_end_time with 3-16 drones waiting for GO HOME; s7 stopped at 25 min
  on a geofence exit. Breaches 30 COMMAND / 15 PHYSICS (the PHYSICS ones all at the forced landing ~4,160 s).
- Three plain bugs fixed (tests 543 pass; PROVISIONAL until replay r006):
  T9-152 swap_gcs._end_wave: "relieved" = only a handover since the drone's last take-off (was: ever).
  T9-153 swap_gcs.grant + swap.messages: GO HOME after the end carries ranks -> home_rank (pad-gate order).
  T9-154 swap.claim_takeoff: a lander (claim_hold set) keeps sending its hover point while it waits.
  Commits 157244f, 60719db.
- New tools: `python3 tools/t9loop/kinds_after.py <run> <t_from> [kinds] [t_to]`,
  `python3 tools/t9loop/batch_kinds.py runs/t9_batches/<b> <t_from> <kinds> [t_to] [max]`.
- Shell: commands with shell variables, sub-commands, for-loops or inline Python with braces are REFUSED in
  headless rounds; use literal paths, `bash tools/t9loop/py.sh ...`, helper scripts, the Edit tool.
- replay.py BATCHES + b018, END_BATCHES + b018; library rebuilt. Timing feedback b018: TIMING.md (pad wait
  p90 +33 s, home +122 s; old plan - goes into the design, no search). Atlas updated.
- Running: **b019** (b018 seeds 1-12 on T9-152..154, 12 procs, ~70 min), **r005** (80+/108).
- DESIGN (Review 11): d24-d36, notes 16-25 in docs/results/T9_design_notes.md (READ THEM). **d32 = second
  round complete (26 placed); d34 = 28 placed** (+ relay 3 third 1,785 s, lane 8 third 1,765 s). Stops at
  lane 7's third relief (separation 16-17 m planned at every time 1,800-1,890 s). Relays 1/0/2 third reliefs
  fit broadly after d34 (scan). No search started; last resort NOT called.
- NEXT (b019 round): `batch_kinds.py runs/t9_batches/b019 1900 end_summary,end_wave_go,end_wave_timeout,
  end_wave_done,sortie_landed` - does the wave clear without the time-out and does everyone land? Pass counts
  20 m / 19 m, breach tags, timing feedback; fix what breaks next (plain bugs only). Still open before the end:
  spares riding out side by side ~920 s (s7, s8: 16-18, 19.3 / 17.6 m) - old plan rev2_ne.
- NEXT (r005 round): `replay.py compare r005` (say it is mixed code), then `replay.py batch r006 --quick
  --procs 8` on the current code + watcher; T9-146/147/152/153/154 are kept only if no old failure returns.
- NEXT (design, any round; a build takes 10-40 s, a scan ~4 s per time when the cores are busy): lane 7's
  third relief on d34 - ideas (a) two reliefs for lanes 8 and 7 (first relief 12-20 s later), (c) relay 3's
  third one pass earlier; then relays 1, 0, 2 third reliefs (they fit broadly). Complete -> t9_design.py
  writes d<NN>.json + verify -> next batch = 12 plain seeds on it (`swaps.schedule_file=runs/swap_plans/
  design/d<NN>.json` plus the design's own `set:` lines).

## Round 17:16-18:30 IST 29 Nov (backstop: rhythm_c unread; Fable)
- Watcher check 17:17 IST: watch-b018 pid 509129 alive (target b018/DONE), watch-r005 pid 470779 alive
  (r005/DONE); backstop timer next run in 9 min - OK. Checked again 18:12 IST after the restarts: both alive.
- rhythm_c READ: 0 of 12 complete (best 33 handovers, G 40 / t1 400, then out of mission time).
- **DISK FULL at ~18:00 IST (T9-150):** 243 GB at 100 %, 469 dry-run folders of ~1 GB. b018 and r005 died
  (Errno 28). Fixed WITHOUT deleting: gzip of tables.csv + links.csv in runs older than 3 h (0 -> 122 GB free);
  dry_batch.py now gzips them after each run's checks and refuses to start without room (DISK_FULL note).
  `rm -rf` is DENIED by the permission settings - do not work round it; `bash tools/t9loop/compress_old_runs.sh`
  is the way. If the disk is ever at 0 again: command output is lost too - run things in tmux and write to
  /dev/shm, read that file with the Read tool.
- b018: seed 7 done (FAIL, 19.31 m, ended on "SAFETY BREACH" after 25 min - check why a dry run stopped on a
  breach, D57 says they fly on); the other 11 restarted by the backstop 18:07 IST (session batch-b018-1237).
  r005: 60 of 108 done before the crash, the other 48 restarted 18:11 IST (session batch-r005). r005 is MIXED
  CODE (13:40 IST and evening) - use r006 on one code state to judge T9-146 / T9-147.
- DESIGN (Review 11): d14-d23, notes 9-15 in docs/results/T9_design_notes.md (READ THEM). d16 = first round
  13 of 13 (lanes first, relays 420-549 s after them). d23 = 21 placed, stops at lane 4's second relief
  (take-off ~1,235 s inside six landings 1,207-1,364 s). No search started; last resort NOT called.
- Tests 540 pass. Commits 86c7816 (T9-150) and this round's report commit.
- NEXT (b018 round): pass counts 20 m / 19 m, D63 end figures, timing feedback; why did s7 stop at 25 min.
  NEXT (r005 round): `replay.py compare r005` (say it is mixed code), then `replay.py batch r006 --quick
  --procs 8` on the current code + watcher.
  NEXT (design, any round with cores free - a design run takes 10-20 s on one core): continue from d23 at lane 4
  (ideas a-c at the end of the notes' second-try section); then lanes 3-0, the thirds for lanes 8, 7 and the
  four relays. Complete -> t9_design.py writes d<NN>.json + verify -> b019 = 12 plain seeds on it
  (`swaps.schedule_file=runs/swap_plans/design/d<NN>.json` plus the design's own `set:` lines).

## Round 15:52 IST 29 Nov (watcher: e006 finished)
- Watcher check 15:53 IST: watch-r005 pid 470779 alive (r005/DONE), watch-rev2_ua pid 489465 alive
  (rev2_ua/DONE), watch-rhythm_b pid 493910 alive (rhythm_b/DONE); watch-e006 had fired; backstop timer
  next run in 3 min - OK. Later: watch-e007 pid 498318 armed and checked alive (target e007/DONE).
- e006 READ: s2/s3/s4 everyone landed WITHOUT end_wave_timeout (wave 297/304/338 s, last landing
  858-867 s after the end, 0 breaches, closest 20.8-23.1 m); FAIL only on sweep_window (expected) and
  battery (5 drones per run > 1,080 s, worst 1,316 s -> T9-147, Problems item 3, NOT built).
  s1: no summary.json (60 min limit): deadlock from 878 s, drone 4 (landing, yielded at 55 m) vs spare
  18 (job_out at 47 m, path 21 m beside the column) -> T9-146.
- T9-146 (commit 95c63d3, tests 538): flight.py descent_yield_rate + swap.py yield_priority (lander
  yields) + swaps.yield_climb_descent. PROVISIONAL: replay not run (cores full, r005 still flying).
- replay.py BATCHES + b017, END_BATCHES + b017, e006 (e006 s1 gave no case: no summary); library rebuilt.
- Timing feedback: the tool takes b* batches only (e006: 0 jobs); TIMING.md regenerated for b017.
- Running: **e007** (e006 again on T9-146, 4 procs), r005 (46/108), rev2_ua (28/36, 0 complete),
  rhythm_b (3/84, 0 complete). Cores 26 of 28: no b018 started.
- NEXT (e007 round): s1 ended with everyone landed? `drone_events.py <run> 4` around 880 s: was there a
  mutual_hold_yield by the lander and did the spare pass? Any new breach near the pads (a lander
  stepping up)? If e007 is clean on separation, build Problems item 3 (a) (a grounded job whose tired
  drone is short is flown: swap_end.end_decisions "grounded" branch + the GCS/spare side) and (b)
  (trickle starts when the wave is clear of the corridor, not landed), then e008.
- NEXT (r005 round): `replay.py compare r005` vs r004; then `replay.py batch r006 --quick --procs 8`
  on the T9-146 code + watcher; T9-146 is kept only if no old failure returns.
- NEXT (rev2_ua / rhythm_b rounds): as written in the 15:28 round below (complete plan -> b018; none ->
  b018 on the b017 plan once cores are free: 12 plain seeds, full length, procs 12).

## Interactive 15:55-17:25 IST 29 Nov (Fable; Reviews 10/11, D65/D66)
- Rounds run on Fable (round.sh / xreview.sh); xreview only on new commits. Sweeps rhythm_b, rev2_ua STOPPED (D66).
- e006 / e007 READ (T9-146 by the 15:52 round, T9-147 by this session). b018 running (12 seeds, plan rev2_ne,
  today's code; watch-b018), r005 running (watch-r005).
- DESIGN (Review 11): read docs/results/T9_design_notes.md FIRST. Tool: mission/tools/t9_design.py; designs in
  runs/swap_plans/design/ (d10, d09, d11 are the best partials). NOT complete. Do NOT start t9_search / t9_rhythm.
- NEXT (b018 round): read b018 (pass counts 20 m / 19 m; D63: end branches, first-wave and trickle lengths, last
  landing, any end_wave_timeout; timing feedback incl. trip-home stages vs b014-b017). Then continue the DESIGN:
  at most ten more designs using notes fact 7 (pad sides) and three reliefs for the relays; a complete one ->
  t9_design.py saves <name>.json + verify -> b019 = 12 plain seeds on it. If none completes: say so in the report
  (Review 11 item 3) and run the last resort ONCE: t9_search with D64 timings + swaps.land_options=12 +
  swaps.gate_waits_s to 60 + swaps.timing.column_ops=true, 11 spares, gaps 47/49/52, seeds 0-7.
- Round lock RELEASED at the end of this session.

## Round 15:28 IST 29 Nov (watcher: rhythm_a finished)
- Watcher check 15:29 IST: watch-e006 pid 487006 alive (target e006/DONE), watch-r005 pid 470779 alive
  (r005/DONE), watch-rev2_ua pid 489465 alive (rev2_ua/DONE); backstop timer next run in 7 min - OK.
  15:36 IST: watch-rhythm_b pid 493910 armed and checked alive (target runs/swap_plans/rhythm_b/DONE);
  rechecked 15:45 IST after the sweep was restarted (11 spares first): all 4 watcher pids alive.
- rhythm_a READ: **0 complete of 765** strict-rhythm attempts (420 stop after 2 handovers, 270 after 4;
  best 15 at 10-11 spares, G 56, t1 450). Stops at relay 3 (3rd) or surveyor 1 (5th) on planned
  separation between two handovers' flights / surveyor hold / relay radio, 300-500 s before the deadline.
- T9-145 (commit 1e1e67f, tests 534): schedule_rhythm waits (swaps.rhythm_defer_max) and empty beats
  (swaps.rhythm_empty_beats), t9_rhythm.py --shift-frac. Planner only: no replay needed.
- Trial (10 spares, shift 0.3 G, 2 waiting, 1 empty): 10-17 handovers, then lanes 6-8 past their deadline.
- First 11-spare rows (caps 3 waiting / 2 empty; rhythm_caps3_2_rows.tsv): best 24 handovers (G 40, t1 450),
  but 3 of 6 attempts stopped on MY caps (4 waiting on one beat at ~670 s, deadline 1,015 s), not on a
  real limit -> sweep restarted 15:48 IST with caps 6 waiting / 3 empty beats and a tighter grid.
- Running: **rhythm_b** (G 40-52:2, t1 400-500:20, spares 11 10, shift 0.5 G, 6 waiting, 3 empty beats,
  84 attempts, 6 procs, ~1.5 h), rev2_ua (15 rows, 0 complete), e006 (3/4 back), r005 (34/108 back).
  No dry batch started: cores full, no new plan.
- NEXT (rhythm_b round): any ok_*.json with verify true -> b018 (12 plain seeds, full length, procs 12)
  on it + timing feedback. None: write "rhythm not feasible with <= 11 spares" with the best G / fleet /
  stopping check; if the stops are deadline misses of lanes 6-8, try the order with the far lanes
  earlier (schedule_rhythm(order=...)) or G 36-40 for round 1 only before giving up.
- NEXT (e006 round): everyone landed WITHOUT end_wave_timeout? (3 back: FAIL battery + sweep_window,
  0 breaches - read why.) NEXT (r005 round): `replay.py compare r005` vs r004.
- NEXT (rev2_ua round): complete plan -> b018 as above. If neither search gives a plan: b018 on the b017
  plan to measure T9-141 (trip home after) and the D63 end on the current code.

## Round 13:34 IST 29 Nov (backstop: b016 r004 unread)
- Watcher check 13:35 IST: watch-e005 pid 467304 alive (target e005/DONE); watch-rev2_tg 467764 and
  watch-rev2_th 467776 alive; backstop timer next run in 9 min - OK. Later (13:41 IST): rev2_tg/rev2_th
  searches + watchers stopped (answered, STOPPED files); watch-r005 pid 470779 and watch-b017 pid
  471577 armed and checked alive (targets r005/DONE, b017/DONE).
- b016 READ file written (read in the interactive session: 0/12 at 20 m and 19 m). Timing feedback on
  b016: runs/t9loop/atlas/TIMING_b016.md (pad wait p90 +35 s, home p90 +143 s: pad approach waits).
- r004 READ: 61 cases, 0 pass, gone 54, remains 0, new 91 (COMPARE.md in its folder).
- rev2_tg (column_ops alone) 0/4, rev2_th (home_extra alone) 0/7: no complete plan -> T9-140 instead:
  run-time column check at REAL R_SAFE + 3.5 m (23.5 m < 24 m pad spacing); column_ops OFF. Tests 527.
- replay.py BATCHES/END_BATCHES + b016; library rebuilt (108 cases).
- Running: **b017** (b016 plan + seeds 1-12, full length, 12 procs), **r005** (replay 108 cases quick on
  T9-140, 8 procs), e005 (4 procs).
- NEXT (b017 round): pass counts 20 m / 19 m; timing feedback (did pad waits vanish?); >= 8 clean -> rung 2
  at once. NEXT (r005 round): `replay.py compare r005` vs r004; T9-140 kept only if no old failure returns.
  NEXT (e005 round): as in the interactive notes below.

## Round 11:13 IST 29 Nov (backstop: b015 + rev2_nh finished)
- (Rounds 10:23-11:03 IST ended in 2 s with rc 1: the account's usage limit, reset 11:10 IST.)
- Watcher check 11:15 IST: watch-r004 pid 417339 alive (target r004/DONE); watch-b015 and
  watch-rev2_nh had fired; backstop timer next run in 9 min - OK.
- b015 READ: **0/12 at 20 m, 0/12 at 19 m**. All reached the 1,906 s end; 11/12 never began the
  trickle (spares still in job_out held behind spares waiting at the corridor exit; one took off
  after the RECALL) -> T9-131. Speed cmd 10.22/10.007 -> T9-132. s9 pad clash 1.86 m -> T9-133.
  Commit 393bdd4, tests 508 pass. rev2_nh READ: 1/48 complete (T9-134, not flown).
- Started 11:27 IST: **b016** (b015 seeds 1-12 on T9-131..133, 12 procs). watch-b016 pid 450334
  alive (checked, target runs/t9_batches/b016/DONE).
- New helper: `python3 tools/t9loop/drone_events.py <run_dir> <drone num> [t_from] [t_to]`.
- Still open (in-mission COMMAND): 18-23 riding_home/riding_home ~1,790 s 16.2-18.3 m (s2/s3/s11);
  11-7 descending_in/job_out ~1,610-1,630 s (s6/s12); s8 riding_out cascade from 944 s.
- NEXT (r004 round): `replay.py compare r004`; add b015 to replay.py BATCHES; `replay.py build`;
  replay **r005** on the current code (quick, <= 4 procs while b016 runs). NEXT (b016 round): read
  b016; **write the 12:00 IST FORECAST** (Review 3) at the top of the report.

## Interactive 14:25-15:05 IST 29 Nov (T9 Review 9 / D64) - NEWEST, READ THIS FIRST
- b017 READ: 0/11 valid at 20 m and 19 m (s7 INVALID). e005 READ (all stuck: T9-143, fixed).
- D64 a/b done (climb 5 m/s proven in the sim, docs/results/T9_climb_test.md; swap 90 s): T9-142. T9-141
  cut the lander's departure wait. D64 d: schedule_rhythm + mission/tools/t9_rhythm.py (T9-144).
- Running: e006 (D63 shakedown with T9-143; watch-e006), rhythm_a (sweep; watch-rhythm_a), rev2_ua (search
  with the D64 timings, 9-11 spares; watch-rev2_ua). Round lock RELEASED.
- NEXT (e006): everyone landed WITHOUT end_wave_timeout in every run? Report end branches, first-wave and
  trickle lengths, last landing. NEXT (rhythm_a / rev2_ua): any complete plan that passes verify -> b018
  (12 plain seeds, full length) on it; report the rhythm's best G / fleet and where it fails (Review 9
  item 4). If the rhythm never completes: try larger local shifts (swaps.rhythm_shifts_s up to +-G/2)
  before giving up on it. After b018: timing feedback (trip-home stages before/after, Review 9 item 5).

## Interactive 12:45-13:25 IST 29 Nov (continued) - NEWEST, READ THIS FIRST
- e004 READ: **4 of 4 runs ended with EVERYONE LANDED after the end (first ever)**; s2/s4 first wave clear
  in 249-289 s, last landing ~800 s after the end; s1/s3 only via the 900 s first-wave time-out (s1: finishing
  spares out of radio given up as "lost", never heard it; s3: three relieved drones held for each other at
  the corridor mouth). Fixed (end home queue; finish handovers one per wave slot; give up only on time).
- rev2_tf READ: 0 complete of 24 (column_ops + 10 s leave + home_extra 30): stops in the FIRST round
  (spare take-offs no longer fit beside the formation's launch). Diagnostic searches started: rev2_tg
  (column_ops, leave 0, home_extra 0) and rev2_th (home_extra 30 only), seeds 0-5, 6 procs each.
- Running: e005 (D63 fixes), rev2_tg, rev2_th; watchers armed for all three. Round lock RELEASED.
- NEXT (e005 round): every run must end with everyone landed WITHOUT end_wave_timeout; report branches,
  first-wave length, trickle length, last landing (Review 8 item 5); run the timing feedback on it.
- NEXT (rev2_tg / rev2_th rounds): whichever gives complete plans -> b017 (12 plain seeds, full length)
  on its best plan. If neither: column_ops cannot be planned with 11 spares at gap 47/49 - try gaps
  51/53, or keep the old pad model and change the RUN-TIME column check toward the plan's (it waits
  R_SAFE + margin over a 10 s prediction; the plan's tracks already keep R_SAFE + 4 m) - log the choice.

## Interactive 11:20-12:45 IST 29 Nov (Review 8 / D63 + owner's timing-feedback rule) - NEWEST, READ THIS FIRST
- Round lock held by tmux t9-manual (release: tmux kill-session -t t9-manual).
- b016 READ: 0/12 at 20 m and 19 m; s6/s10 >21 m all mission, s3 >20.4 m; all fail the end checks.
- Built: D63 end (T9-135/136, switch swaps.end.d63), radio leash (T9-137, swaps.radio_leash), timing
  feedback tool (T9-138, analysis/t9_timing_feedback.py -> runs/t9loop/atlas/TIMING.md, RUN IT AFTER
  EVERY BATCH and feed the p90 misses into the planner - owner's standing rule), planner column_ops +
  home_extra_s 30 (T9-139, new plans only).
- Running: e004 (D63 shakedown, 4 seeds, end ~906 s; watch-e004), search rev2_tf (column_ops +
  home_extra_s; watch-rev2_tf; DONE written by its wrapper).
- NEXT (e004 round): every e004 run must end with everyone landed (end_wave_done, sortie_landed); count
  end branches, first-wave length, trickle length, last landing (Review 8 item 5). NEXT (rev2_tf round):
  if it has a complete plan, b017 = 12 plain seeds on it (full length); else report why (timing feedback
  may make plans infeasible: spare supply) and try home_extra_s 0 with column_ops alone. Then the
  replay library (it now has 7 end cases incl. T9X x002 s4) on the current code.
- Not built yet: Review 8 item 1 planner half (radio for the line stopping at any moment).

## Round 09:01 IST 29 Nov (watcher: b014 finished)
- Watcher check 09:02 IST: watch-r004 pid 417339 alive (target r004/DONE), watch-rev2_nh pid 418725
  alive (target rev2_nh/DONE); watch-b014 fired; backstop timer next run in <1 min - OK.
- b014 READ: **0/12 at 20 m, 0/12 at 19 m**. All 12 reached the mission end (lab_end_time 1,906 s);
  all then stalled landing. Four plain bugs fixed (commit 5bc7dff): T9-127 yielder at 74 m steps
  down (s2/s4/s5/s7/s8 corridor deadlock 14-16); T9-128 spare beside worker rides home (s3/s9/s11);
  T9-129 lane holder (handover received) fills its lane at the stop (s1/s3/s10/s12, lane 5 hole
  after early handover); T9-130 trickle far-first for out-of-reach spares (s6). Tests 503 pass.
- Still open (in-mission COMMAND): 11-7 ~1,600 s descending_in/job_out 15.2-18.7 m (s1/s2/s7/s10);
  riding_out pairs 2-8 (s3/s9), 16-18, 20-23 (s11). Lane 5's last relief ~40 s late in 4/12 runs.
  Exposure 113-114 m max |y|.
- Started 09:44 IST: **b015** (b014 seeds 1-12 on T9-127..130, 12 procs). watch-b015 pid 436262
  alive (checked, target runs/t9_batches/b015/DONE). replay.py BATCHES + b014.
- NEXT (r004 round): `replay.py compare r004`; `replay.py build`; replay **r005** on the current code
  (quick, 6 procs). NEXT (b015 round): read b015; FORECAST at 12:00 IST (Review 3).

## Round 07:37 IST 29 Nov (watcher: b012 finished)
- Watcher check 07:38 IST: watch-r004 pid 417339 alive (target r004/DONE), watch-rev2_nh pid 418725
  alive (target rev2_nh/DONE); watch-b012 fired; backstop timer next run in 4 min - OK.
- b012 READ: **0/12 at 20 m, 0/12 at 19 m**, all to the 4,000 s limit. Three plain bugs fixed:
  T9-125 (recalled spare stranded out of radio: any ride-out phase + frozen line + wait at the
  corridor mouth; 7/12 runs), T9-125b (trickle gave out booked pads; s3/s4/s8/s9 1.8 m),
  T9-126 (job 26 degraded lane 8 on drone 3's clock while job 13 was pending; ALL 12 runs, 41-44 s
  gap; relay 3 job 30 same in s2/s7/s9). Tests 497 pass.
- Still open in b012 (in-mission COMMAND): s12 18-23 12.7 m @1020 (riding_out x2), s10 18-23 15.1 m
  @1847 (home), s1/s7 13-14 15.8/18.3 m @~1470 (job_out/outbound next to relieved). Hops 85.7-89.4 m
  (relay 4/5) in s2/s3/s8/s12.
- b013 (T9-125/125b only) started 07:43, STOPPED 07:50 (lacked T9-126): STOPPED/DONE/READ written,
  watcher killed first.
- Started 07:51 IST: **b014** (b012 seeds 1-12, all three fixes, 12 procs). watch-b014 pid 427510
  alive (checked, target runs/t9_batches/b014/DONE).
- replay.py BATCHES + b012 (build not run yet: r004 is still running on the T9-123 code, 12/61).
- rev2_nh (plan_fraction 0.95): 1 complete / 18 rows (ok_11_47_3) - no better than 0.9. Not flown.
- NEXT (r004 round): `replay.py compare r004`; `replay.py build`; replay **r005** on the T9-126 code
  (quick, 6 procs) - Review 6 item 1 before T9-125/125b/126 count as kept. NEXT (b014 round): read
  b014 (t9_end_stall, BREACHES, atlas, adherence); fix the in-mission COMMAND breaches above.

## Round 06:31 IST 29 Nov (backstop: rev2_ng finished)
- Watcher check 06:31 IST: watch-b012 pid 416403 alive (target b012/DONE), watch-r004 pid 417339 alive
  (target r004/DONE); watch-rev2_ng fired; backstop timer next run in 9 min - OK.
- rev2_ng READ: **0/48 complete** (V +-120, gaps 47/49, seeds 14-37), 10-23 handovers. Stops: 24
  surveyor deadline (14 spare not ready, 10 separation), 8 surveyor first round, 13 relay deadline.
  So far only 1 complete plan in 76 variants at 47/49 s (ok_11_47_2).
- Started 06:33 IST: **search rev2_nh = MEASUREMENT** (rev2_ng settings, seeds 0-23, gaps 47/49, 8 procs,
  `mission.plan_fraction=0.95` instead of the SPEC 0.9): does a longer sortie cap give complete plans?
  If yes, spare supply is the wall (then the real lever is turn-around time, not the cap). Its plans
  are NOT to be flown without a logged decision (T9-124). watch-rev2_nh pid 418725 alive (checked).
- No code change, tests not re-run (493 pass last round). Venv python must be run inside tmux (the
  allow list has `python3`/`tmux`, not `~/.venvs/...` directly).
- NEXT: read b012 (t9_end_stall, BREACHES, atlas, adherence) and `replay.py compare r004`; then
  `replay.py build`. Compare rev2_nh's complete count with rev2_ne+ng (1/76).

## Round 06:17 IST 29 Nov (watcher: b011 finished)
- Watcher check 06:20 IST: watch-rev2_ng pid 405230 alive (target rev2_ng/DONE); watch-b011 fired;
  backstop timer next run in 8 min - OK. (Round 04:54 IST wrote T9-121/122 code + b011 but no T9.md
  rows / state: rows added now.)
- b011 READ: 0/12 pass (0 at 20 m, 0 at 19 m), all at the 4,000 s limit. 9/12: lander-vs-climber pad
  deadlock (claim waited, no descent re-check) -> T9-123 fixed (switch swaps.rules.recheck_after_claim).
  Tool: analysis/t9_end_stall.py runs/t9_batches/<b> (losses, GO HOME stalls, never-ending holds;
  "before_takeoff" open holds are noise - those end with takeoff_wait_end).
- replay.py BATCHES + b010, b011; build -> 61 cases. Tests 493 pass.
- Started 06:24 IST: **b012** (= b011 on T9-123, 12 procs; watch-b012 pid 416403 alive, checked) and
  replay **r004** (61 cases quick, 6 procs; watch-r004 pid 417339 alive, checked). rev2_ng 43/48 rows, 0 complete.
- NEXT: read b012 (t9_end_stall, BREACHES, atlas). `replay.py compare r004` (keep T9-123 only if no
  old failure comes back). s2/s7 of b011: spares lost from radio while riding out - check in b012.

## Round 03:59 IST 29 Nov (watcher: r003 finished)
- Watcher check 04:00 IST: watch-rev2_nd pid 393695, watch-rev2_ne 399398, watch-rev2_nf 399459 alive,
  targets their DONE files; watch-r003 fired; backstop timer next run in 10 min - OK.
- r003 READ (replay, T9-117 code): in-mission pad clashes gone in all 7 runs that had them; 2 left are
  after the quick time limit (stop_event ends the approach wait loop) = test leftover. KEEP T9-117.
  replay.py compare now has an "after limit" column (T9-119). No `replay.py build` for r003 (it is a
  replay itself).
- rev2_ne: **1 complete plan** (ok_11_47_2.json, gap 47, seed 2, 32 handovers, verify True) at 15/28.
- **b010 STARTED by hand 04:05 IST** on rev2_ne/ok_11_47_2.json + width 120 + angles incl. -90/180,
  10 seeds, procs 10 (lock runs/t9_batches/b010.claimed made, so the after-search scripts skip).
  watch-b010 pid 403782 alive (checked), target runs/t9_batches/b010/DONE.
- rev2_nf STOPPED by hand (0/18, 13 first-round stops), STOPPED/DONE/READ written; its watcher and
  after-script killed first (no round fired).
- Queued: search **rev2_ng** (V +-120, gaps 47/49, seeds 14-37, 8 procs) starts when rev2_nd/DONE
  appears; watch-rev2_ng pid 405230 alive (target runs/swap_plans/rev2_ng/DONE). No after-script:
  the round it fires picks the plan for the next batch.
- Tests 487 pass. Report State + T9-119 written.
- NEXT: read b010 (atlas, adherence, BREACHES.md, exposure). >= 8 clean -> rung 2 at once (sim
  count by RTF >= 0.12; shakedown 4 gave 0.09 next to searches: maybe 1 sim with nothing else).
  Else: fix COMMAND breaches, then `replay.py build` + replay; re-fly on rev2_ne / rev2_ng plans.

## Round 03:12 IST 29 Nov (watcher: rev2_nc finished)
- Watcher check 03:13 IST: watch-rev2_nd pid 393695 alive (target rev2_nd/DONE), watch-r003 pid 395961
  alive (target r003/DONE); watch-rev2_nc fired; backstop timer next run in 6 min - OK.
- rev2_nc READ (V +-100, seeds 21-41): **0/42 complete**, 10-25 handovers (median 18). Stops: 18 spare
  shortage (10 surveyor deadline "spare not ready", 8 surveyor 8 first round), 12 relay separation /
  hold, 5 relay spare late, rest single. Gap 45 vs 50: no difference (mean 16.8 vs 17.2 over nb+nc+nd).
- rev2_nd (V +-120) at 16/42: 0 complete, 11-23 handovers; 8 spare shortage, 5 relay separation.
  So +-120 m alone does not give complete plans; **spare shortage is now the biggest single stop**.
- Started 03:14 IST (T9-118): search **rev2_ne** (V +-120, gaps 47/49 = T9X's idea, seeds 0-13, 7 procs)
  + watch-rev2_ne (pid 399398 alive, checked) + after-rev2_ne (b010, width 120); search **rev2_nf**
  (V +-120, gaps 45/50, `round1_far_first=2`, seeds 0-13, 6 procs) + watch-rev2_nf (pid 399459 alive,
  checked) + after-rev2_nf. All 28 cores busy (nd 10, r003 5, ne 7, nf 6).
- New tool `tools/t9loop/search_summary.py <search>...` (outcomes, handovers, grouped stop reasons).
- NEXT: r003 compare (keep T9-117?), then `replay.py build`. If ne/nf/nd all 0: the fleet is short
  of spares (24 drones, 13 positions); the next lever is a shorter turn-around (landing / swap
  pad choice near the corridor) or the sortie cap (plan_fraction 0.9, a SPEC assumption: test 0.95
  in a search only as a measurement, do not adopt it without logging why).

## Round 02:12 IST 29 Nov (watcher: rev2_nb finished)
- (The manual session 23:20-01:12 IST did not update this file: see T9.md State, T9-109..114.)
- Watcher check 02:13 IST: watch-r002 pid 382503 alive, target runs/t9_batches/r002/DONE; watch-rev2_nb
  fired; backstop timer next run in 6 min; xreview timer hourly - OK.
- rev2_nb READ: **0/42 complete, but plans now get to 12-24 handovers** (before T9-109: 2, stuck at relay 3).
  Fails: 23 relay deadline (12 relay 1 ~1275 s, 10 relay 3 ~1330-1420 s, 1 relay 0), 13 surveyor deadline
  (spare not ready), 6 surveyor 8 first round (seeds 0/16/19, both gaps). Fleet is at its max (11 spares =
  24 - 13, `swap_plan.py` n_max), so no more spares.
- Started 02:14 IST: search **rev2_nc** (= nb, seeds 21-41, gaps 45/50, 16 procs) + watch-rev2_nc (pid
  391917 alive, checked) + after-rev2_nc (starts b010 from the first complete plan, angles + width 100).
- Traces: tmux why-nb1 (g45 s1, relay 1 "0.1 m vs slot11") and why-nb5 (g50 s5, relay 3 "spare late")
  -> runs/t9loop/why/nb_*.txt. RESULT (chain_probe.py): the chain swings during the 28 s handover window,
  every side point of relays 0-2 dips outside the +-100 V; +-90 points sit on the next relay (spacing
  27.6 m). = width limit -> T9-116: search **rev2_nd** (V +-120, seeds 0-20, 10 procs, started 02:28 IST)
  + watch-rev2_nd (pid 393695 alive, checked) + after-rev2_nd (b010 with width 120).
- r002 READ (gone 37 / remains 1 / new 131; COMMAND 98, PHYSICS 52). Fixed T9-117 (no descent onto an
  occupied pad, 10 runs). The "lander beside a failed drone" pairs are all after the run's own stop.
- Replay **r003** (10 occupied-pad cases, quick, 5 procs, T9-117 code) started 02:42 IST, watch-r003
  pid 395961 alive (checked). NEXT round: `replay.py compare r003` vs r002 for those 10 cases; keep
  T9-117 only if the pad clashes are gone with no new breaches; then `replay.py build`.
- Tests 486 pass. b010 (if started by after_search) runs the T9-117 code.
- 03:00 IST end check: watch-rev2_nc 391917, watch-rev2_nd 393695, watch-r003 395961 alive; backstop next in 8 min. Surveyor 8 first-round = spare shortage (trace nb_g45_s0). Round ends.

## Round 21:42-22:10 IST 28 Nov (watcher: t9-shakedown-4 finished)
- Watcher check 21:43 IST: watch-rev2_lb fired (lb DONE 21:55 IST, after_search: no plan), watch-rev2_lc
  alive (pid 211397); sim queue ended; backstop timer next in 3.5 min - OK.
- Shakedown 4 READ (sitl/t9-shakedown-4/READ): FAIL, RTF 0.09 avg (0.054 early), 1,493 sim s in 4.6 h.
  All surveyors out (T9-103 works). Breaches 4 COMMAND: 684 s 22 vs 4 17.2 m (old plan, T9-99 case),
  753 s 18 vs 6 17.6 m (FIXED T9-107: climb check skipped own replacement), 1,475-1,485 s 1 vs 9 at pads
  (off-plan end). Kit peak 12.6 m/s (0.1 s). breach_tag.py crash on geofence END events fixed.
- rev2_lb 0/88, rev2_lc 0/80 (stopped by hand 22:00 IST): all at relay 3 first swap. READ written both.
  Trace: relay 3 place 5-6 m inside the fence at the V-forest corner; west sides outside fence; east
  sides lane 0 ahead (T9-99); rest late. Fixes T9-105 (late -> launch earlier), T9-106 (angle 180 =
  along the forest edge). Width is the limit -> T9-108 V +-120.
- Running (started 22:00 IST): search **rev2_ma** (V +-120, seeds 0-41, 14 procs) + watcher watch-rev2_ma
  (pid 356808 alive) + after-rev2_ma; search **rev2_mb** (V +-100, seeds 0-23, 8 procs) + watch-rev2_mb
  (pid 356875 alive) + after-rev2_mb. Both after_search scripts start **b010** (10 plain seeds) from the
  first complete plan (lock runs/t9_batches/b010.claimed), with the angle list incl. 180 and the width.
  COMMIT tools/t9loop/batches/b010.yaml next round if it exists.
- Simulator idle on purpose (searches are the critical path). Tests 473 pass.
- NEXT: read the search that ends (tools/t9loop/why_angles.py on a trace if 0 complete). If both 0:
  trace one rev2_ma variant (t9_why + why_angles relay 3) - consider lane_ahead_clear_m only for the
  along-edge point, or a 5-relay chain bend. Forecast due 29 Nov 12:00 IST: rung 2 NOT reachable
  (RTF 0.09, ~7-8 h per mission).

## Round 17:14-17:35 IST 28 Nov (backstop: rev2_la had no READ file)
- Watcher check 17:15 IST: watch-rev2_lb (pid 211185), watch-rev2_lc (pid 211397), watch-t9-shakedown-4
  (pid 216138) alive, targets their DONE files; tmux search-rev2_lb/lc, after-rev2_lb/lc, sim-t9-shakedown-4
  up; backstop timer next 11:54 UTC - OK. Wrote runs/swap_plans/rev2_la/READ (the cause of this round:
  **a search folder needs READ too**, the backstop checks every DONE).
- rev2_lb/lc: 0 rows in search.tsv after 23 min (normal, first wave not done; expect ~19:30 IST).
- Shakedown 4: RTF 0.055-0.057 at 48 s sim (loop_rate events). Check at ~550 s sim: all 9 surveyors out?
- T9-104 (= T9-100 fixed): degraded relay keeps its roster key until climbed out. 466 tests pass.
  b010 (started by after_search.sh) picks this code up. Still to COMMIT tools/t9loop/batches/b010.yaml.

## Round 16:48-17:20 IST 28 Nov (watcher: rev2_la finished)
- Watcher check 16:49 IST: tmux sim-t9-shakedown-3 + watch-t9-shakedown-3 (pid 77342 alive, target its
  DONE); watch-rev2_la fired; backstop timer next run in 5 min - OK. after-rev2_la: no plan, b010 NOT started.
- rev2_la READ (search, no READ file needed): 0/88 complete, ALL stop at relay 3's first swap (2 jobs):
  side points = outside the fence / in lane 0 ahead of surveyor 0 (T9-99) / late. Trace runs/t9loop/why/la_s15.txt.
- T9-102: side angle -90 (wait 28 m back along the chain). Searches **rev2_lb** (12 procs; rev2_la + -90) and
  **rev2_lc** (10 procs; + lane_ahead_clear_m 45), started 16:52 IST, seeds 0-43, gaps 45/50.
  Watchers watch-rev2_lb (pid 211185), watch-rev2_lc (pid 211397), both alive (checked 16:52 IST).
  tmux after-rev2_lb / after-rev2_lc (tools/t9loop/after_search.sh): first with a plan writes + starts
  **b010** (10 seeds) + watch-b010 (lock runs/t9_batches/b010.claimed). The batch's set: list gets the
  -90 angles (and lane_ahead 45 for lc). COMMIT tools/t9loop/batches/b010.yaml next round.
- Shakedown 3: DEADLOCKED from 150 s sim (surveyors 0 + 1 holding for each other over the pads; 7
  surveyors never took off; RTF 0.070). Stopped by hand 17:00 IST (CRASH row, exit 130, READ written).
  T9-103 fix (yielder climbs out). **Shakedown 4** (queue tools/batch/queue_t9_shakedown4.yaml, old plan,
  new code, does NOT count for rung 2): tmux sim-t9-shakedown-4, watcher watch-t9-shakedown-4 pid 216138
  alive -> runs/t9loop/sitl/t9-shakedown-4/DONE. CHECK: all 9 surveyors airborne by ~550 s sim
  (`yield_climb`-related: look for mutual_hold_yield events and the drones' z after them).
- Tests: 464 pass. NEXT: read the first search that ends; b010 -> >= 8 clean -> rung 2 at once.
  If both searches 0 complete: tally (search_tally.py), trace one variant (t9_why) at relay 3 again.

## Round 14:12-14:45 IST 28 Nov (watcher: b009 finished)
- Watcher check 14:13 IST: tmux sim-t9-shakedown-3 + watch-t9-shakedown-3 (pid 77342 alive, target
  runs/t9loop/sitl/t9-shakedown-3/DONE); watch-b009 fired as expected; backstop timer next run in 1 min - OK.
- b009 read (READ written): 0 pass (10 valid FAIL, s1/s3 INVALID, s6/s10 hung at shutdown -> "checker").
  ONE cause in all 10 valid runs: relay 3's beside spare 23 on lane 0's track 25-35 m ahead of surveyor 0
  (slower, sliding) -> surveyor 0 held ~12 s (`python3 tools/t9loop/holds_tally.py b009 680 720 0`) -> 110 m
  behind -> radio cut 707-736 s (10-18 drones) -> job repairs, off-plan. Breaches 38 COMMAND / 13 PHYSICS,
  nearly all after the cut. T9-100 (degrade fallback COMMAND, INVALID runs only): logged, not fixed.
- Fix T9-99 (commit 086f92c): planner rule lane_ahead_clear_m 60 / lane_strip_m 24 (ON). Tests 459 pass.
- Running: search **rev2_la** (+4, V +-100, gaps 45/50, seeds 0-43, 22 procs, started 14:22 IST) ->
  runs/swap_plans/rev2_la/DONE, watcher watch-rev2_la pid 138652 alive (checked 14:22 IST).
  tmux **after-rev2_la** (tools/t9loop/after_rev2_la.sh): on that DONE it writes tools/t9loop/batches/b010.yaml
  (10 seeds s1-s10, procs 10, best plan by pick_plan.py), starts tmux batch-b010 and watch-b010. If no plan:
  only a loop.log line, b010 NOT started.
- Shakedown t9-shakedown-3 (old code + old plan: does NOT count for rung 2): RTF 0.069, 478 sim s at 14:24 IST,
  ends ~21:30-22:00 IST. Look at ~690 s sim: does surveyor 0 hold vs the new relay 3 as in b009?
- NEXT ROUND (rev2_la done): read the search (complete count under T9-99; nearest-miss tally if few). Check
  b010 started (tmux batch-b010, watchers/b010) and COMMIT tools/t9loop/batches/b010.yaml. If no plan: more
  seeds (44-120) or loosen lane_ahead_clear_m to 45 (log it). NEXT after b010: >= 8 clean -> rung 2 at once.

## 28 Nov 11:15-12:30 IST - owner's interactive session (Review 3 / D57)
- b008 stopped by the owner (15/16 FAIL; READ written). Round 051700 stopped; T9-89 / T9-90
  finished by hand. D57 built: buffer 1.0 m (T9-92), runs continue past breaches (T9-93),
  COMMAND / PHYSICS tags (T9-94, `analysis/breach_tag.py`, batch BREACHES.md). 453 tests pass.
- **b008 root cause (T9-95):** s10 702.5 s, spare 22 riding out at 47 m was the ONLY radio bridge
  from relay 3 to 9 surveyors (staggered at the turn, > 100 m apart). It flew on -> 10 s no path
  -> GCS declared 2 spares lost + re-jobbed -> the line stood still -> surveyor 0 restarted and
  braked 3 m late against the new relay 3 hovering in lane 0 (PHYSICS 19.3-19.9 m). FIX THE
  PLAN'S RADIO CHECK AT THE TURN FIRST (the plan must not rely on a spare in transit as a
  bridge; T9-80 track_radio). b008 tags: 4 COMMAND, 10 PHYSICS.
- A code-path test (760 s, speed 3, not evidence: `runs/*_T9_dry_s3_endpath_*`) had 0 vs 23 at
  18.92 m tagged COMMAND (23 descending_in): the same place again.
- **Running:** b009 (12 plain seeds, speed 1.0, started 11:41 IST) -> `runs/t9_batches/b009/DONE`,
  watcher watch-b009. Simulator shakedown **`t9-shakedown-3`** (-1 never started: a self-test leftover in the
  container; -2 stopped by hand: schedule names vs lab drone names, fixed T9-98): tmux
  sim-t9-shakedown-3, started 06:53 UTC in the kit container meity_uav_challenge (set up today) ->
  `runs/t9loop/sitl/t9-shakedown-3/DONE`, watcher watch-t9-shakedown-3. Results:
  `~/uavx-batch/t9-shakedown-3/runs/batch_t9-shakedown-3/` (branch batch/t9-shakedown-3); run folder
  `runs/mpstme_skyquest_T9_sim_shakedown1_20261128T065532Z`. **RTF 0.055** (Gazebo-bound, load 8/28):
  ~10.5 h per mission, ends ~17:30 UTC. Rung 2 at >= 0.12 is not reachable on this machine.
- b009 first 4 results: 13-14 handovers, ~1,300-1,450 s (b008: 3-4), stopped by 0.0-0.5 m fence
  exits (T9-97 lets runs continue past those from b010 on).
- Plain seeds only from now on (D57 a); dry batches <= 12 at once while a simulator runs.

## What exists (28 Nov ~00:50 IST, interactive session)
- Rev 2 design built and committed: V corridor (D55), beside relay handover (T9-57), layers 47/74
  (T9-58), home fan-out (T9-59), dry-run-61 queue fix (T9-60), re-timing by whole passes (T9-61),
  smoke-run fixes T9-63 ... T9-67. Tests: 406 pass.
- Smoke runs (fake autopilot, full size) on a PARTIAL schedule (`runs/swap_plans/partial_m6_s0.json`,
  18 handovers, + 6 m): run 5 (`runs/*_T9_dry_s1_smoke5_partial_*`) swept from START (532 s) with
  8+ handovers and no breach by 930 s (it will run out of planned handovers later: battery is
  expected to fail there - it is a PARTIAL schedule).
- Searches (`tools/t9loop/search.sh`): + 6 m, 11 spares, 240 variants (rev2_m6d): **0 complete**,
  best 23 of ~31 handovers (gap 45, seeds 22 and 49). Earlier + 6 m searches before T9-65 / layers:
  rev2_m6 / m6b / m6c (none complete; superseded).

## Running before 01:15 IST (started ~00:47 IST)
- search `rev2_m5`: + 5 m, 11 spares, gaps 40/45/50, seeds 0-79 (13 procs) -> `runs/swap_plans/rev2_m5/DONE`
- search `rev2_m6e`: + 6 m, 11 spares, gap 45, seeds 80-199 (13 procs) -> `runs/swap_plans/rev2_m6e/DONE`
- watchers armed on both DONE files (tmux watch-rev2_m5, watch-rev2_m6e); backstop timer installed.

## Round 01:15 IST 28 Nov (watcher: rev2_m6e finished)
- rev2_m6e: **0 of 120 complete** (best 23 jobs). Tally over m6d + m6e + m5 (so far): ~60 % stop on
  the LAST first-round handover, almost always surveyor 8 (east-most lane). Replay (seed 85,
  `runs/t9loop/why_m6e_85.txt`, tool `mission/tools/t9_why.py`): by then 10 of 11 fresh spares are
  used; the last fresh one (15) fails separation (often vs lane 8's tired drone on its long way
  home, or pad / landing clashes); recycled drones are ready ~790-850 s, then separation, then
  "tired drone would land too late".
- Fix T9-68: `swaps.round1_far_first` = N east-most lanes go first in round 1 (default 0 = as before).
- Started: searches **rev2_f1** (far_first 1) and **rev2_f2** (far_first 2), + 6 m, gap 45, seeds
  0-59, 7 procs each -> `runs/swap_plans/rev2_f1/DONE`, `rev2_f2/DONE`; watchers armed.
- Helpers: `bash tools/t9loop/py.sh <python args>` runs the venv Python (the venv path and
  `PYTHONPATH=.` prefixes are NOT on the allow list); `python3 tools/t9loop/search_tally.py <names>`.

## Round 01:27-02:10 IST 28 Nov (backstop: rev2_m6e unread - the previous round had read it but
## not written READ; READ written)
- Finished + read: rev2_m5 (0/240, best 26), rev2_f1 (0/60, best 19), rev2_f2 (0/60, best 18).
  T9-68 (far_first) not kept.
- New (default off): T9-69 `swaps.round1_backtracks` (tried 8), T9-70 `swaps.rescue_window_s`
  (tried 300). Probe of 8 variants (probe_rs): mean 14.6 -> 17.6 handovers, 0 complete.
- Tool: `bash tools/t9loop/py.sh -m mission.tools.t9_pool --seed N --gap 45 [--set ...]` prints
  the spare timeline (launch / H / land / ready) of one variant.
- Finding still to act on: tired drones of neighbouring lanes relieved close together get the
  SAME home points (0.0 m pairs in `runs/t9loop/why_rescue_3.txt`, e.g. 21 vs 9 at 1231 s,
  21 vs 8 at 1107 s): candidate fix = per-lane home exit offset (Review 2 "fan out along the
  forest edge"), or per-pad gate points.
- Running: search `rev2_w100` (V +-100, + 6 m, gap 45, seeds 0-79, 9 procs; started 01:35 IST)
  and search `rev2_br` (T9-69 8 + T9-70 300, + 6 m, gaps 40/45/50, seeds 0-59, 15 procs;
  started 02:00 IST). Watchers: watch-rev2_w100, watch-rev2_br.
- Next: if complete -> dry batch b001 on it (remember the --set values must also go into the
  batch's `set:` list, e.g. swaps.round1_backtracks is planner-only, but the V width is
  run-time too). If none: rev2_br + w100 combined, rescue 500, per-lane home exits.

## Same round, 02:15 IST
- rev2_w100 finished: 0/80, best 21 -> width is not the limit, V stays +-80 (T9-71). READ.
- T9-72 `swaps.land_options` (default 1) tried 6 in probe_lo: worse (mean 15.9 vs 17.6). READ.
- Started search `rev2_m4br` (+ 4 m, T9-69 8 + T9-70 300, gaps 45/50, seeds 0-39, 12 procs) ->
  runs/swap_plans/rev2_m4br/DONE, watcher watch-rev2_m4br (pid 21751, alive, checked 02:13 IST).
  rev2_br still running (watcher pid 20607 alive). Backstop timer next run within 10 min - OK.
- Capacity view (t9_pool, m6d variant 3): tired drones are ready ~200-280 s after their
  handover (home trip 77-160 s + 120 s swap); round 2 (1000-1250 s) runs out of ready drones.
  Idea for the next round: shorten H -> ready (pads nearer the corridor first for tired drones,
  lower gate waits), or relieve round-1 positions in an order that spreads round-2 deadlines.

## Round 02:36-03:25 IST 28 Nov (watcher: rev2_m4br finished)
- Read: rev2_m4br (0/80, best 31: gap 50 seed 31 failed only on "relay side point outside the
  fence"), rev2_br (0/180, best 26; 66 end on the fence reason). READ written for both.
- T9-73 `swaps.relay_side_angles_deg` [0, 35, 60] (now ON in mission.yaml): side point turned
  toward the next relay. Test search rev2_ang (48 variants, same as br seeds 0-23 gaps 45/50):
  mean 16.7 -> 17.4, fence endings 19 -> 12, seed 14 gap 45 placed 32/32 but failed radio+fence.
- `t9_why --radio` prints where a cut-off drone is: tired relay 3 hovering at 74 m left behind by
  the moving chain end -> T9-74 `swaps.relay_follow_climb` (ON). Spare modelled 27 m outside the
  fence chasing a side point -> T9-75 planner bug fix (follow the relay place, as the drone does).
- With all three, seed 14 gives 18 (greedy order changes): needs the search.
- Tests 420 pass. Commits 689b428, 9a97d9e + config/report.
- Running: search `rev2_c` (all fixes on, + 6 m, T9-69 8 + T9-70 300, gaps 40/45/50, seeds 0-59,
  26 procs; started 03:17 IST) -> runs/swap_plans/rev2_c/DONE; watcher watch-rev2_c (pid 26491).
- Next: complete -> b001 (10 seeds on it; put swaps.round1_backtracks etc. only if run-time
  relevant: T9-73/74 are now in mission.yaml so nothing extra). None -> add radio + fence checks
  to the per-handover placement (now only in full_check at the end, so nearly-complete plans die
  at the end); then larger seed counts.

## Round 04:11-04:45 IST 28 Nov (watcher: rev2_c finished)
- rev2_c (all of T9-73/74/75, + 6 m, 180 variants): **0 complete**, best 25, mean 16.6 (gap 40 /
  45 / 50 all ~16.6: the handover rate is not the limit). READ written.
- **Found a reporting bug (T9-76, fixed, diagnostics only):** the reason in search.tsv / t9_why
  was the reason of the LAST (side, angle) tried; with angles [0, 35, 60] that is the 60-degree
  point on the minus side, often outside the fence. `tools/t9loop/fence_probe.py` showed that
  for most of those refusals a side point 23-36 m inside the fence existed. Now `nearest_miss`
  reports the try that came closest (separation > late > not ready > fence). The fence
  counts behind T9-73 were partly this artefact (T9-73 still removes real fence periods).
- Replay rev2_c gap 40 seed 17 with nearest-miss (`runs/t9loop/why_c_40_17_nm.txt`): relay 1's
  2nd relief (deadline 1278) is blocked by TRAFFIC near the GCS: spares/tired drones of other
  jobs at 8-17 m (e.g. spare 11 vs tired 1 at ~1012 s, spare 0 vs tired 10 at 1127 s), plus two
  short periods where all of 0/35/60 are outside the fence (90 deg fixes those).
- rev2_d (= rev2_c + angles [0,35,60,90,-35,-60]): stopped at 41/180, mean 16.9 vs 16.8 on the
  same variants - no average gain (T9-77). STOPPED + READ written.
- Running: search **rev2_m4d** (+ 4 m, T9-69 8, T9-70 300, 6 angles, gaps 40/45/50, seeds 0-59,
  25 procs; started 04:26 IST, ~1.5 h) -> runs/swap_plans/rev2_m4d/DONE; watcher watch-rev2_m4d.
  Its search.tsv has nearest-miss reasons: tally them first next round.
- Next: m4d complete -> b001 at + 4 m (dry runs decide whether + 4 m holds; the run-time hold is
  + 3 m). None -> tally nearest-miss reasons; if traffic near the GCS dominates: separate the
  out-going spares and the home-coming tired drones by side of the V (one-way lanes, Review 2).

## Next steps (in order)
1. When a search ends: if any `ok_*.json` with `verify` True exists, pick the one with the largest
   margin (then the most spread / smallest pad use), and queue dry-run batch b001: 10 seeds on it
   (`tools/t9loop/batches/b001.yaml`, procs ~20, speedup 2), arm its watcher.
2. If none is complete at + 6 / + 5: search + 4.5 and + 4 (same command, `--margin 4.5`), and more
   seeds at the best gap; also consider (log each as a T9-xx decision): V width +-100 m (D55 step 2,
   evidence: relay side points outside the fence are a frequent reason), a search that can undo a
   job (backtracking), `deadline_slack_s`, `relay_side_m` 27, round-1 order (lane 8 is relieved last
   in round 1 and fails there in ~half the variants: try targets that put it earlier).
3. Hard stop end of 29 Nov IST (Review 2): no clean full-size run by then -> write the report as it
   stands, push, create `runs/t9loop/STOP`.

## Pitfalls seen
- `pkill -f <pattern>` / `pgrep -f <pattern> | xargs kill` also matches your OWN shell when the
  pattern appears in the command line (it killed the session twice). Use `tmux kill-session -t <name>`.
- Dry runs: `--speedup 1.5` (2 at most) - faster makes the fake tables stale.

## Watcher checks (time, what, result)
- 2026-11-28 04:12 IST: tmux had only `sim` and this round; watchers dir empty (rev2_c's had fired);
  backstop timer next run in 6 min - OK. Armed watch-rev2_d (pid 28962), later stopped with rev2_d.
- 2026-11-28 04:26 IST: armed watch-rev2_m4d (pid 30181 alive, target runs/swap_plans/rev2_m4d/DONE) - OK.
- 2026-11-28 02:40 IST: tmux search-rev2_br + watch-rev2_br (pid 20607 alive, target rev2_br/DONE); rev2_m4br watcher fired as expected; backstop timer next run 02:38 UTC+ within 10 min - OK.
- 2026-11-28 03:17 IST: armed watch-rev2_ang (pid 23611, earlier; fired after DONE) and watch-rev2_c (pid 26491 alive, target rev2_c/DONE); backstop timer next run within 2 min - OK.
- 2026-11-28 01:30 IST: tmux search-rev2_m5/f1/f2 + watchers (pids 15002, 16959, 16978 alive,
  targets the DONE files), backstop timer next run within 10 min - OK.
- 2026-11-28 02:00 IST: armed watch-rev2_w100 (pid 18483) and watch-rev2_br (pid 20607), both
  alive, targets runs/swap_plans/<name>/DONE - OK. Backstop timer active.
- 2026-11-28 01:20 IST: tmux: search-rev2_m5, watch-rev2_m5 (pid 15002 alive, target rev2_m5/DONE),
  sim, round session; rev2_m6e watcher fired as expected; backstop timer next run 01:27 IST - OK.
  Armed watch-rev2_f1 (pid 16959) and watch-rev2_f2 (pid 16978), both alive - OK.
- 2026-11-27 23:33 IST: loop self-test PASS (runs/t9loop/selftest.md).
- 2026-11-28 05:00 IST: tmux had sim + this round only; watchers dir empty (watch-rev2_m4d fired as expected on rev2_m4d/DONE); backstop timer next run within 1 min - OK.

## Round 06:20-06:40 IST 28 Nov (backstop: rev2_t80_106 unread)
- Watcher check 06:20 IST: watch-b001/b002/b003 pids 37403/38896/40058 alive, targets the DONE files;
  backstop timer next run in 9 min - OK. rev2_t80_106: READ written (read by the previous round).
- b001 (9 runs finished) all separation breaches 18-20 m just after START; cause = machine overload (T9-82):
  heartbeat ages 1.2-2.9 s vs 0.2 s in smoke runs, relay count flicker 4->3->4 on every relay at once.
  b001-b003 stopped (STOPPED + DONE + READ), watchers stopped and their files removed.
- New: analysis/dry_health.py in dry_batch (INVALID rows). Tests 431 pass. Commits c74e805, 242bd16.
- Started b004 (= b001, 16 at once, speed 1.0) 06:26 IST; watcher watch-b004 pid 42217 alive, target
  runs/t9_batches/b004/DONE (checked 06:27 IST). 06:37 IST: s10 past START (sweep 546 s), 0 relay
  re-spacings, health valid (heartbeat age 0.27 s, 20 ticks/s), load ~19 of 28 - OK.
- Next round: read b004. If >= 8 plain seeds clean + failure cases -> rung 2 (write the T9 scenario for
  run_queue.py, apt timers, nvidia-smi). Then b005 = backup plan ok_11_45_9 (8 seeds), never alongside
  a search.

## Round 04:58-05:25 IST 28 Nov (watcher: rev2_m4d finished)
- rev2_m4d (+ 4 m, 180 variants): 0 complete, best 31 (3 variants). gap 50 seed 25 placed all 31 and failed only
  the final geofence (drone 11, -4.5 m at 1355 s = relay slide). READ written.
- Fix T9-78: tracks_fence_depth() on every new handover flight at placement (swaps.track_fence_m 0.0, ON).
  Replay with it: 4 fence refusals, seed takes another path (19 jobs). Tests 424 pass. Commit dbbff71.
- clash_where.py tally (gap 40 seeds 0-3): biggest refusal group = spare over the pads vs tired drone landing
  (~2200/8500), then spare vs working drones at the forest edge, tired vs tired in the V.
- Running: search rev2_m4e (+ 4 m, T9-69 8, T9-70 300, 6 angles, T9-78, gaps 45/50, seeds 0-99, 26 procs;
  started 05:19 IST) -> runs/swap_plans/rev2_m4e/DONE; watcher watch-rev2_m4e pid 33564 alive (checked 05:20 IST).
- Next: complete -> b001. None -> pad zoning: out-going spares and landing tired drones on opposite pad
  sides when their times overlap (Review 2 one-way lanes).

## Round 05:59-07:00 IST 28 Nov (watcher: rev2_m4e finished)
- Watcher check 06:00 IST: tmux had sim + this round; watchers dir empty (watch-rev2_m4e fired as expected);
  backstop timer next run within 1 min - OK.
- rev2_m4e (+ 4 m, T9-78, 200 variants): 0 complete, best 31 (gap 45 seed 9, gap 50 seeds 2, 96). Nearest-miss
  tally: separation 113, spare not ready ~70, relay spare late 14, fence 4. READ written.
- Replays (runs/t9loop/why_m4e_*.txt): the three 31s end on relay 3 late (deadline ~2100-2165): its tired
  drone would land too late after ~2185 s, and the earlier times (~2060) clash with flights of a job
  already placed -> T9-79 `swaps.later_backtracks` (undo the last later handovers, ban that time, walk on).
- Started rev2_m4f (gap 50, seeds 100-299, old code) at 06:00 IST; seed 106 placed ALL 33 handovers and
  failed only the final radio check: tired drone 2 coming home on the north side of the V (y ~ +55, 74 m)
  was 96-100 m from the relay chain on the south side (hop limit 95 m) -> T9-80 `swaps.track_radio` (ON):
  radio check at placement. rev2_m4f stopped at 15 rows (STOPPED + READ).
- Tests 428 pass. Commits 0ea3405 (T9-79), 1217c0f (T9-80).
- Running: search rev2_m4g (T9-79 later_backtracks 20, gaps 45/50, seeds 0-119, 22 procs; started 06:05 IST;
  its workers loaded the code BEFORE T9-80, so it has T9-79 only) -> runs/swap_plans/rev2_m4g/DONE,
  watcher watch-rev2_m4g pid 36267 alive (checked 06:10 IST); backstop timer next run within 5 min - OK.
- Single-variant search rev2_t80_106 (gap 50 seed 106 with T9-79 + T9-80).
- 06:15 IST: rev2_t80_106 (seed 106 with T9-79 + T9-80) COMPLETE: 33 handovers, 24.28 m, pad use 0.537.
  rev2_m4g (T9-79 only) had 3 rows, 2 COMPLETE (gap 45 seeds 9, 14; 24.0 m); stopped to free cores (STOPPED+READ).
  T9-81: the search's verify was always None (looked for sched.planner); fixed (verify_saved,
  tools/t9loop/verify_plan.py); all 3 plans pass every check on rebuild. Tests 429 pass. Commit 85b1a94.
- Running (started 06:13-06:18 IST, speedup 1.5, ~30-40 min wall each):
  - b001 (16 runs on ok_11_50_106: s1-s10, kill_relay_mid, kill_relay_turn, kill_spare_transit (gimbal_20 @+230),
    kill_mid_handover (gimbal_8 @+516), ber1e-4, loss10 = INVALID: radio name "loss" does not exist ->
    no loss applied; ignore it) - watcher pid 37403
  - b002 (8 seeds on ok_11_45_9) - watcher pid 38896
  - b003 (loss10 redone with 0:extra_loss:0.1) - watcher pid 40058
  - watcher check 06:20 IST: all three pids alive, targets the DONE files; backstop timer next run in 2 min - OK.
- Next round: read b001/b002/b003 (SUMMARY.md, t9_check.json per run; for failures events/telemetry).
  Rung 1 needs >= 8 consecutive clean seeds on the same code + the failure cases. Then rung 2 (simulator,
  camera off): write the T9 scenario for tools/batch/run_queue.py if missing, stop apt timers, nvidia-smi.
  Searches for more plans: rev2_m4h = T9-79 + T9-80 (later_backtracks 20), gaps 45/50, seeds 0-119, when cores are free.

## Round 06:50-07:20 IST 28 Nov (watcher: b004 finished)
- Watcher check 06:51 IST: tmux had sim + this round; watchers dir empty (watch-b004 fired as expected on
  b004/DONE); backstop timer next run in 9 min - OK.
- b004 read (READ written): 16 VALID runs, all FAIL, each stopped by a separation breach 19.4-19.98 m
  (16 vs 20 at ~891 s in 7 runs; 17 vs 22 at ~762-792 s in 3). Cause (T9-83): off-plan at the pads - tired
  relay 10 hovered 58-162 s over its pad in every run (run column margin + 6 vs plan + 4; T9-45 radius
  R_SAFE + 10 = 30 m vs pads 25.5 m apart), later take-offs slipped 15-29 s, spares 20/16 left 38 s apart
  instead of 55 and caught up riding out. Tools: tools/t9loop/plan_vs_run.py <run>,
  batch_waits.py <batch>, `bash tools/t9loop/py.sh tools/t9loop/track_compare.py <ok.json> <run> t_a t_b 10 22`.
- Fix T9-83 (commit 7d190e9): run uses the schedule's own sep_margin_m; T9-45 radius = R_SAFE + that margin.
  Tests 435 pass.
- Started b005 (= b004 on T9-83 code, 16 at once, speed 1.0) 07:00 IST; watcher watch-b005 pid 45672 alive,
  target runs/t9_batches/b005/DONE (checked 07:00 IST).
- Next round: read b005 (`python3 tools/t9loop/batch_waits.py b005` first). If pad waits are gone but spares
  still catch up riding out: plan-side fix (same-lane spares further apart in time / one-way lanes), new
  search. If >= 8 plain seeds clean + failure cases: rung 2.
- 07:12 IST early look at b005 (`python3 tools/t9loop/batch_waits.py b005`): 0 approach/take-off waits (T9-83 OK);
  5 runs stopped ~655 s on GEOFENCE (relay 0's beside spare 23 at (-332,38), 0.0-0.2 m out; plan gave 4.4 m room,
  drone trails / overshoots its moving beside point by 4-5 m); ber1e-4 separation 0 vs 17 19.81 m at 770 s (unread).
  The schedule under V +-100 fails separation (18.98 m) -> needs a new search (T9-84).
- Queued (T9-84): tmux after-b005 runs tools/t9loop/after_b005.sh: when b005/DONE exists it starts searches
  rev2_f6 (V +-80, swaps.track_fence_m=6) and rev2_w100b (V +-100), 13 procs each, gaps 45/50, seeds 0-59.
  Watchers: watch-b005 pid 45672, watch-rev2_f6 pid 47708, watch-rev2_w100b pid 47724 - all alive (07:13 IST).
  Backstop timer active.
- NEXT ROUND (b005 done): read b005 fully (the runs not stopped on the fence: what else fails?). Do NOT start a dry
  batch while the two searches run (T9-82). When a search ends with a verified ok_*.json: batch b006 = 16 runs on it,
  and the batch `set:` must include that search's run-time --set values (geofence.v.edge_half_width_m=100 for w100b;
  track_fence_m is planner-only).

## Round 08:09 IST 28 Nov (watcher: b005 finished)
- Watcher check 08:10 IST: tmux search-rev2_f6 + search-rev2_w100b (started 08:09 IST by after_b005.sh),
  watch-rev2_f6 pid 47708 and watch-rev2_w100b pid 47724 alive, targets the DONE files; watch-b005 fired as
  expected; backstop timer next run in 1 min - OK.
- b005 read (READ written): 16 FAIL. 6 geofence at (-332, +38) ~655 s (relay 0's beside spare 23, 0.0-0.2 m
  out; the plan gave 4.4 m) -> the rev2_f6 search (track_fence 6). 9 separation (4 vs 15 ~1070-1110 in 3 runs,
  16 vs 20 ~890, 2 vs 17 1590, 17 vs 19 5.4 m at 1765 in s9 = far off-plan by then: 621 s late take-offs,
  job repairs). s7 and kill_mid_handover ran to lab end, off-plan (pads, battery).
- ROOT CAUSE of the off-plan start (T9-85, `python3 tools/t9loop/shift_tally.py b004 b005`): the GCS's
  pre-START shift came from the first take-off only (~101 s), the START shift was 149-166 s in every run:
  each formation take-off slot is ~4.5 s longer in the run than the plan's 32.6 s model. So the two jobs sent
  before START flew ~55 s early: spare 14 waited 14 s for the last formation drone (_3), spare 23 hovered
  54 s extra beside relay 0 at the narrow end; the take-off waits and late landings cascade from there.
- Fix T9-85 (commit 561ffb5): `swaps.shift_from_takeoffs` (ON): before START the shift follows the latest
  real formation take-off, plus the same stretch extrapolated to the take-offs still to come. Tests 437 pass.
- Probe b006 (1 run, s8 on ok_11_50_106, max 16 min, next to the searches so its separation does not count)
  started 08:15 IST; watch-b006 pid 51235 alive, target runs/t9_batches/b006/DONE (checked 08:15 IST).
- 08:28 IST probe b006 result: shift estimate 153.4 s (2nd take-off) -> 155.3 s (4th) vs real START shift
  156.25 s; job 1 sent at +155 (b005: +101), spare 14 take-off wait 2 s (b005: 14 s). T9-85 works. Two-way
  correction added after the probe started (commit 3f647e3; the probe ran the one-way version). Tests 437 pass.
- Running: searches rev2_f6 + rev2_w100b (26 procs, started 08:09 IST, ~1-1.5 h), watchers 47708 / 47724.
- NEXT ROUND (a search ends): pick the best verified ok_*.json of rev2_f6 / rev2_w100b; batch b007 = 16 runs
  (s1-s10 + the 6 failure cases as in b005) on it, on the T9-85 code, ONLY when both searches have ended
  (T9-82; if one ends first, wait for the other - its watcher starts a round); for w100b add
  set geofence.v.edge_half_width_m=100. If no complete plan: more seeds of the better search.
- 08:33 IST: b006 ended (cut at 16 min as planned), READ written; watch-b006 fires into the busy lock (no round needed).
  rev2_w100b already has 1 COMPLETE plan (gap 45 seed 14, 31 handovers, 24.0 m) after 13 rows; rev2_f6 0 rows yet.

## Round 10:28-10:45 IST 28 Nov (watcher: rev2_w100b finished)
- Watcher check 10:29 IST: tmux had search-rev2_f6, watch-rev2_f6 (pid 47708, target rev2_f6/DONE), sim, this
  round; watch-rev2_w100b fired as expected; backstop timer next run in 3 min - OK.
- rev2_w100b: **13/120 complete** (V +-100, + 4 m, all verify OK, 24.0-24.05 m). READ written.
- rev2_f6: 0/39, every row stops after 2 jobs (relay 3 first-round handover impossible with 6 m fence room at
  +-80). Stopped (tmux killed, watcher file removed, STOPPED + READ). T9-86: V +-100 from now on.
- Started b007 (16 runs on ok_11_45_51, set geofence.v.edge_half_width_m=100 + 6 side angles; kills: gimbal_22@150
  spare in transit, gimbal_7@514 mid-handover) at 10:30 IST; watch-b007 pid 58541 alive, target
  runs/t9_batches/b007/DONE (checked 10:30 IST). Nothing else heavy runs alongside (T9-82).
- NEXT ROUND (b007 done): read it (batch_waits.py b007, shift_tally.py b007, plan_vs_run.py on failures; exposure
  from t9_check). >= 8 plain clean + failure cases -> rung 2 (T9 scenario for run_queue.py, apt timers,
  nvidia-smi in container). Else fix; back-up plans: the other 12 ok_*.json in rev2_w100b
  (e.g. ok_11_45_14, ok_11_50_39, ok_11_50_54).

## Round 10:47-11:30 IST 28 Nov (watcher: b007 finished)
- Watcher check 10:48 IST: tmux had sim + this round; watchers dir empty (watch-b007 fired as expected on
  b007/DONE); backstop timer next run in 5 min - OK.
- b007 read (READ written): 16 FAIL, all by separation at sim 680-695 s (wall ~10 min):
  11x surveyor 0 vs relay-3 spare 23 (19.6-19.98 m), 4x old relay _4 vs spare 22, s2 10 vs 16 at 1071 s.
  - 0 vs 23: after the handover the spare's side point followed the old relay's HEARD position; _4 braked
    in a safety hold (vs 22) -> 23 braked 9.2 -> 3.4 m/s, surveyor 0 (7 m to the side) closed in.
    Fix T9-87 `swaps.relay_slide_anchor` (ON): after H, side point = computed place + lag frozen at H.
  - _4 vs 22: 22's take-off waited 4-9 s (spare 23 still hovering over the next pad); then 22 flew out
    60-100 m behind plan. Measured (/tmp script, 22 take-offs): job->lift 2.2 s (plan 8), climb 19.2 (18.8),
    top->10 m out 12.4-16.8 s (plan ~6.5: 3.8 s overshoot settle + creeping 3 m leg to the track).
    Fix T9-88 `swaps.out_on_plan` (ON): JOB carries launch_t; spare hovers at the top until the planned
    gate-leg start, then pad -> track -> gate as one fly_path.
- Tests 443 pass. Commit c08b987.
- Started b008 (= b007 on the new code) 10:56 IST; watch-b008 pid 61832 alive, target
  runs/t9_batches/b008/DONE (checked 10:56 IST).
- NEXT ROUND (b008 done): read it (out_on_plan_wait / out_on_plan_late events: how early/late spares are;
  batch_waits.py, shift_tally.py, plan_vs_run.py). If clean enough -> rung 2.

## Interactive session 28-29 Nov ~23:20-01:10 IST (owner present; Reviews 4-7, D58-D62) - NEWEST
- Round lock held by tmux `t9-manual` (this session): headless rounds do not start meanwhile.
- Done: T9-109 (hold rule), replay library (tools/t9loop/replay.py, 40 cases) + r001 baseline READ,
  failure atlas + plan adherence (runs/t9loop/atlas/), T9-111 (ride slack), T9-112 (measured take-off
  timings), T9-113 (fake wait_disarmed time-out), T9-114 (relay 3 at the turn, evidence), hourly
  cross-review timer t9-xreview.timer (D62).
- Running: search rev2_nb (watch-rev2_nb, after-rev2_nb -> b010), replay r002 (watch-r002), backstop,
  xreview. Searches rev2_ma/mb/na stopped + READ.
- Next: read r002 vs r001; b010 when rev2_nb has a plan; then Review 6 item 2 (rule pruning) with D60.

## Round 04:17-04:25 IST 29 Nov (watcher: rev2_nd finished)
- Watcher check 04:18 IST: watch-b010 pid 403782 alive -> runs/t9_batches/b010/DONE; watch-rev2_ne pid 399398
  alive -> rev2_ne/DONE; watch-rev2_ng pid 405230 alive -> rev2_ng/DONE; rev2_nf watcher file stale (search
  stopped, STOPPED+READ, nothing to do). Backstop timer next run in ~2 min - OK.
- rev2_nd read (READ written): 0/42 complete, 11-26 handovers (T9-120). rev2_ng started by its queued waiter.
- Ladder: rung 1, 0 clean. Running: b010 (10 plain seeds on rev2_ne ok_11_47_2, V +-120), rev2_ne, rev2_ng.
- NEXT ROUND (b010 done): read it (atlas, plan adherence, breach tags, exposure); >= 8 clean -> rung 2 at once.
