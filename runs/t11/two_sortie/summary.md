# T11 Review 1 item 4a: the two-sortie mission (T7r2 / T8 agents) in the 1 km world, column relays on two heights

Commit d2e270c4. Fake autopilot, full size (12 surveyors + 6 column relays at 30 / 54 m + 1 spare), no cameras, rectangle fence, work 30 m, transit 78 m (T11-12).

Command: `python -m mission.tools.t7r2_dry_run --seed N --speedup 4 --no-panel --set mission.refuse_bad_plan=false --tag _T11two_d2e270c4`

The plan itself says the timeline does not fit (refuse_bad_plan off so it flies anyway).

| seed | end | closest airborne pair m | fence | max commanded m/s | radio (lowest share) | sorties over 1,080 s | longest sortie s | sweep s1 / s2 (s) | all landed | check |
|---|---|---|---|---|---|---|---|---|---|---|
| 1 | lab_end_time | 22.68 | 0 out | 9.547 | FAIL (0.99778) | 14 | 1449.4 | 0.2 / 0.2 | yes | FAIL: battery, connectivity, sweep_window |
| 2 | lab_end_time | 21.74 | 0 out | 9.541 | pass (1.0) | 14 | 1450.9 | 0.2 / 0.2 | yes | FAIL: battery, sweep_window |
| 3 | lab_end_time | 22.45 | 0 out | 9.57 | pass (1.0) | 14 | 1442.2 | 0.2 / 0.2 | yes | FAIL: battery, sweep_window |
| 4 | lab_end_time | 22.2 | 0 out | 9.599 | pass (1.0) | 14 | 1448.2 | 0.2 / 0.2 | yes | FAIL: battery, sweep_window |
| 5 | lab_end_time | 21.06 | 0 out | 9.554 | pass (1.0) | 14 | 1464.8 | 0.2 / 0.2 | yes | FAIL: battery, sweep_window |
| 6 | lab_end_time | 22.59 | 0 out | 9.552 | pass (1.0) | 14 | 1448.3 | 0.2 / 0.2 | yes | FAIL: battery, sweep_window |
| 7 | lab_end_time | 20.57 | 0 out | 9.548 | pass (1.0) | 14 | 1451.9 | 0.2 / 0.3 | yes | FAIL: battery, sweep_window |
| 8 | lab_end_time | 21.52 | 0 out | 9.708 | pass (1.0) | 14 | 1442.6 | 0.2 / 0.2 | yes | FAIL: battery, sweep_window |
