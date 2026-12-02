# Camera run B (Dev 2's L4): `8d011810`, seed 613, the README's `tools/demo.sh 613`

The render bundle of the shipped commit's camera run, for the demo video. The full run folder (470 MB),
the kit's log and every check are in package 1's logs archive (`dist/mpstme_skyquest_logs_02a09277.tar.gz`
on Dev 2's node).

- First: `gunzip -k telemetry.csv.gz links.csv.gz` (the video tools read the plain CSVs).
- Video: `python3 -m analysis.t8_make_video docs/video/storyboard_t12_runB.yaml --out demo_t12_613_B.mp4`.
- Verdict (`verdict.json`, organisers' limits on the kit's 10 Hz pose log): FAIL on A1 only (19.73 m,
  1.3 s, sortie 2's launch at 1,650 s); A2-A6 pass. `checks.txt`: every check (`tools/check_run.sh`).
- Timeline: launch 7 s, sweep 325-376 s, landing done before 1,050 s (swap), sortie 2 launch 1,472 s,
  sweep 1,779-1,818 s (ended on all 10 markers), all landed by 2,404 s.
- Reported positions in sortie 2 are about 25 m ahead along the sweep (frame delivery lag; known limit):
  captions should not quote positions.
