#!/bin/bash
# failset.sh - T12 Review 2 item 3 (Dev 2): the fixed failure set on the two-sortie mission (fake
# autopilot, full size, 1 km world), 2 seeds per case, 12 runs side by side, then the score table.
#   bash tools/t12/failset.sh VARIANT [--set KEY=VALUE ...]    e.g.  columns   |  gateways --set mission.relays=gateways
# Cases (item 3's numbering; 5 is in-flight only). Sortie 1's line sweeps half a pass + one pass (segments 0, 1):
# the kills fire in pass 1 (middle = halfway, turn = its start) and 60 / 100 s after START, all while sweeping.
#   1 relay killed mid-line    2 relay killed at a turn    3 surveyor killed mid-line
#   4 surveyor killed at the line's east end at a turn    6 surveyor silent 10 s, then back
#   7 GCS radio outage 15 s    8 10 % extra packet loss    9 BER 1e-4
#   10 R_COMM 90 / 75 (params file)    11 T_MAX_BATTERY 15    12 two failures 40 s apart
cd "$(dirname "$0")/../.."
PY=${PY:-$HOME/.venvs/uavx/bin/python}
VAR=${1:?variant name}; shift
C=$(git rev-parse --short HEAD)
declare -A CASES=(
  [c01_relay_mid]="--kill relay:2@middle:1"
  [c02_relay_turn]="--kill relay:3@turn:1"
  [c03_surv_mid]="--kill surveyor:5@middle:1"
  [c04_surv_end]="--kill surveyor:10@turn:1"
  [c06_silent10]="--kill surveyor:6~10@middle:1"
  [c07_gcs15]="--kill gcs~15@middle:1"
  [c08_loss10]="--radio 0:extra_loss:0.1"
  [c09_ber]="--radio 0:ber:1e-4"
  [c10_rcomm90]="--set params_file=tools/t12/params_R90.yaml"
  [c10_rcomm75]="--set params_file=tools/t12/params_R75.yaml"
  [c11_tmax15]="--set params_file=tools/t12/params_T15.yaml"
  [c12_two]="--kill relay:2@60 --kill surveyor:7@100"
)
mkdir -p runs/t12 /tmp/t12_logs
for SEED in 1 2; do
  for K in "${!CASES[@]}"; do
    TAG="T12F_${VAR}_${C}_${K}"
    $PY -m mission.tools.t7r2_dry_run --seed $SEED --speedup 4 --no-panel \
        --set mission.refuse_bad_plan=false ${CASES[$K]} "$@" --tag _$TAG > /tmp/t12_logs/${TAG}_s$SEED.log 2>&1 &
  done
  wait
done
$PY analysis/t12_failscore.py runs "T12F_${VAR}_${C}" | tee runs/t12/T12F_${VAR}_${C}.md
