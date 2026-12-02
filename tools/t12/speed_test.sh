#!/bin/bash
# speed_test.sh - (MODE=stop: entries are SPEED:STOP_ACCEL, e.g. "14:2.5 14:5.3")
# T12 Rev 2 item 3: the speed test, start to finish (own container, camera-off).
#   bash tools/t12/speed_test.sh OUTDIR "10 14 18" [accel]
# Image uavx-t11 must hold the code (docker build from task/T11). Results: OUTDIR/{runs,kit,log.txt}.
set -u
OUT="${1:?out dir}"; SPEEDS="${2:?speeds}"; ACC="${3:-2.5}"; MODE="${MODE:-speed}"
SC=/workspace/mission/scenarios/t12_speed3.yaml; C="${CNAME:-uavx_speed}"; FUEL="${HOME}/uavx-lab-cache/fuel"
mkdir -p "$OUT/runs" "$OUT/kit"; cp -r "$FUEL" "$OUT/fuel"; chown -R 1000:1000 "$OUT"
docker rm -f $C >/dev/null 2>&1
docker run -d --name $C -e LIBGL_ALWAYS_SOFTWARE=1 -e GZ_PARTITION=speed -e GZ_IP=127.0.0.1 -v "$OUT/runs:/workspace/runs" \
  -v "$OUT/kit:/workspace/uavsim/uavsim_runs" -v "$OUT/fuel:/home/meitychallenge/.gz/fuel" -w /workspace uavx-t11 sleep infinity >/dev/null || exit 1
ROS="source /opt/ros/humble/setup.bash && cd /workspace"
for v in $SPEEDS; do
  echo "== $v m/s  $(date -u +%T)" | tee -a "$OUT/log.txt"
  docker exec $C bash -c "$ROS/uavsim && ./bin/uavsim up $SC --seed 1 --team mpstme_skyquest" >> "$OUT/log.txt" 2>&1
  for i in $(seq 1 60); do n=$(docker exec $C pgrep -c arducopter); [ "${n:-0}" -ge 3 ] && break; sleep 5; done
  sleep 25
  if [ "$MODE" = stop ]; then CMD="python3 -u -m mission.tools.t12_stop_test --speed ${v%%:*} --stop-accel ${v##*:}"
  else CMD="python3 -u -m mission.tools.t12_speed_test --speed $v --accel $ACC"; fi
  docker exec $C bash -c "$ROS && timeout 2400 $CMD" >> "$OUT/log.txt" 2>&1
  echo "exit $?" | tee -a "$OUT/log.txt"
  docker exec $C bash -c "$ROS/uavsim && ./bin/uavsim down $SC" >> "$OUT/log.txt" 2>&1
  docker exec $C pkill -9 -f 'gz sim' 2>/dev/null; docker exec $C pkill -9 -f 'ruby.*gz' 2>/dev/null; sleep 5
done
docker rm -f $C >/dev/null; touch "$OUT/DONE"
