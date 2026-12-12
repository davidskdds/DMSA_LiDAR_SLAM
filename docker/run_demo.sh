#!/bin/bash
# Headless DMSA-SLAM demo: process a rosbag offline, then evaluate APE against ground truth.
# Env: BAG, GT, OUT, CONFIG (hilti_2022 | newer_college_ouster_128 | ...), APE_MAX (PASS threshold, m)
set -u
BAG=${BAG:-/data/exp14_basement_2.bag}
GT=${GT:-/data/exp14_basement_2_imu.txt}
OUT=${OUT:-/data/out_dmsa}
CONFIG=${CONFIG:-hilti_2022}
APE_MAX=${APE_MAX:-0.5}
PORT=$((11300 + ${ROS_DOMAIN_ID:-222}))
source /dmsa_ws/devel/setup.bash
export ROS_MASTER_URI=http://localhost:$PORT
mkdir -p "$OUT"; rm -f "$OUT/Poses.txt" "$OUT/PointCloud.pcd"
[ -f "$BAG" ] || { echo "[demo] missing bag $BAG (see docker/fetch_hilti.sh)"; echo "[demo] RESULT: FAIL"; exit 1; }
echo "[demo] bag=$BAG config=$CONFIG out=$OUT master port=$PORT nproc=$(nproc)"
LOG=$OUT/dmsa.log
T0=$(date +%s)
roslaunch -p $PORT /dmsa_ws/src/dmsa_slam_ros/docker/demo.launch config:=$CONFIG bag:=$BAG out:=$OUT > "$LOG" 2>&1 &
PID=$!
# the node keeps spinning after the bag is processed: stop it when it reports completion
while kill -0 $PID 2>/dev/null; do
  if grep -q "Processing of rosbags/s finished" "$LOG"; then break; fi
  sleep 5
done
T1=$(date +%s)
kill -INT $PID 2>/dev/null; wait $PID 2>/dev/null
grep -E "Processing of rosbags|Error|error" "$LOG" | tail -5
echo "[demo] processing wall time: $((T1-T0)) s"
N=$(wc -l < "$OUT/Poses.txt" 2>/dev/null || echo 0)
echo "[demo] poses written: $N, keyframe cloud: $(head -c 2000 $OUT/PointCloud.pcd 2>/dev/null | grep -a ^POINTS)"
if [ "$N" -lt 10 ]; then echo "[demo] RESULT: FAIL"; exit 1; fi
if [ -f "$GT" ]; then
  # GT files have a '# ...' header and TUM columns
  grep -v '^#' "$GT" > /tmp/gt.tum
  evo_ape tum /tmp/gt.tum "$OUT/Poses.txt" -a --t_max_diff 0.02 --save_results "$OUT/ape.zip" --no_warnings | tee "$OUT/ape.txt"
  RMSE=$(awk '$1=="rmse"{print $2}' "$OUT/ape.txt")
  MAX=$(awk '$1=="max"{print $2}' "$OUT/ape.txt")
  echo "[demo] APE translation (SE3 Umeyama): rmse=$RMSE m max=$MAX m"
  if [ -n "$RMSE" ] && python3 -c "import sys; sys.exit(0 if float('$RMSE') < $APE_MAX else 1)"; then
    echo "[demo] RESULT: PASS"
  else
    echo "[demo] RESULT: FAIL"; exit 1
  fi
else
  echo "[demo] no GT ($GT); trajectory produced"; echo "[demo] RESULT: PASS"
fi
