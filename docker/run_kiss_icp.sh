#!/bin/bash
# KISS-ICP baseline (LiDAR only, default settings, as in the paper's Table I) on the same bag,
# evaluated like the DMSA demo (evo APE translation, SE(3) Umeyama).
set -u
BAG=${BAG:-/data/exp14_basement_2.bag}
GT=${GT:-/data/exp14_basement_2_imu.txt}
OUT=${OUT:-/data/out_kiss}
TOPIC=${TOPIC:-/hesai/pandar}
mkdir -p "$OUT"; cd "$OUT"
T0=$(date +%s)
kiss_icp_pipeline --dataloader rosbag --topic "$TOPIC" "$BAG" 2>&1 | tail -20
echo "[kiss] wall time: $(( $(date +%s) - T0 )) s"
TUM=$(ls -t "$OUT"/results/*/*tum*.txt "$OUT"/results/latest/*tum*.txt 2>/dev/null | head -1)
echo "[kiss] trajectory: $TUM ($(wc -l < "$TUM") poses)"
grep -v '^#' "$GT" > /tmp/gt.tum
evo_ape tum /tmp/gt.tum "$TUM" -a --t_max_diff 0.02 --no_warnings | tee "$OUT/ape.txt"
