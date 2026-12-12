#!/bin/bash
# FAST-LIO2 baseline on a Hilti 2022 bag (rosbag play at real time), evaluated like the DMSA demo.
set -u
BAG=${BAG:-/data/exp14_basement_2.bag}
GT=${GT:-/data/exp14_basement_2_imu.txt}
OUT=${OUT:-/data/out_fastlio}
RATE=${RATE:-1.0}
PORT=$((11300 + ${ROS_DOMAIN_ID:-222}))
export ROS_MASTER_URI=http://localhost:$PORT
source /fastlio_ws/devel/setup.bash
mkdir -p "$OUT"; rm -f "$OUT/traj.tum"
roscore -p $PORT > "$OUT/roscore.log" 2>&1 & sleep 3
rosparam load /fastlio_ws/src/fastlio_cfg/hilti_hesai.yaml
[ -n "${BLIND:-}" ] && rosparam set preprocess/blind $BLIND
rosparam set feature_extract_enable false; rosparam set point_filter_num 4
rosparam set max_iteration 3; rosparam set filter_size_surf 0.5; rosparam set filter_size_map 0.5
rosparam set cube_side_length 1000; rosparam set runtime_pos_log_enable false
rosrun fast_lio fastlio_mapping > "$OUT/fastlio.log" 2>&1 &
python3 /fastlio_ws/src/fastlio_cfg/odom_to_tum.py "$OUT/traj.tum" & sleep 2
T0=$(date +%s)
rosbag play -q -r $RATE "$BAG" --topics /hesai/pandar /alphasense/imu
sleep 3
echo "[fastlio] wall time: $(( $(date +%s) - T0 )) s, poses: $(wc -l < $OUT/traj.tum)"
pkill -INT -f fastlio_mapping; pkill -INT -f odom_to_tum; sleep 1; pkill -INT roscore
grep -v '^#' "$GT" > /tmp/gt.tum
evo_ape tum /tmp/gt.tum "$OUT/traj.tum" -a --t_max_diff 0.02 --no_warnings | tee "$OUT/ape.txt"
