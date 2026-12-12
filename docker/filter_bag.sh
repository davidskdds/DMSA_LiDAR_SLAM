#!/bin/bash
# Strip a Hilti 2022 bag to the LiDAR + IMU topics DMSA needs (optional; not needed by the demo, which reads only these topics anyway).
# Usage (inside the image): docker run --rm -v /path/to/data:/data osrr/davidskdds__dmsa_lidar_slam:demo \
#          /dmsa_ws/src/dmsa_slam_ros/docker/filter_bag.sh /data/exp14_basement_2.bag /data/exp14_lidar_imu.bag
source /opt/ros/noetic/setup.bash
rosbag filter "$1" "$2" "topic in ['/hesai/pandar', '/alphasense/imu']"
