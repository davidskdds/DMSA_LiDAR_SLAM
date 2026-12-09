# DMSA-SLAM (ICRA 2024, "DMSA - Dense Multi Scan Adjustment for LiDAR Inertial Odometry
# and Global Optimization") -- ROS 1 Noetic + Eigen 3.4.0, CPU only, headless.
#
# Build:
#   docker build --progress=plain -t osrr/davidskdds__dmsa_lidar_slam:demo .
#
# Data (Hilti-Oxford 2022, public on HuggingFace, no account): the demo needs a rosbag
# with /hesai/pandar + /alphasense/imu and the matching ground truth. The original bag is
# 6.3 GB (cameras included); docker/fetch_hilti.sh downloads it and the GT, and
# docker/filter_bag.sh can strip it to LiDAR+IMU only.
#   docker/fetch_hilti.sh /path/to/data exp14_basement_2
#
# Run the demo (processes the bag offline, writes Poses.txt/PointCloud.pcd, then computes
# APE (translation, SE(3) Umeyama alignment, evo) against the GT, prints [demo] RESULT):
#   docker run --rm --name osrr_dmsa -e ROS_DOMAIN_ID=222 -v /path/to/data:/data \
#       osrr/davidskdds__dmsa_lidar_slam:demo
#   (options via env: BAG=/data/x.bag GT=/data/x_imu.txt OUT=/data/out_dmsa CONFIG=hilti_2022)
#
# Baseline (KISS-ICP, LiDAR only, as in Table I of the paper):
#   docker run --rm --name osrr_dmsa_kiss -v /path/to/data:/data \
#       osrr/davidskdds__dmsa_lidar_slam:demo /dmsa_ws/src/dmsa_slam_ros/docker/run_kiss_icp.sh

FROM ros:noetic-perception-focal

ENV DEBIAN_FRONTEND=noninteractive PIP_NO_CACHE_DIR=1

RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential cmake git wget unzip python3-pip python3-catkin-tools \
        ros-noetic-pcl-conversions ros-noetic-tf ros-noetic-rosbag \
        libboost-filesystem-dev libboost-iostreams-dev libpcl-dev \
    && rm -rf /var/lib/apt/lists/*

# README: Eigen 3.4.0 is required (Ubuntu 20.04 ships 3.3.7). Same as helpers/updateEigenUbuntu20.04.sh.
RUN cd /tmp && wget -q -O eigen.zip https://gitlab.com/libeigen/eigen/-/archive/3.4.0/eigen-3.4.0.zip \
    && unzip -q eigen.zip \
    && rm -rf /usr/include/eigen3/Eigen /usr/include/eigen3/unsupported /usr/include/eigen3/signature_of_eigen3_matrix_library \
    && mv eigen-3.4.0/Eigen eigen-3.4.0/unsupported eigen-3.4.0/signature_of_eigen3_matrix_library /usr/include/eigen3/ \
    && rm -rf /tmp/eigen*

# Evaluation (evo) and the LiDAR-only baseline (KISS-ICP) used in the paper's Table I.
# rosbags>=0.9.20 removed rosbags.serde.serdes (evo 1.26 import error); focal python-dateutil is too old for pandas 2
RUN pip3 install "evo==1.26.0" "kiss-icp==0.3.0" "rosbags==0.9.19" "python-dateutil>=2.8.2" \
    && python3 -c "import evo.main_ape, kiss_icp; from rosbags.highlevel import AnyReader; print('evo ok')"

COPY . /dmsa_ws/src/dmsa_slam_ros
WORKDIR /dmsa_ws
ARG JOBS=3
RUN . /opt/ros/noetic/setup.sh \
    && catkin config --extend /opt/ros/noetic -DCMAKE_BUILD_TYPE=Release \
    && catkin build -j${JOBS} --no-status dmsa_slam_ros

ENV ROS_DOMAIN_ID=222
CMD ["/dmsa_ws/src/dmsa_slam_ros/docker/run_demo.sh"]
