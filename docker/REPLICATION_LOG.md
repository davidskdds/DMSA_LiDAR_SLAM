---
venue: ICRA
year: 2024
repo: davidskdds__DMSA_LiDAR_SLAM
url: https://github.com/davidskdds/DMSA_LiDAR_SLAM
commit: 2d20a58
paper: DMSA - Dense Multi Scan Adjustment for LiDAR Inertial Odometry and Global Optimization
languages: C++
ros: ROS 1 Noetic
upstream_docker: none
replication_files: Dockerfile, docker/demo.launch, docker/run_demo.sh, docker/run_kiss_icp.sh, docker/fetch_hilti.sh, docker/filter_bag.sh, docker/Dockerfile.fastlio, docker/fastlio/ (hilti_hesai.yaml, run_fastlio.sh, odom_to_tum.py, livox_ros_driver msg stub)
base_image: ros:noetic-perception-focal
gpu_required: "no"
data: downloaded Hilti-Oxford 2022 exp14_basement_2 rosbag (6.3 GB, HuggingFace mirror, no account) + exp14_basement_2_imu.txt ground truth (78 KB)
demo: DMSA-SLAM processes the exp14 Basement bag offline (LiDAR+IMU), writes Poses.txt/PointCloud.pcd, evo APE vs ground truth, prints [demo] RESULT
run_command: docker build -t osrr/davidskdds__dmsa_lidar_slam:demo . && docker/fetch_hilti.sh /path/data && docker run --rm --name osrr_dmsa -e ROS_DOMAIN_ID=222 -v /path/data:/data osrr/davidskdds__dmsa_lidar_slam:demo
result: success
result_detail: "Hilti exp14 Basement: 735 poses, APE rmse 0.064 m / max 0.179 m (paper 0.068/0.158); baselines on same data: FAST-LIO2 0.133/0.242 (blind 0.5; diverges 5.75 m with blind 2), KISS-ICP fails 9.18 m (paper: FAST-LIO2 0.200/0.369, KISS-ICP fails)"
fixes: Eigen 3.4.0 installed over focal's 3.3.7 (README requirement); headless launch without RViz and kill after "Processing ... finished" since the node spins forever; pinned rosbags==0.9.19 (newer removed rosbags.serde.serdes needed by evo 1.26) and python-dateutil>=2.8.2 for pandas 2; FAST-LIO2 built with a message-only livox_ros_driver stub
image_size: 4.57 GB (demo), 5.07 GB (fastlio baseline layer)
build_minutes: 17 (first build, network-starved pip downloads; cached rebuild ~4; FAST-LIO layer ~3)
work_minutes: 45
date: "2026-12-06"
---

## Summary

DMSA-SLAM (ROS 1 Noetic catkin package, header-only C++17 core) builds in a `ros:noetic-perception-focal`
image with Eigen 3.4.0 and runs fully on CPU. The headless demo processes the Hilti-Oxford 2022
sequence exp14 Basement (one of the paper's Table I sequences) straight from the rosbag and evaluates
the output trajectory with evo (APE, translation part, SE(3) Umeyama alignment, the paper's metric).
Result: rmse 0.064 m / max 0.179 m vs. 0.068 / 0.158 in the paper. Two of the paper's baselines were run
on the same bag: FAST-LIO2 (0.133 / 0.242 m with `blind` 0.5; it diverges with the velodyne default
`blind: 2`) and KISS-ICP (fails, rmse 9.2 m, matching "fails after 9 s" in the paper). DMSA is the most
accurate of the three on this sequence, consistent with the paper's claim. No GPU used or needed.

## Repository

- ROS 1 package `dmsa_slam_ros`: `src/main.cpp`, `src/dmsa_slam_ros.cpp` (rosbag reader, sensor-specific
  PointCloud2 decoding, publishers, result saving), algorithm in `include/DMSA/*.h` (continuous
  trajectory sliding window, DMSA optimiser, keyframe map optimisation, IMU preintegration).
- Configs for Hilti 2022 (Hesai XT32 + Alphasense IMU), Newer College (Ouster 64/128), Livox, custom.
- Launch files start RViz; the node reads bags itself (`bag_dirs`) and writes `Poses.txt` (TUM) and
  `PointCloud.pcd` to `result_dir`. No tests, no Docker files upstream.
- Paper Table I: Hilti exp04/06/14/18, Newer College Parkland/Stairs/Cloister, own data; baselines
  FAST-LIO2, LiLi-OM (N/A on Hilti), KISS-ICP.

## Steps

1. Read README/CMake/node code. Notable: README requires Eigen 3.4.0; after processing, the node prints
   `Processing of rosbags/s finished . . .` and then spins forever, so the demo script watches for that
   line and stops roslaunch (master on port 11522 = 11300 + ROS_DOMAIN_ID 222).
2. Data: the Hilti 2022 S3 URLs return 403; the dataset page now links a public HuggingFace mirror
   (`Hilti-Research/hilti-slam-challenge-2022`). Bags are 6–22 GB (cameras included); chose exp14_basement_2
   (6.3 GB, smallest Table I sequence, dense GT `exp14_basement_2_imu.txt`). Downloaded at ~10 MB/s.
   The < 2 GB guideline could not be met: no Table I sequence is smaller, and rosbag chunks interleave
   camera data, so a partial download is not possible.
3. Dockerfile: ros:noetic-perception-focal + Eigen 3.4.0 (same as `helpers/updateEigenUbuntu20.04.sh`)
   + evo + kiss-icp, `catkin build -j3`. First build OK (dmsa_slam_ros compiled in 1 min 49 s).
4. First demo run: DMSA OK (735 poses, 315 s wall) but evo failed:
   `ModuleNotFoundError: No module named 'rosbags.serde.serdes'`. Pinning rosbags 0.9.23 still failed;
   tested versions in a container: 0.9.11/0.9.16/0.9.19 work -> pinned `rosbags==0.9.19`; also
   `python-dateutil>=2.8.2` (pip warned pandas 2.0.3 needs it; focal has 2.7.3). Added an import check
   in the Dockerfile.
5. Second demo run: PASS, APE rmse 0.0638 m (see below).
6. FAST-LIO2 baseline (`docker/Dockerfile.fastlio`, FAST_LIO commit 7cc4175 + ikd-Tree submodule): built
   against a message-only `livox_ros_driver` stub (CustomMsg/CustomPoint) to avoid the Livox SDK.
   Config = FAST-LIO `velodyne.yaml` defaults with topics, 32 lines and the IMU->LiDAR extrinsics from
   DMSA's `hilti_2022.yaml`; the Hesai cloud has no `time` field so FAST-LIO derives per-point time from
   the azimuth. Bag replayed at 1x with `rosbag play`, `/Odometry` written to TUM.
   - default `blind: 2`: diverges (jumps ~25 m after ~15 s), APE rmse 5.75 m / max 16.5 m.
   - `blind: 0.5` (narrow basement): rmse 0.133 m / max 0.242 m.
7. KISS-ICP 0.3.0 (pip, default config, LiDAR only) on the same bag: 740 frames at ~100 fps,
   APE rmse 9.18 m / max 28.8 m (failure).

## Result

DMSA demo (`docker run ... osrr/davidskdds__dmsa_lidar_slam:demo`, host load avg 17–23 on 16 cores
during the run, other replications in parallel):

```
[demo] bag=/data/exp14_basement_2.bag config=hilti_2022 out=/data/out_dmsa master port=11522 nproc=16
Processing of rosbags/s finished . . .
[demo] processing wall time: 345 s
[demo] poses written: 735, keyframe cloud: POINTS 81052
APE w.r.t. translation part (m)
(with SE(3) Umeyama alignment)
       max	0.179253
      mean	0.060659
    median	0.056370
       min	0.011438
      rmse	0.063791
[demo] APE translation (SE3 Umeyama): rmse=0.063791 m max=0.179253 m
[demo] RESULT: PASS
```

Comparison on Hilti-Oxford exp14 Basement (APE translation, SE(3) Umeyama, metres):

| Method | this replication rmse / max | paper Table I rmse / max |
|---|---|---|
| DMSA-LIO (repo defaults) | 0.064 / 0.179 | 0.068 / 0.158 |
| FAST-LIO2, blind 2 (velodyne default) | 5.751 / 16.477 (diverges) | 0.200 / 0.369 |
| FAST-LIO2, blind 0.5 | 0.133 / 0.242 | – |
| KISS-ICP 0.3.0 defaults | 9.184 / 28.846 (fails) | fails after 9 s |

Processing speed: the node reported a real-time ratio of 0.22 (73 s of data in ~330 s, i.e. ~4.5x the
recording time) under load avg ~20; the README says 2–3x typically. The first run (before the evo fix)
gave 315 s and 735 poses as well.

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/davidskdds__DMSA_LiDAR_SLAM.git
cd davidskdds__DMSA_LiDAR_SLAM
docker build --progress=plain -t osrr/davidskdds__dmsa_lidar_slam:demo .
docker/fetch_hilti.sh /path/data exp14_basement_2          # 6.3 GB bag + GT
docker run --rm --name osrr_dmsa -e ROS_DOMAIN_ID=222 -v /path/data:/data osrr/davidskdds__dmsa_lidar_slam:demo
# baselines
docker run --rm --name osrr_dmsa_kiss -v /path/data:/data osrr/davidskdds__dmsa_lidar_slam:demo \
    /dmsa_ws/src/dmsa_slam_ros/docker/run_kiss_icp.sh
docker build --progress=plain -f docker/Dockerfile.fastlio -t osrr/davidskdds__dmsa_lidar_slam:fastlio .
docker run --rm --name osrr_dmsa_fastlio -e ROS_DOMAIN_ID=222 -e BLIND=0.5 -v /path/data:/data \
    osrr/davidskdds__dmsa_lidar_slam:fastlio
```
Other sequences: `BAG=/data/<seq>.bag GT=/data/<seq>_imu.txt` (exp16/exp18 have dense GT; exp04/05/06
only sparse control points). Newer College: `CONFIG=newer_college_ouster_128` (bags on Google Drive, not tried).

## Limitations / notes

- Only one Table I sequence was run (exp14, 6.3 GB); the other Hilti sequences are 8–15 GB and Newer
  College is hosted on Google Drive. Data were kept outside the repo.
- Output files are written as root inside the mounted volume (chown afterwards).
- DMSA poses and GT are both IMU-frame by config; KISS-ICP poses are in the LiDAR frame (~5 cm lever arm,
  negligible against its 9 m error).
- FAST-LIO2 is replayed in real time, so its result can depend on host load; with the velodyne default
  `blind: 2` it diverged here while the paper reports 0.200 m (the paper's exact FAST-LIO config is unknown).
  LiLi-OM was not run (the paper itself reports N/A on Hilti).
- `docker/filter_bag.sh` (strip bag to LiDAR+IMU) was not exercised.
- The released code uses Barycentric Rational interpolation instead of the paper's cubic Hermite spline
  (README note); the accuracy still matches the paper on exp14.
