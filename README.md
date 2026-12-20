# DMSA-SLAM
DMSA LiDAR SLAM is a robust and accurate package for LiDAR and IMU based mapping. First point clouds within a sliding time window are optimized conjointly with so called static points from the map and IMU measurements. When a new keyframe is added to the map, related keyframes are optimized. All keyframes are kept in the map, but only the latest ones (`last_n_keyframes_for_optim`) are used for tracking and keyframe optimization.
For point cloud alignment, **Dense Multi Scan Adjustment** (DMSA) is used. Details can be found in our paper ([IEEE](https://ieeexplore.ieee.org/document/10610818)/[arXiv](https://arxiv.org/abs/2402.19044)).

If you use DMSA-SLAM in an academic work, please cite:
  ```bibtex
  @INPROCEEDINGS{10610818,
  author={Skuddis, David and Haala, Norbert},
  booktitle={2024 IEEE International Conference on Robotics and Automation (ICRA)}, 
  title={DMSA - Dense Multi Scan Adjustment for LiDAR Inertial Odometry and Global Optimization}, 
  year={2024},
  volume={},
  number={},
  pages={12027-12033},
  doi={10.1109/ICRA57147.2024.10610818}}
  ```

**The use of IMU data is not mandatory, but recommended.**

## Updates

### 2026-12-20: Code rewritten and optimized

- **More accurate:** about the same accuracy as in the [paper](https://arxiv.org/abs/2402.19044) on the easier sequences and clearly lower errors on the difficult ones (see table).
- **Faster:** analytic derivatives replace the numerical ones in the optimization.
- **More robust tracking:** scans are registered to the keyframes with the largest overlap instead of the closest ones, and lost tracking is detected and, if possible, recovered.
- **Loop closure:** when the sensor returns close to an earlier keyframe, the accumulated drift is corrected. Optionally, all keyframes of the loop are optimized with DMSA afterwards (`optimize_keyframes_after_loop_closure`).
- **Global optimization (optional):** all keyframes are optimized together with DMSA at the end of the processing (`use_global_optimization`).
- **Better IMU handling:** the gyroscope bias is estimated continuously instead of only once at the beginning, and the mapping waits for IMU data that starts late, so that the map is aligned with gravity.
- **Cleaner code:** ROS-independent core library with unit tests and reproducible results.

Position error (RMSE) on the Hilti-Oxford sequences that are evaluated in the paper:

| Sequence | Paper | This version | Improvement |
|---|---|---|---|
| exp04 Construction | 0.022 m | 0.021 m | - |
| exp06 Construction | 0.047 m | 0.048 m | - |
| exp14 Basement | 0.068 m | 0.035 m | 49 % |
| exp18 Corridor | 0.378 m | 0.096 m | 75 % |

Mean of three runs with different random seeds. The default parameters were tuned on these sequences. The other datasets of the paper were not evaluated again.

<figure>
<img src="./doc/basement_bv.png" alt="drawing" width="600"/>
<figcaption>Fig.1 - Resulting keyframe point cloud of sequence exp14 Basement of the Hilti-Oxford Dataset. The estimated trajectory is marked with a red line.</figcaption>
</figure>


<figure>
<p align='left'>
    <img src="./doc/stairs.gif" alt="drawing" width="600"/>
</p>
<figcaption>Fig.2 - Running DMSA SLAM on the stairs sequence of the Newer College Dataset.</figcaption>
</figure>


# Contents

- [Preface](#preface) 

- [Supported Sensors](#supported-sensors) 

- [Prerequisites](#prerequisites) 

- [Sample Data](#sample-data) 

- [Installation](#installation)

- [Setup](#setup)

- [Run](#run)

- [Code Structure](#code-structure)

- [Generate Dense Point Cloud](#generate-dense-point-cloud)


## Preface
The package is primarily designed as an offline mapping module and the default parameters are optimized towards robustness and accuracy. The processing speed is highly dependent on the hardware used and the data acquisition environment. The processing time is close to the recording time with 4 threads on a desktop computer, but sections in narrow or complex environments take longer. Indoor sequences with a dense environment take longer. The number of points per scan is limited to `max_num_points_per_scan`, except for points within `min_distance_ds` (20 m by default), which are all kept after the voxel grid filter. With `min_distance_ds: 0.0`, the maximum is a hard limit.

**Note:** In order to publish the software under the MIT license, a different type of interpolation was used to calculate the dense trajectory poses, in contrast to the published [paper](https://arxiv.org/abs/2402.19044). While [Cubic Hermitian spline interpolation](https://github.com/ttk592/spline) was used for the results published in the paper, in the published software [Barycentric Rational interpolation](https://live.boost.org/doc/libs/1_72_0/libs/math/doc/html/math_toolkit/barycentric.html) is used. This change and the continuous development of the software may lead to minor deviations in accuracy compared to the published results.

**Input:** Rosbag with LiDAR (PointCloud2-Messages) and IMU data

**Output:** Trajectory as Pose.txt file (TUM-format) and resulting keyframe point cloud as .pcd file


## Supported Sensors
The package can work with LiDAR data from the following manufacturers (the sensors ROS driver must be configured in such a way that time stamp and ring id are provided for each point):
- **Ouster** (tested with OS0-128, OS1-64, OS1-128)
- **Hesai** (tested with PandarXT-32)
- **Velodyne** (tested with VLP-16)
- **Robosense** (tested with RS-Bpearl)
- **Livox** (tested with Mid-360)

**Info for Livox-LiDARs:** Livox LiDARs are now also supported. To process point clouds from Livox LiDARs please record your data using the [livox_ros_driver2](https://github.com/Livox-SDK/livox_ros_driver2) and configure it to provide the points as PointCloud2-Messages in the PointXYZRTLT format. **Attention**: Currently there is a bug in the [livox_ros_driver2](https://github.com/Livox-SDK/livox_ros_driver2). The README states that the timestamps per point are in seconds, but they are actually in nanoseconds. Therefore, a sensor configuration with the name "livoxXYZRTLT_ns" is provided in this repo. For the case that the bug is fixed promptly and the timestamps are then available in seconds, an configuration "livoxXYZRTLT_s" is also provided.


## Prerequisites
The package was developed with the following packages:

- Ubuntu 20.04
- ROS Noetic
- Eigen 3.4.0

Compatibility with other Ubuntu/ROS/Eigen versions should be possible, but has not been tested.

### 1. Install ROS Noetic
Instructions for installing ROS Noetic can be found [here](http://wiki.ros.org/noetic/Installation). 

### 2. Update Eigen to Eigen 3.4.0
Unfortunately, Eigen 3.4.0 is not available via apt package management on Ubuntu 20.04. You can download the latest Eigen version from [here](https://eigen.tuxfamily.org/index.php?title=Main_Page) and follow the instructions.

You can also use the provided shell script, that will update your Eigen version to 3.4.0 on Ubuntu 20.04:

`sh helpers/updateEigenUbuntu20.04.sh`

## Sample Data
Sequences from the Hilti 2022 Oxford Dataset and the Newer College Dataset were mainly used for the evaluations in the published paper.
For these datasets, configurations are provided as launch files in this package so that the sequences can be processed directly after adapting the Rosbag file paths. The sequences of the Hilti 2022 Oxford Dataset can be downloaded [here](https://hilti-challenge.com/dataset-2022.html) and those of the Newer College Dataset [here](https://ori-drs.github.io/newer-college-dataset/).

## Installation

### 1. Create workspace:
`mkdir catkin_ws`
### 2. Create source folder:
`cd catkin_ws && mkdir src && cd src`
### 3. Clone repository:
`git clone https://github.com/davidskdds/DMSA_LiDAR_SLAM.git`
### 4. Compile
`cd .. && catkin_make`

The package is compiled with optimisations (`Release`) by default.

### 5. Run the unit tests (optional)
`catkin_make run_tests_dmsa_slam_ros && catkin_test_results`


## Setup
The main SLAM settings are defined in `config/slam_settings.yaml` and should not have to be adjusted. All parameters are described in this file. Parameters that are unknown to the software, for example because of a typing error, are reported as a warning at startup. Invalid values are rejected with an error message.

The number of CPU threads is set with `num_threads`. The result does not depend on this number, and repeated runs with the same data give the same result.

The following changes are made in `config/custom.yaml`, `config/hilti_2022.yaml`, `config/newer_college_ouster_64.yaml` or `config/newer_college_ouster_128.yaml`

### 1. Rosbag Directories (bag_dirs)
The software processes the data directly from the Rosbag, there is no need to run "`rosbag play ...`". The path to the Rosbag must be specified to process the data.

A Rosbag path could look like this:
`bag_dirs: "/home/user_name/recording.bag"`

Several Rosbags can also be processed directly one after the other. To do this, the rosbag names are separated by spaces:
`bag_dirs: "/home/username/recording1.bag /home/username/recording2.bag"`

**Attention:** The path to a Rosbag or the Rosbag file name must not contain a space character

### 2. Output Directory (result_dir)
By default, the software cyclically saves the current poses (as Poses.txt file) and the current keyframe point cloud (as PointCloud.pcd). The files are overwritten cyclically so that the latest data is always saved.
It is recommended to use home directory (or another folder within home directory) to prevent permission issues.
The parameter could be set like this:

`result_dir: "/home/USERNAME"`


### 3. LiDAR and IMU Settings (not necessary for benchmark dataset configurations like Hilti and Newer College)
Regarding the LiDAR the `sensor` type and the `lidar_topic` must be specified in the .yaml file. The fields of the point clouds are identified by their names:

| `sensor` | required fields besides x, y, z | stamps |
|---|---|---|
| `hesai`, `robosense` | `timestamp`, `ring` | absolute, seconds |
| `ouster` | `t`, `ring` | relative to the message, nanoseconds |
| `velodyne` | `time`, `ring` | relative to the message, seconds |
| `sick` | `ts`, `ring` | relative to the message, seconds |
| `livoxXYZRTLT_s`, `livoxXYZRTLT_ns` | `timestamp` | absolute, seconds or nanoseconds |
| `livox_offset_time`, `livox_wei` | `offset_time` or `t` | relative to the message, nanoseconds |
| `unknown` | - | none, the points are assumed to be equally distributed over the scan duration |

For using an IMU the `imu_topic` and the extrinsics must be specified (see .yaml file). It is also possible to run DMSA-SLAM without IMU data. To do so, set `use_imu: false`.

## Run

### 1. Source Workspace:
`source devel/setup.bash`

### 2. Run Package:
`roslaunch dmsa_slam_ros hilti_2022.launch`

or

`roslaunch dmsa_slam_ros custom.launch`

After the package is started, RViz opens and displays the progress of the processing. In RViz the current pose (white), the processed submap point clouds, map points (grey) and the trajectory (red) are shown.

<figure>
<img src="./doc/rviz_live.png" alt="drawing" width="600"/>
<figcaption>Fig.3 - DMSA-SLAM in RViz.</figcaption>
</figure>


By default, the node keeps running after the processing, so that the map can be inspected. Set `exit_when_finished: true` to stop it automatically.

## Code Structure
- `include/DMSA`, `src/DMSA`: SLAM algorithm (library `dmsa_core`), independent of ROS
  - `DmsaSlam`: processing pipeline from scans and IMU measurements to poses and keyframes
  - `SlidingWindowProblem`: adjustment of the continuous trajectory of the latest scans
  - `KeyframeProblem`: adjustment of the keyframe poses
  - `DmsaOptimizer`: damped Gauss-Newton optimisation of both problems
  - `LoopClosure`, `PoseGraph`: correction of the accumulated drift
  - `KeyframeAlignment`: joint adjustment of many keyframes after a loop closure or at the end of the processing
- `include`, `src`: ROS node, conversion of point cloud messages
- `test`: unit tests

## Generate Dense Point Cloud
If the resulting keyframe point cloud is too sparse for your application, the package [dense_cloud_creator](https://github.com/davidskdds/dense_cloud_creator.git) can be used to generate a dense point cloud including all point clouds in the rosbag.
