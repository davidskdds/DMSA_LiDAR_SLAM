# Copyright (C) 2024 David Skuddis - All Rights Reserved
# You may use, distribute and modify this code under the
# terms of the MIT license.
#
# You should have received a copy of the MIT license with
# this file. If not, please write to: davidskuddis@web.de, or visit: https://opensource.org/license/mit/

cmake_minimum_required(VERSION 3.10)
project(dmsa_slam_ros LANGUAGES C CXX)

# Optimise by default, but respect the choice of the user.
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# Note: -march=native is not used on purpose. It changes the memory alignment of Eigen types, which must be the same as
# in the precompiled PCL libraries.

find_package(catkin REQUIRED COMPONENTS
  geometry_msgs
  pcl_conversions
  rosbag
  roscpp
  sensor_msgs
)
find_package(Eigen3 REQUIRED)
find_package(OpenMP REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io kdtree)

catkin_package(
  INCLUDE_DIRS include
  LIBRARIES dmsa_core
  CATKIN_DEPENDS geometry_msgs pcl_conversions rosbag roscpp sensor_msgs
)

# SLAM algorithm, independent of ROS
add_library(dmsa_core
  src/DMSA/BarycentricInterpolation.cpp
  src/DMSA/Config.cpp
  src/DMSA/ContinuousTrajectory.cpp
  src/DMSA/DmsaOptimizer.cpp
  src/DMSA/DmsaSlam.cpp
  src/DMSA/Geometry.cpp
  src/DMSA/ImuBuffer.cpp
  src/DMSA/ImuPreintegration.cpp
  src/DMSA/KeyframeAlignment.cpp
  src/DMSA/KeyframeMap.cpp
  src/DMSA/KeyframeProblem.cpp
  src/DMSA/LoopClosure.cpp
  src/DMSA/PointSetStatistics.cpp
  src/DMSA/PoseGraph.cpp
  src/DMSA/ScanPreprocessor.cpp
  src/DMSA/SlidingWindowProblem.cpp
  src/DMSA/TrajectoryLog.cpp
  src/DMSA/VoxelGrid.cpp
)
target_include_directories(dmsa_core PUBLIC include)
target_include_directories(dmsa_core SYSTEM PUBLIC ${EIGEN3_INCLUDE_DIRS} ${PCL_INCLUDE_DIRS})
# Parallelism is controlled explicitly with the parameter num_threads, nested parallelism in Eigen only adds overhead.
target_compile_definitions(dmsa_core PUBLIC EIGEN_DONT_PARALLELIZE)
target_compile_options(dmsa_core PRIVATE -Wall -Wextra -Wshadow)
target_link_libraries(dmsa_core PUBLIC OpenMP::OpenMP_CXX ${PCL_LIBRARIES})

# ROS interface
add_library(dmsa_decoder src/PointCloudDecoder.cpp)
target_include_directories(dmsa_decoder SYSTEM PUBLIC ${catkin_INCLUDE_DIRS})
target_compile_options(dmsa_decoder PRIVATE -Wall -Wextra -Wshadow)
target_link_libraries(dmsa_decoder PUBLIC dmsa_core ${catkin_LIBRARIES})

add_executable(dmsa_slam_ros src/main.cpp src/dmsa_slam_ros.cpp)
target_compile_options(dmsa_slam_ros PRIVATE -Wall -Wextra)
target_link_libraries(dmsa_slam_ros PRIVATE dmsa_decoder)

install(TARGETS dmsa_core dmsa_decoder dmsa_slam_ros
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
install(DIRECTORY include/DMSA DESTINATION ${CATKIN_GLOBAL_INCLUDE_DESTINATION})
install(DIRECTORY config launch rviz DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})

if(CATKIN_ENABLE_TESTING)
  catkin_add_gtest(test_dmsa_core
    test/test_geometry.cpp
    test/test_imu.cpp
    test/test_interpolation.cpp
    test/test_loop_closure.cpp
    test/test_map.cpp
    test/test_optimization.cpp
    test/test_pipeline.cpp
    test/test_voxel_grid.cpp
  )
  target_link_libraries(test_dmsa_core dmsa_core gtest_main)

  catkin_add_gtest(test_point_cloud_decoder test/test_point_cloud_decoder.cpp)
  target_link_libraries(test_point_cloud_decoder dmsa_decoder gtest_main)
endif()
