/* Copyright (C) 2024 David Skuddis - All Rights Reserved
 * You may use, distribute and modify this code under the
 * terms of the MIT license.
 *
 * You should have received a copy of the MIT license with
 * this file. If not, please write to: davidskuddis@web.de, or visit: https://opensource.org/license/mit/
 */

#pragma once

#include <cstdint>
#include <vector>

#include <Eigen/Core>

namespace dmsa
{

/// Single LiDAR measurement.
struct LidarPoint
{
    Eigen::Vector3f position = Eigen::Vector3f::Zero();
    int ring = 0;       ///< id of the laser beam
    double stamp = 0.0; ///< absolute measurement time [s]
};

/// All points of one sensor revolution or of one measurement interval.
struct LidarScan
{
    std::vector<LidarPoint> points;
    float gridSize = 0.0f; ///< voxel size that was used for downsampling [m], 0 for raw scans
};

/// Map point with surface normal that is oriented towards the sensor.
struct MapPoint
{
    Eigen::Vector3f position = Eigen::Vector3f::Zero();
    Eigen::Vector3f normal = Eigen::Vector3f::Zero(); ///< zero if the normal could not be estimated
    int ring = 0;
};

} // namespace dmsa
