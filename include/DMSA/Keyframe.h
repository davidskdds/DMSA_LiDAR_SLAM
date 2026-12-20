/* Copyright (C) 2024 David Skuddis - All Rights Reserved
 * You may use, distribute and modify this code under the
 * terms of the MIT license.
 *
 * You should have received a copy of the MIT license with
 * this file. If not, please write to: davidskuddis@web.de, or visit: https://opensource.org/license/mit/
 */

#pragma once

#include <optional>
#include <vector>

#include <Eigen/Core>

#include "DMSA/Geometry.h"
#include "DMSA/PointTypes.h"

namespace dmsa
{

/// Part of the map that moves rigidly with its pose.
struct Keyframe
{
    double stamp = 0.0;
    Pose pose;                    ///< IMU to world
    std::vector<MapPoint> points; ///< in the IMU frame
    float gridSize = 0.0f;        ///< voxel size of the points [m]

    /// Gravity vector in the IMU frame. Empty if there were no plausible IMU measurements.
    std::optional<Eigen::Vector3d> measuredGravity;

    /// Pose relative to the previous keyframe as it was estimated by the odometry. It is not changed by the keyframe
    /// optimisation, but replaced after a loop closure.
    Pose odometryFromPrevious;

    /// False if the tracking was lost before, hence the pose relative to the previous keyframe is unreliable.
    bool isConnected = true;
};

} // namespace dmsa
