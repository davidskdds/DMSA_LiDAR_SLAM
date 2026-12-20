/* Copyright (C) 2024 David Skuddis - All Rights Reserved
 * You may use, distribute and modify this code under the
 * terms of the MIT license.
 *
 * You should have received a copy of the MIT license with
 * this file. If not, please write to: davidskuddis@web.de, or visit: https://opensource.org/license/mit/
 */

#pragma once

#include <cstdint>
#include <random>
#include <vector>

#include <Eigen/Core>

#include "DMSA/Keyframe.h"
#include "DMSA/PointTypes.h"
#include "DMSA/VoxelGrid.h"

namespace dmsa
{

/// Points of the map that are used as reference for the sliding window optimisation.
struct StaticPointSelection
{
    std::vector<LidarPoint> points; ///< in the world frame
    double overlap = 0.0;           ///< ratio of scan points with a close static point
    int bestKeyframeId = -1;        ///< keyframe that contributes most points
    int oldestKeyframeId = -1;      ///< smallest id of all contributing keyframes
};

/// Stores all keyframes. Only the most recent ones, the active keyframes, are used for tracking and optimisation.
class KeyframeMap
{
public:
    explicit KeyframeMap(int maxNumActive) : maxNumActive_(maxNumActive) {}

    /// Appends a keyframe and stores its current pose as odometry measurement.
    void add(Keyframe keyframe);

    bool empty() const { return keyframes_.empty(); }
    int size() const { return static_cast<int>(keyframes_.size()); }
    int firstActiveId() const { return std::max(0, size() - maxNumActive_); }
    const Keyframe &at(int keyframeId) const { return keyframes_.at(static_cast<std::size_t>(keyframeId)); }
    const Keyframe &latest() const { return keyframes_.back(); }
    const std::vector<Keyframe> &keyframes() const { return keyframes_; }

    /// Overwrites the poses of consecutive keyframes, beginning with firstId.
    void setPoses(int firstId, const std::vector<Pose> &poses);

    /// Replaces all odometry measurements by the current relative poses.
    void resetOdometry();

    /// Selects points of the active keyframes with the largest overlap. Only points that are visible from the position
    /// and close to the scan are used.
    /// @param scanPositions points of the current scans in the world frame
    /// @param radius maximum distance between a static point and the closest scan point [m]
    /// @param gridSize voxel size for the downsampling of the static points [m]
    StaticPointSelection selectStaticPoints(const Eigen::Vector3d &position,
                                            const std::vector<Eigen::Vector3f> &scanPositions, float radius,
                                            float gridSize, int maxNumKeyframes, double maxKeyframeDistance, int numThreads,
                                            std::mt19937 &randomGenerator) const;

private:
    /// Active keyframes with the most points that are visible and close to the scan. The distance of the keyframes is no
    /// suitable criterion, because it ignores occlusions and can exclude the keyframe that covers most of the scan.
    std::vector<int> mostOverlappingKeyframes(const Eigen::Vector3d &position, const ProximityGrid &scanGrid,
                                              int maxNumKeyframes, double maxDistance, int numThreads) const;

    int maxNumActive_;
    std::vector<Keyframe> keyframes_;
};

/// Ratio of points that have a neighbour in the reference within the radius.
double computeOverlap(const std::vector<Eigen::Vector3f> &points, const std::vector<LidarPoint> &reference,
                      float radius, int numThreads);

/// Estimates normals from the closest neighbours. They are oriented towards the origin of the coordinate system.
void estimateNormals(std::vector<MapPoint> &points, int numNeighbors, int numThreads);

} // namespace dmsa
