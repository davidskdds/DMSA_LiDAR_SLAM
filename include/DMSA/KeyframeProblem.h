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

#include "DMSA/Keyframe.h"
#include "DMSA/OptimizationProblem.h"
#include "DMSA/PointSetSettings.h"
#include "DMSA/VoxelGrid.h"

namespace dmsa
{

struct KeyframeProblemSettings
{
    PointSetSettings pointSets;
    Eigen::Vector3d gravity{0.0, 0.0, -9.805};

    bool useGravity = true;
    double gravityWeight = 1.0;
    double gravityDeviation = 0.3; ///< [m/s^2]

    bool useOdometry = false;
    double odometryWeight = 1.0;
    double odometryDeviation = 0.01; ///< [rad], [m]
};

/// Adjustment of consecutive keyframes. The first keyframe is fixed.
///
/// The points that a keyframe contributes to a voxel are summarised by their moments. The costs for the evaluation of
/// the error and its derivatives are therefore independent of the number of points.
class KeyframeProblem final : public OptimizationProblem
{
public:
    /// @param keyframes must outlive this object and must not be changed
    KeyframeProblem(std::vector<const Keyframe *> keyframes, KeyframeProblemSettings settings);

    const std::vector<Pose> &poses() const override { return poses_; }
    void setPoses(const std::vector<Pose> &poses) override { poses_ = poses; }
    int buildPointSets() override;
    double cost() const override;
    void linearize(NormalEquations &equations) const override;

    /// Keyframe poses in the world frame.
    std::vector<Pose> worldPoses() const;

private:
    /// Points of one keyframe in one voxel.
    struct Member
    {
        std::int32_t poseId = 0;
        PointMoments localMoments;
    };

    struct PointSet
    {
        IndexRange members; ///< range in members_
        PointSetGaussian gaussian;
    };

    struct PointSetBuffer
    {
        std::vector<Member> members;
        std::vector<PointSet> pointSets;
    };

    void appendPointSets(float voxelSize);
    /// @param pointIndices global indices in ascending order
    void tryAddPointSet(const std::vector<std::uint32_t> &pointIndices, PointSetBuffer &buffer) const;
    const MapPoint &mapPoint(std::uint32_t pointIndex) const;

    PointMoments momentsOf(const PointSet &pointSet) const;
    void linearizePointSet(const PointSet &pointSet, NormalEquations &equations) const;
    void linearizeGravity(NormalEquations &equations) const;
    void linearizeOdometry(NormalEquations &equations) const;
    Eigen::Vector3d gravityError(std::size_t poseId) const;
    Eigen::Matrix<double, 6, 1> odometryError(std::size_t poseId) const;

    std::vector<const Keyframe *> keyframes_;
    KeyframeProblemSettings settings_;
    Eigen::Vector3d origin_;
    std::vector<Pose> poses_; ///< relative to the origin

    std::vector<std::uint32_t> firstPointIndex_; ///< per keyframe, followed by the total number of points
    std::vector<std::int32_t> keyframeOfPoint_;
    std::vector<Eigen::Vector3f> positions_;

    VoxelGrouper grouper_;
    std::vector<Member> members_;
    std::vector<PointSet> pointSets_;
};

/// Splits points on the two sides of a thin object, such as a wall, which have opposite normals.
/// @return true and one flag per point (true: second side) if there are opposite normals
bool splitByNormals(const std::vector<Eigen::Vector3f> &normals, std::vector<char> &isSecondSide);

} // namespace dmsa
