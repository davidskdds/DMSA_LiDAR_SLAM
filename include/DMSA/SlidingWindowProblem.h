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

#include "DMSA/ContinuousTrajectory.h"
#include "DMSA/ImuPreintegration.h"
#include "DMSA/OptimizationProblem.h"
#include "DMSA/PointSetSettings.h"
#include "DMSA/PointTypes.h"
#include "DMSA/VoxelGrid.h"

namespace dmsa
{

/// Preintegrated IMU measurements between two consecutive control poses.
struct ImuFactor
{
    Eigen::Matrix3d deltaRotation = Eigen::Matrix3d::Identity();
    Eigen::Vector3d deltaVelocity = Eigen::Vector3d::Zero();
    Eigen::Vector3d deltaPosition = Eigen::Vector3d::Zero();
    double duration = 0.0;
    /// Transforms the error (rotation, velocity, position) to unit covariance.
    Matrix9d whitening = Matrix9d::Identity();
};

/// Creates a factor from preintegrated measurements. The weight scales the squared error.
ImuFactor makeImuFactor(const ImuPreintegration &preintegration, double weight);

/// Optimisation of the control poses of a continuous trajectory with the points of the latest scans, static points of
/// the map and IMU measurements.
class SlidingWindowProblem final : public OptimizationProblem
{
public:
    /// @param trajectory initial trajectory
    /// @param scans point clouds in the IMU frame, stamps must be within the trajectory
    /// @param staticPoints points of the map in the world frame
    /// @param imuFactors one factor per pair of consecutive control poses or empty
    SlidingWindowProblem(const ContinuousTrajectory &trajectory, const std::vector<const LidarScan *> &scans,
                         const std::vector<LidarPoint> &staticPoints, std::vector<ImuFactor> imuFactors,
                         const Eigen::Vector3d &gravity, double timeResolution, PointSetSettings settings);

    const std::vector<Pose> &poses() const override { return poses_; }
    void setPoses(const std::vector<Pose> &poses) override;
    int buildPointSets() override;
    double cost() const override;
    void linearize(NormalEquations &equations) const override;

    /// Control poses in the world frame.
    std::vector<Pose> worldPoses() const;

private:
    struct MovingPoint
    {
        Eigen::Vector3d local = Eigen::Vector3d::Zero(); ///< position in the IMU frame at the time of the measurement
        std::uint32_t timeIndex = 0;                     ///< index of the time step
        std::int32_t ring = 0;
        std::int32_t scanId = 0;
    };

    /// Interpolation parameters of a discrete point in time. They do not depend on the poses.
    struct TimeStep
    {
        ContinuousTrajectory::Segment segment;
        Eigen::VectorXd translationWeights;
    };

    struct PointSet
    {
        IndexRange members; ///< range in memberIndices_
        PointMoments staticMoments;
        PointSetGaussian gaussian;
    };

    using ImuError = Eigen::Matrix<double, 9, 1>;

    void appendPointSets(float voxelSize);
    PointMoments momentsOf(const PointSet &pointSet) const;
    void normalizeWeights();
    void linearizePointSets(NormalEquations &equations) const;
    void linearizeImuFactors(NormalEquations &equations) const;
    Eigen::Vector3d controlVelocity(int controlPoseId) const;
    ImuError imuError(int factorId) const;

    PointSetSettings settings_;
    Eigen::Vector3d gravity_;
    Eigen::Vector3d origin_; ///< all coordinates are relative to this point to preserve the numerical precision

    std::vector<Pose> poses_;
    std::vector<TimeStep> timeSteps_;
    std::vector<Pose> timeStepPoses_;
    Eigen::MatrixXd velocityWeights_; ///< column k contains the weights for the velocity at control pose k

    std::vector<MovingPoint> movingPoints_;
    std::vector<Eigen::Vector3d> movingPositions_;
    std::vector<Eigen::Vector3f> staticPositions_;
    std::vector<std::int32_t> staticRings_;
    std::vector<ImuFactor> imuFactors_;

    VoxelGrouper grouper_;
    std::vector<Eigen::Vector3f> allPositions_; ///< moving points followed by static points
    std::vector<std::uint32_t> memberIndices_;
    std::vector<PointSet> pointSets_;
};

} // namespace dmsa
