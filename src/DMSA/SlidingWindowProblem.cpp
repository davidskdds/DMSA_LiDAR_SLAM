/* Copyright (C) 2024 David Skuddis - All Rights Reserved
 * You may use, distribute and modify this code under the
 * terms of the MIT license.
 *
 * You should have received a copy of the MIT license with
 * this file. If not, please write to: davidskuddis@web.de, or visit: https://opensource.org/license/mit/
 */

#include "DMSA/SlidingWindowProblem.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>

#include <Eigen/Cholesky>

#include "DMSA/Parallel.h"

namespace dmsa
{

ImuFactor makeImuFactor(const ImuPreintegration &preintegration, double weight)
{
    ImuFactor factor;
    factor.deltaRotation = preintegration.deltaRotation();
    factor.deltaVelocity = preintegration.deltaVelocity();
    factor.deltaPosition = preintegration.deltaPosition();
    factor.duration = preintegration.duration();

    const Eigen::LLT<Matrix9d> decomposition(preintegration.covariance());
    if (decomposition.info() != Eigen::Success)
        throw std::invalid_argument("makeImuFactor: covariance is not positive definite");
    factor.whitening = std::sqrt(weight) * Matrix9d(decomposition.matrixL().solve(Matrix9d::Identity()));
    return factor;
}

SlidingWindowProblem::SlidingWindowProblem(const ContinuousTrajectory &trajectory,
                                           const std::vector<const LidarScan *> &scans,
                                           const std::vector<LidarPoint> &staticPoints,
                                           std::vector<ImuFactor> imuFactors, const Eigen::Vector3d &gravity,
                                           double timeResolution, PointSetSettings settings)
    : settings_(std::move(settings)), gravity_(gravity), origin_(trajectory.controlPoses().front().translation),
      imuFactors_(std::move(imuFactors))
{
    const int numControlPoses = trajectory.numControlPoses();
    if (!imuFactors_.empty() && static_cast<int>(imuFactors_.size()) != numControlPoses - 1)
        throw std::invalid_argument("SlidingWindowProblem: one IMU factor per control interval is required");

    const int numTimeSteps = static_cast<int>(std::ceil(trajectory.duration() / timeResolution)) + 1;
    const double timeStep = trajectory.duration() / (numTimeSteps - 1);
    timeSteps_.resize(numTimeSteps);
    for (int i = 0; i < numTimeSteps; ++i)
    {
        timeSteps_[i].segment = trajectory.segmentAt(trajectory.startStamp() + i * timeStep);
        timeSteps_[i].translationWeights = trajectory.translationInterpolation().valueWeights(i * timeStep);
    }

    velocityWeights_.resize(numControlPoses, numControlPoses);
    for (int k = 0; k < numControlPoses; ++k)
        velocityWeights_.col(k) = trajectory.translationInterpolation().derivativeWeights(
            trajectory.translationInterpolation().nodes()(k));

    for (std::size_t scanId = 0; scanId < scans.size(); ++scanId)
    {
        for (const LidarPoint &point : scans[scanId]->points)
        {
            const double step = std::round((point.stamp - trajectory.startStamp()) / timeStep);
            MovingPoint movingPoint;
            movingPoint.local = point.position.cast<double>();
            movingPoint.timeIndex = static_cast<std::uint32_t>(std::clamp(step, 0.0, double(numTimeSteps - 1)));
            movingPoint.ring = point.ring;
            movingPoint.scanId = static_cast<std::int32_t>(scanId);
            movingPoints_.push_back(movingPoint);
        }
    }

    staticPositions_.reserve(staticPoints.size());
    staticRings_.reserve(staticPoints.size());
    for (const LidarPoint &point : staticPoints)
    {
        staticPositions_.push_back((point.position.cast<double>() - origin_).cast<float>());
        staticRings_.push_back(point.ring);
    }

    std::vector<Pose> centeredPoses = trajectory.controlPoses();
    for (Pose &pose : centeredPoses)
        pose.translation -= origin_;
    setPoses(centeredPoses);
}

std::vector<Pose> SlidingWindowProblem::worldPoses() const
{
    std::vector<Pose> result = poses_;
    for (Pose &pose : result)
        pose.translation += origin_;
    return result;
}

void SlidingWindowProblem::setPoses(const std::vector<Pose> &poses)
{
    poses_ = poses;

    const int numSegments = static_cast<int>(poses_.size()) - 1;
    std::vector<Eigen::Vector3d> segmentRotations(numSegments);
    for (int i = 0; i < numSegments; ++i)
        segmentRotations[i] = logSo3(poses_[i].rotation.transpose() * poses_[i + 1].rotation);

    timeStepPoses_.resize(timeSteps_.size());
    for (std::size_t i = 0; i < timeSteps_.size(); ++i)
    {
        const TimeStep &step = timeSteps_[i];
        timeStepPoses_[i].rotation =
            poses_[step.segment.index].rotation * expSo3(step.segment.ratio * segmentRotations[step.segment.index]);

        Eigen::Vector3d translation = Eigen::Vector3d::Zero();
        for (std::size_t k = 0; k < poses_.size(); ++k)
            translation += step.translationWeights(static_cast<Eigen::Index>(k)) * poses_[k].translation;
        timeStepPoses_[i].translation = translation;
    }

    movingPositions_.resize(movingPoints_.size());
    parallelFor(movingPoints_.size(), settings_.numThreads, [this](std::size_t i) {
        movingPositions_[i] = timeStepPoses_[movingPoints_[i].timeIndex] * movingPoints_[i].local;
    });
}

int SlidingWindowProblem::buildPointSets()
{
    pointSets_.clear();
    memberIndices_.clear();

    allPositions_.resize(movingPositions_.size());
    for (std::size_t i = 0; i < movingPositions_.size(); ++i)
        allPositions_[i] = movingPositions_[i].cast<float>();
    allPositions_.insert(allPositions_.end(), staticPositions_.begin(), staticPositions_.end());

    for (const float voxelSize : settings_.voxelSizes)
        appendPointSets(voxelSize);

    parallelFor(pointSets_.size(), settings_.numThreads, [this](std::size_t i) {
        pointSets_[i].gaussian = makeGaussian(momentsOf(pointSets_[i]), settings_.gaussian);
    });
    normalizeWeights();
    return static_cast<int>(pointSets_.size());
}

void SlidingWindowProblem::appendPointSets(float voxelSize)
{
    grouper_.group(allPositions_, voxelSize);
    const std::size_t numMoving = movingPoints_.size();

    for (std::size_t voxelId = 0; voxelId < grouper_.numVoxels(); ++voxelId)
    {
        const IndexRange range = grouper_.voxel(voxelId);
        if (range.size() < static_cast<std::size_t>(settings_.minPointsPerSet))
            continue;

        // Points of a single ring form a line, which does not describe the surface.
        // Static points alone or points of a single scan contain no information about the trajectory.
        bool hasDifferentRings = false;
        bool hasDifferentScans = false;
        std::int32_t firstRing = -1;
        std::int32_t firstScan = -1;
        std::size_t numMovingInSet = 0;
        for (std::size_t i = range.begin; i < range.end; ++i)
        {
            const std::uint32_t pointId = grouper_.pointIndices()[i];
            const bool isMoving = pointId < numMoving;
            const std::int32_t ring = isMoving ? movingPoints_[pointId].ring : staticRings_[pointId - numMoving];
            if (i == range.begin)
                firstRing = ring;
            hasDifferentRings |= ring != firstRing;
            if (isMoving)
            {
                if (numMovingInSet == 0)
                    firstScan = movingPoints_[pointId].scanId;
                hasDifferentScans |= movingPoints_[pointId].scanId != firstScan;
                ++numMovingInSet;
            }
        }
        const bool hasStaticPoints = numMovingInSet < range.size();
        if (!hasDifferentRings || numMovingInSet == 0 || !(hasStaticPoints || hasDifferentScans))
            continue;

        PointSet pointSet;
        pointSet.members.begin = memberIndices_.size();
        for (std::size_t i = range.begin; i < range.end; ++i)
        {
            const std::uint32_t pointId = grouper_.pointIndices()[i];
            if (pointId < numMoving)
                memberIndices_.push_back(pointId);
            else
                pointSet.staticMoments.add(staticPositions_[pointId - numMoving].cast<double>());
        }
        pointSet.members.end = memberIndices_.size();
        pointSets_.push_back(pointSet);
    }
}

void SlidingWindowProblem::normalizeWeights()
{
    double sum = 0.0;
    for (const PointSet &pointSet : pointSets_)
        sum += pointSet.gaussian.weight;
    for (PointSet &pointSet : pointSets_)
        pointSet.gaussian.weight *= static_cast<double>(pointSets_.size()) / sum;
}

PointMoments SlidingWindowProblem::momentsOf(const PointSet &pointSet) const
{
    PointMoments moments = pointSet.staticMoments;
    for (std::size_t i = pointSet.members.begin; i < pointSet.members.end; ++i)
        moments.add(movingPositions_[memberIndices_[i]]);
    return moments;
}

double SlidingWindowProblem::cost() const
{
    std::array<double, kNumWorkPackages> packageCosts{};
    parallelForPackages(pointSets_.size(), settings_.numThreads,
                        [&](std::size_t packageId, std::size_t begin, std::size_t end) {
                            double sum = 0.0;
                            for (std::size_t i = begin; i < end; ++i)
                                sum += pointSets_[i].gaussian.cost(momentsOf(pointSets_[i]));
                            packageCosts[packageId] = sum;
                        });

    double result = 0.0;
    for (const double packageCost : packageCosts)
        result += packageCost;
    for (std::size_t i = 0; i < imuFactors_.size(); ++i)
        result += (imuFactors_[i].whitening * imuError(static_cast<int>(i))).squaredNorm();
    return result;
}

void SlidingWindowProblem::linearize(NormalEquations &equations) const
{
    linearizePointSets(equations);
    linearizeImuFactors(equations);
}

void SlidingWindowProblem::linearizePointSets(NormalEquations &equations) const
{
    // Rotation of a time step: omega(t) = (I - A) * omega_first + A * omega_second.
    std::vector<Eigen::Matrix3d> secondPoseInfluence(timeSteps_.size());
    for (std::size_t i = 0; i < timeSteps_.size(); ++i)
    {
        const auto &segment = timeSteps_[i].segment;
        const Eigen::Matrix3d &secondRotation = poses_[segment.index + 1].rotation;
        const Eigen::Vector3d rotation = logSo3(poses_[segment.index].rotation.transpose() * secondRotation);
        secondPoseInfluence[i] = segment.ratio * timeStepPoses_[i].rotation *
                                 rightJacobianSo3(segment.ratio * rotation) * rightJacobianInverseSo3(rotation) *
                                 secondRotation.transpose();
    }

    const Eigen::Index numParameters = equations.gradient.size();
    const int numPoses = static_cast<int>(poses_.size());
    std::vector<NormalEquations> packages(kNumWorkPackages);

    // The Jacobian of a point consists of weight_i * I for the translation of control pose i and of the dense rotation
    // blocks of the two neighbouring control poses. This structure is exploited, because the accumulation of the
    // Hessian dominates the computation time.
    parallelForPackages(pointSets_.size(), settings_.numThreads, [&](std::size_t packageId, std::size_t begin,
                                                                    std::size_t end) {
        NormalEquations &package = packages[packageId];
        package.reset(numPoses);
        Eigen::Matrix<double, Eigen::Dynamic, 3> jacobianSum(numParameters, 3); // transposed
        Eigen::MatrixXd weightProducts(numPoses, numPoses);

        for (std::size_t setId = begin; setId < end; ++setId)
        {
            const PointSet &pointSet = pointSets_[setId];
            const PointMoments moments = momentsOf(pointSet);
            const Eigen::Vector3d mean = moments.sum / moments.count;
            const Eigen::Matrix3d information = pointSet.gaussian.weight * pointSet.gaussian.information;
            jacobianSum.setZero();
            weightProducts.setZero();

            for (std::size_t i = pointSet.members.begin; i < pointSet.members.end; ++i)
            {
                const std::uint32_t pointId = memberIndices_[i];
                const std::uint32_t timeIndex = movingPoints_[pointId].timeIndex;
                const TimeStep &step = timeSteps_[timeIndex];
                const Eigen::Vector3d leverArm = movingPositions_[pointId] - timeStepPoses_[timeIndex].translation;
                const Eigen::Vector3d weightedError = information * (movingPositions_[pointId] - mean);
                weightProducts.noalias() += step.translationWeights * step.translationWeights.transpose();

                // d(point) / d(omega) = -[lever arm]x, transposed: [lever arm]x
                const Eigen::Matrix3d rotationPart = skew(leverArm);
                const Eigen::Matrix3d secondPart = secondPoseInfluence[timeIndex].transpose() * rotationPart;
                const std::array<Eigen::Matrix3d, 2> rotationJacobians = {rotationPart - secondPart, secondPart};

                for (int poseId = 1; poseId < numPoses; ++poseId)
                {
                    const Eigen::Index index = NormalEquations::parameterIndex(poseId) + 3;
                    const double weight = step.translationWeights(poseId);
                    package.gradient.segment<3>(index) += weight * weightedError;
                    jacobianSum.middleRows<3>(index).diagonal().array() += weight;
                }

                for (int side = 0; side < 2; ++side)
                {
                    const int rotationPoseId = step.segment.index + side;
                    if (rotationPoseId == 0)
                        continue;
                    const Eigen::Index row = NormalEquations::parameterIndex(rotationPoseId);
                    const Eigen::Matrix3d weightedJacobian = rotationJacobians[side] * information;
                    package.gradient.segment<3>(row).noalias() += rotationJacobians[side] * weightedError;
                    jacobianSum.middleRows<3>(row) += rotationJacobians[side];

                    package.hessian.block<3, 3>(row, row).noalias() +=
                        weightedJacobian * rotationJacobians[side].transpose();
                    if (side == 1 && rotationPoseId > 1)
                        package.hessian.block<3, 3>(row, row - 6).noalias() +=
                            weightedJacobian * rotationJacobians[0].transpose();

                    for (int poseId = 1; poseId < numPoses; ++poseId)
                    {
                        const Eigen::Index column = NormalEquations::parameterIndex(poseId) + 3;
                        const double weight = step.translationWeights(poseId);
                        if (row > column)
                            package.hessian.block<3, 3>(row, column) += weight * weightedJacobian;
                        else
                            package.hessian.block<3, 3>(column, row) += weight * weightedJacobian.transpose();
                    }
                }
            }

            for (int row = 1; row < numPoses; ++row)
                for (int column = 1; column <= row; ++column)
                    package.hessian.block<3, 3>(NormalEquations::parameterIndex(row) + 3,
                                                NormalEquations::parameterIndex(column) + 3) +=
                        weightProducts(row, column) * information;

            // The Jacobian of the mean is subtracted from the Jacobian of each point.
            package.hessian.triangularView<Eigen::Lower>() -=
                (jacobianSum * (information / moments.count)).eval().lazyProduct(jacobianSum.transpose());
        }
    });

    for (const NormalEquations &package : packages)
    {
        if (package.gradient.size() == 0)
            continue;
        equations.hessian += package.hessian;
        equations.gradient += package.gradient;
    }
}

Eigen::Vector3d SlidingWindowProblem::controlVelocity(int controlPoseId) const
{
    Eigen::Vector3d velocity = Eigen::Vector3d::Zero();
    for (std::size_t i = 0; i < poses_.size(); ++i)
        velocity += velocityWeights_(static_cast<Eigen::Index>(i), controlPoseId) * poses_[i].translation;
    return velocity;
}

SlidingWindowProblem::ImuError SlidingWindowProblem::imuError(int factorId) const
{
    const ImuFactor &factor = imuFactors_[factorId];
    const Pose &first = poses_[factorId];
    const Pose &second = poses_[factorId + 1];
    const Eigen::Vector3d firstVelocity = controlVelocity(factorId);
    const Eigen::Matrix3d worldToFirst = first.rotation.transpose();

    ImuError error;
    error.segment<3>(0) = logSo3(factor.deltaRotation.transpose() * worldToFirst * second.rotation);
    error.segment<3>(3) =
        worldToFirst * (controlVelocity(factorId + 1) - firstVelocity - factor.duration * gravity_) -
        factor.deltaVelocity;
    error.segment<3>(6) = worldToFirst * (second.translation - first.translation - factor.duration * firstVelocity -
                                          0.5 * factor.duration * factor.duration * gravity_) -
                          factor.deltaPosition;
    return error;
}

void SlidingWindowProblem::linearizeImuFactors(NormalEquations &equations) const
{
    const Eigen::Index numParameters = equations.gradient.size();
    Eigen::Matrix<double, 9, Eigen::Dynamic> jacobian(9, numParameters + 6);

    for (int factorId = 0; factorId < static_cast<int>(imuFactors_.size()); ++factorId)
    {
        const ImuFactor &factor = imuFactors_[factorId];
        const Pose &first = poses_[factorId];
        const Pose &second = poses_[factorId + 1];
        const Eigen::Matrix3d worldToFirst = first.rotation.transpose();
        const ImuError error = imuError(factorId);

        // The first six columns belong to the fixed first pose and are discarded afterwards.
        jacobian.setZero();
        const Eigen::Index firstColumn = 6 * factorId;
        const Eigen::Index secondColumn = firstColumn + 6;

        const Eigen::Matrix3d rotationJacobian =
            rightJacobianInverseSo3(error.segment<3>(0)) * second.rotation.transpose();
        jacobian.block<3, 3>(0, firstColumn) = -rotationJacobian;
        jacobian.block<3, 3>(0, secondColumn) = rotationJacobian;

        // d(R^T * x) / d(omega) = R^T * [x]x, where x is the prediction in the world frame
        jacobian.block<3, 3>(3, firstColumn) =
            worldToFirst * skew(first.rotation * (error.segment<3>(3) + factor.deltaVelocity));
        jacobian.block<3, 3>(6, firstColumn) =
            worldToFirst * skew(first.rotation * (error.segment<3>(6) + factor.deltaPosition));

        for (int poseId = 0; poseId < static_cast<int>(poses_.size()); ++poseId)
        {
            const double firstWeight = velocityWeights_(poseId, factorId);
            const double secondWeight = velocityWeights_(poseId, factorId + 1);
            jacobian.block<3, 3>(3, 6 * poseId + 3) = (secondWeight - firstWeight) * worldToFirst;
            double positionWeight = -factor.duration * firstWeight;
            if (poseId == factorId)
                positionWeight -= 1.0;
            if (poseId == factorId + 1)
                positionWeight += 1.0;
            jacobian.block<3, 3>(6, 6 * poseId + 3) = positionWeight * worldToFirst;
        }

        const Eigen::Matrix<double, 9, Eigen::Dynamic> whitened =
            factor.whitening * jacobian.rightCols(numParameters);
        equations.hessian.selfadjointView<Eigen::Lower>().rankUpdate(whitened.transpose());
        equations.gradient.noalias() += whitened.transpose() * (factor.whitening * error);
    }
}

} // namespace dmsa
