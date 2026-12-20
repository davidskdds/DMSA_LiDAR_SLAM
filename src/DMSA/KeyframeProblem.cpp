/* Copyright (C) 2024 David Skuddis - All Rights Reserved
 * You may use, distribute and modify this code under the
 * terms of the MIT license.
 *
 * You should have received a copy of the MIT license with
 * this file. If not, please write to: davidskuddis@web.de, or visit: https://opensource.org/license/mit/
 */

#include "DMSA/KeyframeProblem.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>

#include "DMSA/Parallel.h"

namespace dmsa
{

namespace
{

/// Sum over all points of [p]x * information * [p]x^T, where secondMoment is the sum of p * p^T.
Eigen::Matrix3d rotationalHessian(const Eigen::Matrix3d &secondMoment, const Eigen::Matrix3d &information)
{
    static const std::array<Eigen::Matrix3d, 3> kGenerators = {
        skew(Eigen::Vector3d::UnitX()), skew(Eigen::Vector3d::UnitY()), skew(Eigen::Vector3d::UnitZ())};

    Eigen::Matrix3d result = Eigen::Matrix3d::Zero();
    for (int i = 0; i < 3; ++i)
    {
        const Eigen::Matrix3d left = kGenerators[i] * information;
        for (int j = 0; j < 3; ++j)
            result.noalias() -= secondMoment(i, j) * left * kGenerators[j]; // generators are antisymmetric
    }
    return result;
}

/// Sum over all points of p x g, where outerSum is the sum of p * g^T.
Eigen::Vector3d crossSum(const Eigen::Matrix3d &outerSum)
{
    return {outerSum(1, 2) - outerSum(2, 1), outerSum(2, 0) - outerSum(0, 2), outerSum(0, 1) - outerSum(1, 0)};
}

} // namespace

bool splitByNormals(const std::vector<Eigen::Vector3f> &normals, std::vector<char> &isSecondSide)
{
    // Opposite unit normals a and b fulfil |a + b| < 0.5, which is equivalent to a.dot(b) < -0.875.
    constexpr float kMaxOppositeDot = -0.875f;
    constexpr std::size_t kNumSeeds = 8;

    const auto mostOppositeTo = [&normals](std::size_t reference, float &minimumDot) {
        std::size_t result = reference;
        minimumDot = 1.0f;
        for (std::size_t i = 0; i < normals.size(); ++i)
        {
            const float dot = normals[reference].dot(normals[i]);
            if (dot < minimumDot)
            {
                minimumDot = dot;
                result = i;
            }
        }
        return result;
    };

    // The exact search for the most opposite pair has quadratic complexity. Starting at a few evenly distributed
    // points and alternating between both sides finds an equivalent pair in linear time.
    float bestDot = 1.0f;
    std::size_t first = 0;
    std::size_t second = 0;
    const std::size_t seedStep = std::max<std::size_t>(1, normals.size() / kNumSeeds);
    for (std::size_t seed = 0; seed < normals.size(); seed += seedStep)
    {
        float dot = 1.0f;
        const std::size_t opposite = mostOppositeTo(seed, dot);
        const std::size_t candidate = mostOppositeTo(opposite, dot);
        if (dot < bestDot)
        {
            bestDot = dot;
            first = opposite;
            second = candidate;
        }
    }
    if (bestDot >= kMaxOppositeDot)
        return false;

    isSecondSide.resize(normals.size());
    for (std::size_t i = 0; i < normals.size(); ++i)
        isSecondSide[i] = normals[first].dot(normals[i]) <= normals[second].dot(normals[i]) ? 1 : 0;
    return true;
}

KeyframeProblem::KeyframeProblem(std::vector<const Keyframe *> keyframes, KeyframeProblemSettings settings)
    : keyframes_(std::move(keyframes)), settings_(std::move(settings))
{
    if (keyframes_.empty())
        throw std::invalid_argument("KeyframeProblem: at least one keyframe is required");

    origin_ = keyframes_.front()->pose.translation;
    std::uint32_t numPoints = 0;
    for (std::size_t i = 0; i < keyframes_.size(); ++i)
    {
        Pose pose = keyframes_[i]->pose;
        pose.translation -= origin_;
        poses_.push_back(pose);

        firstPointIndex_.push_back(numPoints);
        numPoints += static_cast<std::uint32_t>(keyframes_[i]->points.size());
        keyframeOfPoint_.insert(keyframeOfPoint_.end(), keyframes_[i]->points.size(), static_cast<std::int32_t>(i));
    }
    firstPointIndex_.push_back(numPoints);
    positions_.resize(numPoints);
}

std::vector<Pose> KeyframeProblem::worldPoses() const
{
    std::vector<Pose> result = poses_;
    for (Pose &pose : result)
        pose.translation += origin_;
    return result;
}

const MapPoint &KeyframeProblem::mapPoint(std::uint32_t pointIndex) const
{
    const std::int32_t keyframeId = keyframeOfPoint_[pointIndex];
    return keyframes_[keyframeId]->points[pointIndex - firstPointIndex_[keyframeId]];
}

int KeyframeProblem::buildPointSets()
{
    members_.clear();
    pointSets_.clear();

    parallelFor(keyframes_.size(), settings_.pointSets.numThreads, [this](std::size_t keyframeId) {
        const std::vector<MapPoint> &points = keyframes_[keyframeId]->points;
        for (std::size_t i = 0; i < points.size(); ++i)
            positions_[firstPointIndex_[keyframeId] + i] =
                (poses_[keyframeId] * points[i].position.cast<double>()).cast<float>();
    });

    for (const float voxelSize : settings_.pointSets.voxelSizes)
        appendPointSets(voxelSize);

    double weightSum = 0.0;
    for (const PointSet &pointSet : pointSets_)
        weightSum += pointSet.gaussian.weight;
    for (PointSet &pointSet : pointSets_)
        pointSet.gaussian.weight *= static_cast<double>(pointSets_.size()) / weightSum;

    return static_cast<int>(pointSets_.size());
}

void KeyframeProblem::appendPointSets(float voxelSize)
{
    grouper_.group(positions_, voxelSize);

    std::vector<PointSetBuffer> buffers(kNumWorkPackages);
    parallelForPackages(grouper_.numVoxels(), settings_.pointSets.numThreads, [&](std::size_t packageId,
                                                                                 std::size_t begin, std::size_t end) {
        PointSetBuffer &buffer = buffers[packageId];
        std::vector<std::uint32_t> firstSide, secondSide;
        std::vector<Eigen::Vector3f> normals;
        std::vector<char> isSecondSide;

        for (std::size_t voxelId = begin; voxelId < end; ++voxelId)
        {
            const IndexRange range = grouper_.voxel(voxelId);
            const std::uint32_t *indices = grouper_.pointIndices().data();
            // Indices are ascending, hence the voxel contains a single keyframe if both ends are equal.
            if (range.size() < static_cast<std::size_t>(settings_.pointSets.minPointsPerSet) ||
                keyframeOfPoint_[indices[range.begin]] == keyframeOfPoint_[indices[range.end - 1]])
                continue;

            normals.clear();
            for (std::size_t i = range.begin; i < range.end; ++i)
                normals.push_back(poses_[keyframeOfPoint_[indices[i]]].rotation.cast<float>() *
                                  mapPoint(indices[i]).normal);

            firstSide.clear();
            secondSide.clear();
            const bool isSplit = splitByNormals(normals, isSecondSide);
            for (std::size_t i = 0; i < range.size(); ++i)
                (isSplit && isSecondSide[i] ? secondSide : firstSide).push_back(indices[range.begin + i]);

            tryAddPointSet(firstSide, buffer);
            tryAddPointSet(secondSide, buffer);
        }
    });

    for (const PointSetBuffer &buffer : buffers)
    {
        const std::size_t offset = members_.size();
        members_.insert(members_.end(), buffer.members.begin(), buffer.members.end());
        for (PointSet pointSet : buffer.pointSets)
        {
            pointSet.members.begin += offset;
            pointSet.members.end += offset;
            pointSets_.push_back(pointSet);
        }
    }
}

void KeyframeProblem::tryAddPointSet(const std::vector<std::uint32_t> &pointIndices, PointSetBuffer &buffer) const
{
    if (pointIndices.size() < static_cast<std::size_t>(settings_.pointSets.minPointsPerSet) ||
        keyframeOfPoint_[pointIndices.front()] == keyframeOfPoint_[pointIndices.back()])
        return;

    // Points of a single ring form a line, which does not describe the surface.
    const int firstRing = mapPoint(pointIndices.front()).ring;
    if (std::all_of(pointIndices.begin(), pointIndices.end(),
                    [&](std::uint32_t index) { return mapPoint(index).ring == firstRing; }))
        return;

    PointSet pointSet;
    pointSet.members.begin = buffer.members.size();
    std::int32_t currentKeyframe = -1;
    for (const std::uint32_t index : pointIndices)
    {
        if (keyframeOfPoint_[index] != currentKeyframe)
        {
            currentKeyframe = keyframeOfPoint_[index];
            buffer.members.push_back({currentKeyframe, PointMoments()});
        }
        buffer.members.back().localMoments.add(mapPoint(index).position.cast<double>());
    }
    pointSet.members.end = buffer.members.size();

    PointMoments moments;
    for (std::size_t i = pointSet.members.begin; i < pointSet.members.end; ++i)
    {
        const Pose &pose = poses_[buffer.members[i].poseId];
        moments.add(buffer.members[i].localMoments.transformed(pose.rotation, pose.translation));
    }
    pointSet.gaussian = makeGaussian(moments, settings_.pointSets.gaussian);
    buffer.pointSets.push_back(pointSet);
}

PointMoments KeyframeProblem::momentsOf(const PointSet &pointSet) const
{
    PointMoments moments;
    for (std::size_t i = pointSet.members.begin; i < pointSet.members.end; ++i)
    {
        const Pose &pose = poses_[members_[i].poseId];
        moments.add(members_[i].localMoments.transformed(pose.rotation, pose.translation));
    }
    return moments;
}

Eigen::Vector3d KeyframeProblem::gravityError(std::size_t poseId) const
{
    const auto &measuredGravity = keyframes_[poseId]->measuredGravity;
    if (!measuredGravity)
        return Eigen::Vector3d::Zero();
    return poses_[poseId].rotation * *measuredGravity - settings_.gravity;
}

Eigen::Matrix<double, 6, 1> KeyframeProblem::odometryError(std::size_t poseId) const
{
    const Pose &measurement = keyframes_[poseId]->odometryFromPrevious;
    const Pose relative = poses_[poseId - 1].inverse() * poses_[poseId];
    Eigen::Matrix<double, 6, 1> error;
    error.head<3>() = logSo3(measurement.rotation.transpose() * relative.rotation);
    error.tail<3>() = relative.translation - measurement.translation;
    return error;
}

double KeyframeProblem::cost() const
{
    std::array<double, kNumWorkPackages> packageCosts{};
    parallelForPackages(pointSets_.size(), settings_.pointSets.numThreads,
                        [&](std::size_t packageId, std::size_t begin, std::size_t end) {
                            double sum = 0.0;
                            for (std::size_t i = begin; i < end; ++i)
                                sum += pointSets_[i].gaussian.cost(momentsOf(pointSets_[i]));
                            packageCosts[packageId] = sum;
                        });

    double result = 0.0;
    for (const double packageCost : packageCosts)
        result += packageCost;

    const double gravityFactor = settings_.gravityWeight / (settings_.gravityDeviation * settings_.gravityDeviation);
    const double odometryFactor =
        settings_.odometryWeight / (settings_.odometryDeviation * settings_.odometryDeviation);
    for (std::size_t i = 1; i < poses_.size(); ++i)
    {
        if (settings_.useGravity)
            result += gravityFactor * gravityError(i).squaredNorm();
        if (settings_.useOdometry && keyframes_[i]->isConnected)
            result += odometryFactor * odometryError(i).squaredNorm();
    }
    return result;
}

void KeyframeProblem::linearize(NormalEquations &equations) const
{
    // Each set only affects the few keyframes that observe it. This is cheap enough for sequential accumulation.
    for (const PointSet &pointSet : pointSets_)
        linearizePointSet(pointSet, equations);
    if (settings_.useGravity)
        linearizeGravity(equations);
    if (settings_.useOdometry)
        linearizeOdometry(equations);
}

void KeyframeProblem::linearizePointSet(const PointSet &pointSet, NormalEquations &equations) const
{
    using JacobianSum = Eigen::Matrix<double, 3, 6>;

    const PointMoments total = momentsOf(pointSet);
    const Eigen::Vector3d mean = total.sum / total.count;
    const Eigen::Matrix3d information = pointSet.gaussian.weight * pointSet.gaussian.information;

    // The Jacobian of a point with respect to the pose is [-[p - t]x, I]. All sums only need the moments of p - t.
    thread_local std::vector<std::pair<Eigen::Index, JacobianSum>> jacobianSums;
    jacobianSums.clear();

    for (std::size_t i = pointSet.members.begin; i < pointSet.members.end; ++i)
    {
        const Eigen::Index index = NormalEquations::parameterIndex(members_[i].poseId);
        if (index < 0)
            continue;

        const Pose &pose = poses_[members_[i].poseId];
        const PointMoments rotated = members_[i].localMoments.transformed(pose.rotation, Eigen::Vector3d::Zero());
        const Eigen::Vector3d relativeMean = mean - pose.translation;
        const Eigen::Matrix3d leverSum = skew(rotated.sum);

        // sum of q * (information * (q - relativeMean))^T with q = p - t
        const Eigen::Matrix3d torque = (rotated.outerSum - rotated.sum * relativeMean.transpose()) * information;
        equations.gradient.segment<3>(index) += crossSum(torque);
        equations.gradient.segment<3>(index + 3) += information * (rotated.sum - rotated.count * relativeMean);

        equations.hessian.block<3, 3>(index, index) += rotationalHessian(rotated.outerSum, information);
        equations.hessian.block<3, 3>(index + 3, index) += information * leverSum.transpose();
        equations.hessian.block<3, 3>(index + 3, index + 3) += rotated.count * information;

        JacobianSum jacobianSum;
        jacobianSum.leftCols<3>() = -leverSum;
        jacobianSum.rightCols<3>() = rotated.count * Eigen::Matrix3d::Identity();
        jacobianSums.emplace_back(index, jacobianSum);
    }

    // The mean of the set depends on all involved poses and couples them. Members are ordered by pose.
    for (std::size_t row = 0; row < jacobianSums.size(); ++row)
    {
        const Eigen::Matrix<double, 6, 3> left = jacobianSums[row].second.transpose() * information / total.count;
        for (std::size_t column = 0; column <= row; ++column)
            equations.hessian.block<6, 6>(jacobianSums[row].first, jacobianSums[column].first).noalias() -=
                left * jacobianSums[column].second;
    }
}

void KeyframeProblem::linearizeGravity(NormalEquations &equations) const
{
    const double factor = settings_.gravityWeight / (settings_.gravityDeviation * settings_.gravityDeviation);
    for (std::size_t i = 1; i < poses_.size(); ++i)
    {
        if (!keyframes_[i]->measuredGravity)
            continue;
        const Eigen::Index index = NormalEquations::parameterIndex(static_cast<int>(i));
        const Eigen::Matrix3d jacobian = -skew(poses_[i].rotation * *keyframes_[i]->measuredGravity);
        equations.hessian.block<3, 3>(index, index) += factor * jacobian.transpose() * jacobian;
        equations.gradient.segment<3>(index) += factor * jacobian.transpose() * gravityError(i);
    }
}

void KeyframeProblem::linearizeOdometry(NormalEquations &equations) const
{
    using Matrix6d = Eigen::Matrix<double, 6, 6>;

    const double factor = settings_.odometryWeight / (settings_.odometryDeviation * settings_.odometryDeviation);
    for (std::size_t i = 1; i < poses_.size(); ++i)
    {
        if (!keyframes_[i]->isConnected)
            continue; // the relative pose is unreliable
        const Pose &previous = poses_[i - 1];
        const Pose &current = poses_[i];
        const Eigen::Matrix<double, 6, 1> error = odometryError(i);
        const Eigen::Matrix3d worldToPrevious = previous.rotation.transpose();

        Matrix6d currentJacobian = Matrix6d::Zero();
        currentJacobian.block<3, 3>(0, 0) = rightJacobianInverseSo3(error.head<3>()) * current.rotation.transpose();
        currentJacobian.block<3, 3>(3, 3) = worldToPrevious;

        Matrix6d previousJacobian = -currentJacobian;
        previousJacobian.block<3, 3>(3, 0) = worldToPrevious * skew(current.translation - previous.translation);

        const Eigen::Index index = NormalEquations::parameterIndex(static_cast<int>(i));
        equations.hessian.block<6, 6>(index, index) += factor * currentJacobian.transpose() * currentJacobian;
        equations.gradient.segment<6>(index) += factor * currentJacobian.transpose() * error;
        if (i > 1)
        {
            equations.hessian.block<6, 6>(index - 6, index - 6) +=
                factor * previousJacobian.transpose() * previousJacobian;
            equations.hessian.block<6, 6>(index, index - 6) += factor * currentJacobian.transpose() * previousJacobian;
            equations.gradient.segment<6>(index - 6) += factor * previousJacobian.transpose() * error;
        }
    }
}

} // namespace dmsa
