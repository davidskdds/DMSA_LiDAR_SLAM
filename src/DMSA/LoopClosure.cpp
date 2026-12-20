/* Copyright (C) 2024 David Skuddis - All Rights Reserved
 * You may use, distribute and modify this code under the
 * terms of the MIT license.
 *
 * You should have received a copy of the MIT license with
 * this file. If not, please write to: davidskuddis@web.de, or visit: https://opensource.org/license/mit/
 */

#include "DMSA/LoopClosure.h"

#include <algorithm>
#include <cmath>
#include <iostream>

#include <Eigen/Eigenvalues>

#include "DMSA/DmsaOptimizer.h"
#include "DMSA/KeyframeProblem.h"
#include "DMSA/Parallel.h"

namespace dmsa
{

namespace
{

/// After a loop, the next search is started when this number of keyframes was added.
constexpr int kMinKeyframesBetweenLoops = 5;
/// Keyframes on both sides of the candidate and before the latest keyframe are used for the registration.
constexpr int kSubmapRadius = 1;
/// Voxel sizes relative to the grid size of the keyframes. The first registrations have a large radius of convergence.
constexpr double kRegistrationGridFactors[] = {8.0, 4.0, 2.0, 1.0};
/// The registration is ambiguous if almost no surface is perpendicular to a direction, e.g. along a corridor. This is
/// the minimum mean squared component of the normals in the weakest direction.
constexpr double kMinObservability = 0.03;

// Standard deviations of the edges of the pose graph.
constexpr double kLoopRotationDeviation = 0.003;         ///< [rad]
constexpr double kLoopTranslationDeviation = 0.02;       ///< [m]
constexpr double kOdometryRotationDeviation = 0.003;     ///< [rad]
constexpr double kOdometryTranslationDeviation = 0.02;   ///< [m]
constexpr double kDisconnectedDeviationFactor = 100.0;   ///< for keyframes that were added after a tracking loss

/// The optimisation of all keyframes must not change the relative position at the loop by more than this distance [m].
constexpr double kMaxLoopChange = 0.1;

/// Merges the points of several keyframes in the frame of the reference keyframe.
Keyframe mergeKeyframes(const KeyframeMap &map, int firstId, int lastId, int referenceId)
{
    Keyframe result;
    result.pose = map.at(referenceId).pose;
    result.gridSize = map.at(referenceId).gridSize;
    const Pose worldToReference = result.pose.inverse();
    for (int id = firstId; id <= lastId; ++id)
    {
        const Keyframe &keyframe = map.at(id);
        const Pose toReference = worldToReference * keyframe.pose;
        const Eigen::Matrix3f rotation = toReference.rotation.cast<float>();
        for (const MapPoint &point : keyframe.points)
            result.points.push_back({(toReference * point.position.cast<double>()).cast<float>(),
                                     rotation * point.normal, point.ring});
    }
    return result;
}

struct SurfaceMatch
{
    double overlap = 0.0;       ///< ratio of the points with a neighbour whose surface has a similar normal
    double observability = 0.0; ///< mean squared component of the matched normals in the weakest direction
};

SurfaceMatch matchSurfaces(const Keyframe &latest, const Pose &latestToReference, const Keyframe &reference, float radius,
                           int numThreads)
{
    // Opposite sides of walls must not be matched: one search structure per dominant direction of the normal.
    std::vector<std::vector<Eigen::Vector3f>> positions(6);
    const auto directionOf = [](const Eigen::Vector3f &normal) {
        Eigen::Index axis = 0;
        normal.cwiseAbs().maxCoeff(&axis);
        return static_cast<std::size_t>(2 * axis + (normal(axis) > 0.0f ? 1 : 0));
    };
    for (const MapPoint &point : reference.points)
        positions[directionOf(point.normal)].push_back(point.position);
    std::vector<ProximityGrid> grids;
    for (const auto &directionPositions : positions)
        grids.emplace_back(directionPositions, radius);

    const Eigen::Matrix3f rotation = latestToReference.rotation.cast<float>();
    std::vector<char> hasNeighbor(latest.points.size(), 0);
    parallelFor(latest.points.size(), numThreads, [&](std::size_t i) {
        const MapPoint &point = latest.points[i];
        const Eigen::Vector3f position = (latestToReference * point.position.cast<double>()).cast<float>();
        hasNeighbor[i] = grids[directionOf(rotation * point.normal)].hasNeighbor(position) ? 1 : 0;
    });

    double numMatches = 0.0;
    Eigen::Matrix3d normalMoments = Eigen::Matrix3d::Zero();
    for (std::size_t i = 0; i < latest.points.size(); ++i)
    {
        if (hasNeighbor[i] == 0)
            continue;
        const Eigen::Vector3d normal = latest.points[i].normal.cast<double>();
        normalMoments += normal * normal.transpose();
        numMatches += 1.0;
    }
    if (numMatches == 0.0)
        return {};
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(normalMoments / numMatches, Eigen::EigenvaluesOnly);
    return {numMatches / static_cast<double>(latest.points.size()), solver.eigenvalues()(0)};
}

/// Merges the keyframes around the reference. Keyframes behind a tracking loss are excluded, because their pose relative
/// to the reference is unreliable.
Keyframe makeSubmap(const KeyframeMap &map, int referenceId, int numBefore, int numAfter)
{
    int firstId = referenceId;
    while (firstId > 0 && referenceId - firstId < numBefore && map.at(firstId).isConnected)
        --firstId;
    int lastId = referenceId;
    while (lastId + 1 < map.size() && lastId - referenceId < numAfter && map.at(lastId + 1).isConnected)
        ++lastId;
    return mergeKeyframes(map, firstId, lastId, referenceId);
}

double travelledDistance(const KeyframeMap &map, int firstId, int lastId)
{
    double distance = 0.0;
    for (int id = firstId + 1; id <= lastId; ++id)
        distance += (map.at(id).pose.translation - map.at(id - 1).pose.translation).norm();
    return distance;
}

} // namespace

std::optional<std::vector<Pose>> LoopClosure::detectAndOptimize(const KeyframeMap &map, int oldestLinkedId)
{
    const int latestId = map.size() - 1;
    if (!loops_.empty() && latestId - loops_.back().to < kMinKeyframesBetweenLoops)
        return std::nullopt;

    const int lastCandidateId = std::min(latestId, oldestLinkedId) - settings_.minKeyframeGap;
    int candidateId = -1;
    double smallestDistance = settings_.searchRadius;
    for (int id = 0; id <= lastCandidateId; ++id)
    {
        const double distance = (map.at(id).pose.translation - map.latest().pose.translation).norm();
        if (distance < smallestDistance)
        {
            smallestDistance = distance;
            candidateId = id;
        }
    }
    if (candidateId < 0)
        return std::nullopt;

    const std::optional<PoseGraphEdge> loop = registerLatestKeyframe(map, candidateId);
    if (!loop)
        return std::nullopt;

    // The relations between consecutive keyframes were already refined by the keyframe optimisation.
    std::vector<PoseGraphEdge> edges;
    std::vector<Pose> poses;
    for (int id = 0; id <= latestId; ++id)
    {
        poses.push_back(map.at(id).pose);
        if (id == 0)
            continue;
        const double factor = map.at(id).isConnected ? 1.0 : kDisconnectedDeviationFactor;
        edges.push_back({id - 1, id, map.at(id - 1).pose.inverse() * map.at(id).pose,
                         factor * kOdometryRotationDeviation, factor * kOdometryTranslationDeviation});
    }
    loops_.push_back(*loop);
    edges.insert(edges.end(), loops_.begin(), loops_.end());

    if (!optimizePoseGraph(edges, poses))
    {
        loops_.pop_back();
        return std::nullopt;
    }
    if (settings_.optimizeKeyframes)
        alignLoop(map, *loop, poses);
    return poses;
}

void LoopClosure::alignLoop(const KeyframeMap &map, const PoseGraphEdge &loop, std::vector<Pose> &poses) const
{
    const std::vector<Pose> initial(poses.begin() + loop.from, poses.begin() + loop.to + 1);
    const std::optional<std::vector<Pose>> result =
        alignKeyframes(map, loop.from, initial, settings_.keyframeAlignment);
    if (!result)
        return;

    const Pose before = initial.front().inverse() * initial.back();
    const Pose after = result->front().inverse() * result->back();
    if ((after.translation - before.translation).norm() > kMaxLoopChange)
    {
        std::cerr << "[dmsa] The keyframe optimisation contradicts the loop closure and is discarded\n";
        return;
    }
    std::copy(result->begin(), result->end(), poses.begin() + loop.from);
}

std::optional<PoseGraphEdge> LoopClosure::registerLatestKeyframe(const KeyframeMap &map, int candidateId) const
{
    const int latestId = map.size() - 1;
    const Keyframe reference = makeSubmap(map, candidateId, kSubmapRadius, kSubmapRadius);
    Keyframe latest = makeSubmap(map, latestId, 2 * kSubmapRadius, 0);
    const Pose initialPose = latest.pose;
    const float gridSize = std::max(reference.gridSize, latest.gridSize);

    OptimizerSettings optimizerSettings;
    optimizerSettings.maxIterations = 30;
    optimizerSettings.maxStep = 0.1;
    optimizerSettings.minStepNorm = 1e-4;
    KeyframeProblemSettings problemSettings;
    problemSettings.useGravity = false;
    problemSettings.pointSets.numThreads = settings_.numThreads;

    for (const double factor : kRegistrationGridFactors)
    {
        problemSettings.pointSets.voxelSizes = {static_cast<float>(2.0 * factor) * gridSize,
                                                static_cast<float>(5.0 * factor) * gridSize};
        KeyframeProblem problem({&reference, &latest}, problemSettings);
        if (!DmsaOptimizer(optimizerSettings).optimize(problem).isUsable())
            return std::nullopt;
        latest.pose = problem.worldPoses().back();
    }

    // Drift can be arbitrarily large if the tracking was lost in between.
    bool isConnected = true;
    for (int id = candidateId + 1; id <= latestId; ++id)
        isConnected = isConnected && map.at(id).isConnected;
    const double correction = (latest.pose.translation - initialPose.translation).norm();
    const double allowedDrift =
        isConnected ? std::max(settings_.minAllowedDrift,
                               settings_.maxRelativeDrift * travelledDistance(map, candidateId, latestId))
                    : 2.0 * settings_.searchRadius;

    const Pose latestToReference = reference.pose.inverse() * latest.pose;
    if (correction > allowedDrift)
        return std::nullopt;
    const SurfaceMatch match = matchSurfaces(latest, latestToReference, reference, gridSize, settings_.numThreads);
    if (match.overlap < settings_.minOverlap || match.observability < kMinObservability)
        return std::nullopt;

    return PoseGraphEdge{candidateId, latestId, latestToReference, kLoopRotationDeviation, kLoopTranslationDeviation};
}

} // namespace dmsa
