/* Copyright (C) 2024 David Skuddis - All Rights Reserved
 * You may use, distribute and modify this code under the
 * terms of the MIT license.
 *
 * You should have received a copy of the MIT license with
 * this file. If not, please write to: davidskuddis@web.de, or visit: https://opensource.org/license/mit/
 */

#include "DMSA/KeyframeMap.h"

#include <algorithm>
#include <stdexcept>

#include <Eigen/Eigenvalues>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include "DMSA/Parallel.h"

namespace dmsa
{

namespace
{

/// Only the side of a surface that faces the sensor can be observed.
bool isVisible(const MapPoint &point, const Eigen::Vector3f &localSensorPosition)
{
    constexpr float kTolerance = 1e-5f;
    return (localSensorPosition - point.position).dot(point.normal) >= -kTolerance;
}

Eigen::Vector3f toWorld(const Keyframe &keyframe, const MapPoint &point)
{
    return (keyframe.pose * point.position.cast<double>()).cast<float>();
}

} // namespace

void KeyframeMap::add(Keyframe keyframe)
{
    if (!keyframes_.empty())
        keyframe.odometryFromPrevious = keyframes_.back().pose.inverse() * keyframe.pose;
    keyframes_.push_back(std::move(keyframe));
}

void KeyframeMap::resetOdometry()
{
    for (std::size_t i = 1; i < keyframes_.size(); ++i)
        keyframes_[i].odometryFromPrevious = keyframes_[i - 1].pose.inverse() * keyframes_[i].pose;
}

void KeyframeMap::setPoses(int firstId, const std::vector<Pose> &poses)
{
    if (firstId < 0 || firstId + static_cast<int>(poses.size()) > size())
        throw std::out_of_range("KeyframeMap::setPoses: keyframe does not exist");
    for (std::size_t i = 0; i < poses.size(); ++i)
        keyframes_[static_cast<std::size_t>(firstId) + i].pose = poses[i];
}

std::vector<int> KeyframeMap::mostOverlappingKeyframes(const Eigen::Vector3d &position, const ProximityGrid &scanGrid,
                                                       int maxNumKeyframes, double maxDistance, int numThreads) const
{
    std::vector<int> candidates;
    for (int id = firstActiveId(); id < size(); ++id)
        if ((at(id).pose.translation - position).norm() < maxDistance)
            candidates.push_back(id);

    // A small part of the points is sufficient to compare the keyframes.
    constexpr std::size_t kSampleStep = 8;
    std::vector<int> numMatches(candidates.size(), 0);
    parallelFor(candidates.size(), numThreads, [&](std::size_t i) {
        const Keyframe &keyframe = at(candidates[i]);
        const Eigen::Vector3f localPosition = (keyframe.pose.inverse() * position).cast<float>();
        for (std::size_t j = 0; j < keyframe.points.size(); j += kSampleStep)
            if (isVisible(keyframe.points[j], localPosition) &&
                scanGrid.hasNeighbor(toWorld(keyframe, keyframe.points[j])))
                ++numMatches[i];
    });

    // More recent keyframes are preferred if the number of matches is equal.
    std::vector<std::pair<int, int>> ranking;
    for (std::size_t i = 0; i < candidates.size(); ++i)
        if (numMatches[i] > 0)
            ranking.emplace_back(numMatches[i], candidates[i]);
    std::sort(ranking.rbegin(), ranking.rend());
    if (ranking.size() > static_cast<std::size_t>(maxNumKeyframes))
        ranking.resize(static_cast<std::size_t>(maxNumKeyframes));

    std::vector<int> result;
    for (const auto &entry : ranking)
        result.push_back(entry.second);
    return result;
}

StaticPointSelection KeyframeMap::selectStaticPoints(const Eigen::Vector3d &position,
                                                     const std::vector<Eigen::Vector3f> &scanPositions, float radius, float gridSize,
                                                     int maxNumKeyframes, double maxKeyframeDistance, int numThreads,
                                                     std::mt19937 &randomGenerator) const
{
    StaticPointSelection result;
    const ProximityGrid scanGrid(scanPositions, radius);

    std::vector<LidarPoint> candidates;
    std::vector<LidarPoint> transformed;
    std::vector<char> isSelected;
    int maxNumSelected = 0;

    for (const int keyframeId :
         mostOverlappingKeyframes(position, scanGrid, maxNumKeyframes, maxKeyframeDistance, numThreads))
    {
        const Keyframe &keyframe = at(keyframeId);
        const Eigen::Vector3f localPosition = (keyframe.pose.inverse() * position).cast<float>();
        transformed.resize(keyframe.points.size());
        isSelected.assign(keyframe.points.size(), 0);

        parallelFor(keyframe.points.size(), numThreads, [&](std::size_t i) {
            const MapPoint &point = keyframe.points[i];
            if (!isVisible(point, localPosition))
                return;
            transformed[i].position = toWorld(keyframe, point);
            transformed[i].ring = point.ring;
            isSelected[i] = scanGrid.hasNeighbor(transformed[i].position) ? 1 : 0;
        });

        int numSelected = 0;
        for (std::size_t i = 0; i < transformed.size(); ++i)
        {
            if (!isSelected[i])
                continue;
            candidates.push_back(transformed[i]);
            ++numSelected;
        }
        if (numSelected == 0)
            continue;
        if (numSelected > maxNumSelected)
        {
            maxNumSelected = numSelected;
            result.bestKeyframeId = keyframeId;
        }
        if (result.oldestKeyframeId < 0 || keyframeId < result.oldestKeyframeId)
            result.oldestKeyframeId = keyframeId;
    }

    if (candidates.empty())
        return result;

    // Several keyframes can contain the same surface.
    std::vector<Eigen::Vector3f> candidatePositions(candidates.size());
    std::transform(candidates.begin(), candidates.end(), candidatePositions.begin(),
                   [](const LidarPoint &point) { return point.position; });
    VoxelGrouper grouper;
    for (const std::uint32_t index :
         selectRandomPointPerVoxel(candidatePositions, gridSize, grouper, randomGenerator))
        result.points.push_back(candidates[index]);

    result.overlap = computeOverlap(scanPositions, result.points, radius, numThreads);
    return result;
}

double computeOverlap(const std::vector<Eigen::Vector3f> &points, const std::vector<LidarPoint> &reference,
                      float radius, int numThreads)
{
    if (points.empty() || reference.empty())
        return 0.0;

    std::vector<Eigen::Vector3f> referencePositions(reference.size());
    std::transform(reference.begin(), reference.end(), referencePositions.begin(),
                   [](const LidarPoint &point) { return point.position; });
    const ProximityGrid grid(referencePositions, radius);

    std::vector<char> hasNeighbor(points.size());
    parallelFor(points.size(), numThreads, [&](std::size_t i) { hasNeighbor[i] = grid.hasNeighbor(points[i]) ? 1 : 0; });
    const auto count = std::count(hasNeighbor.begin(), hasNeighbor.end(), 1);
    return static_cast<double>(count) / static_cast<double>(points.size());
}

void estimateNormals(std::vector<MapPoint> &points, int numNeighbors, int numThreads)
{
    constexpr int kMinNeighbors = 3;
    if (points.size() < static_cast<std::size_t>(kMinNeighbors))
        return;

    const auto cloud = pcl::PointCloud<pcl::PointXYZ>::Ptr(new pcl::PointCloud<pcl::PointXYZ>());
    cloud->reserve(points.size());
    for (const MapPoint &point : points)
        cloud->push_back(pcl::PointXYZ(point.position.x(), point.position.y(), point.position.z()));

    pcl::KdTreeFLANN<pcl::PointXYZ> tree;
    tree.setInputCloud(cloud);

    parallelFor(points.size(), numThreads, [&](std::size_t i) {
        std::vector<int> neighbors;
        std::vector<float> squaredDistances;
        const int numFound = tree.nearestKSearch(static_cast<int>(i), numNeighbors, neighbors, squaredDistances);
        if (numFound < kMinNeighbors)
            return;

        Eigen::Vector3f mean = Eigen::Vector3f::Zero();
        for (const int neighbor : neighbors)
            mean += points[static_cast<std::size_t>(neighbor)].position;
        mean /= static_cast<float>(numFound);

        Eigen::Matrix3f covariance = Eigen::Matrix3f::Zero();
        for (const int neighbor : neighbors)
        {
            const Eigen::Vector3f difference = points[static_cast<std::size_t>(neighbor)].position - mean;
            covariance += difference * difference.transpose();
        }
        const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3f> solver(covariance);
        const Eigen::Vector3f normal = solver.eigenvectors().col(0);
        points[i].normal = normal.dot(points[i].position) > 0.0f ? Eigen::Vector3f(-normal) : normal;
    });
}

} // namespace dmsa
