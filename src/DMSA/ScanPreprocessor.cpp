/* Copyright (C) 2024 David Skuddis - All Rights Reserved
 * You may use, distribute and modify this code under the
 * terms of the MIT license.
 *
 * You should have received a copy of the MIT license with
 * this file. If not, please write to: davidskuddis@web.de, or visit: https://opensource.org/license/mit/
 */

#include "DMSA/ScanPreprocessor.h"

#include <algorithm>
#include <array>
#include <cmath>

namespace dmsa
{

namespace
{

/// Voxel sizes are tested in this order until there are enough points [m]. The small ones are required in narrow
/// environments, where the voxels would otherwise be as large as the surrounding structures.
constexpr std::array<float, 7> kGridSizes = {0.4f, 0.3f, 0.2f, 0.15f, 0.1f, 0.07f, 0.05f};

/// Points with a larger time difference to the median stamp have corrupt stamps [s].
constexpr double kMaxStampDeviation = 0.5;

double medianStamp(const std::vector<LidarPoint> &points)
{
    std::vector<double> stamps(points.size());
    std::transform(points.begin(), points.end(), stamps.begin(), [](const LidarPoint &point) { return point.stamp; });
    const auto middle = stamps.begin() + static_cast<std::ptrdiff_t>(stamps.size() / 2);
    std::nth_element(stamps.begin(), middle, stamps.end());
    return *middle;
}

} // namespace

ScanPreprocessor::ScanPreprocessor(const Config &config) : config_(config), randomGenerator_(config.randomSeed) {}

LidarScan ScanPreprocessor::process(const LidarScan &rawScan)
{
    std::vector<LidarPoint> validPoints;
    validPoints.reserve(rawScan.points.size());
    for (const LidarPoint &point : rawScan.points)
    {
        const float range = point.position.norm(); // NaN fails both comparisons
        if (range > config_.minDist && range < config_.maxDist && std::isfinite(point.stamp))
            validPoints.push_back(point);
    }

    LidarScan result;
    if (validPoints.empty())
        return result;

    const double median = medianStamp(validPoints);
    validPoints.erase(std::remove_if(validPoints.begin(), validPoints.end(),
                                     [median](const LidarPoint &point) {
                                         return std::abs(point.stamp - median) > kMaxStampDeviation;
                                     }),
                      validPoints.end());

    std::vector<Eigen::Vector3f> positions(validPoints.size());
    std::transform(validPoints.begin(), validPoints.end(), positions.begin(),
                   [](const LidarPoint &point) { return point.position; });

    // adaptive random grid filter
    const auto maxNumPoints = static_cast<std::size_t>(config_.maxNumPointsPerScan);
    std::vector<std::uint32_t> selected;
    for (const float gridSize : kGridSizes)
    {
        if (gridSize < config_.minGridSize && !selected.empty())
            break;
        result.gridSize = gridSize;
        selected = selectRandomPointPerVoxel(positions, gridSize, grouper_, randomGenerator_);
        if (selected.size() >= maxNumPoints)
            break;
    }

    // Keep the closest points, but at least all points within the configured distance.
    float maxRange = config_.maxDist;
    if (selected.size() > maxNumPoints)
    {
        std::vector<float> ranges(selected.size());
        std::transform(selected.begin(), selected.end(), ranges.begin(),
                       [&positions](std::uint32_t index) { return positions[index].norm(); });
        const auto limit = ranges.begin() + config_.maxNumPointsPerScan;
        std::nth_element(ranges.begin(), limit, ranges.end());
        maxRange = std::max(*limit, config_.minDistanceDs);
    }

    const Eigen::Matrix3f rotation = config_.lidarToImu.rotation.cast<float>();
    const Eigen::Vector3f translation = config_.lidarToImu.translation.cast<float>();
    result.points.reserve(selected.size());
    for (const std::uint32_t index : selected)
    {
        if (positions[index].norm() >= maxRange)
            continue;
        LidarPoint point = validPoints[index];
        point.position = rotation * point.position + translation;
        result.points.push_back(point);
    }
    return result;
}

} // namespace dmsa
