/* Copyright (C) 2024 David Skuddis - All Rights Reserved
 * You may use, distribute and modify this code under the
 * terms of the MIT license.
 *
 * You should have received a copy of the MIT license with
 * this file. If not, please write to: davidskuddis@web.de, or visit: https://opensource.org/license/mit/
 */

#include "DMSA/VoxelGrid.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <numeric>
#include <stdexcept>

namespace dmsa
{

namespace
{

constexpr int kRadixBits = 11;
constexpr std::size_t kRadixBuckets = std::size_t{1} << kRadixBits;

int bitWidth(std::uint64_t value)
{
    int bits = 0;
    while (value != 0)
    {
        ++bits;
        value >>= 1;
    }
    return bits;
}

} // namespace

void VoxelGrouper::group(const std::vector<Eigen::Vector3f> &points, float voxelSize)
{
    if (!(voxelSize > 0.0f))
        throw std::invalid_argument("VoxelGrouper: voxel size must be positive");

    voxels_.clear();
    pointIndices_.resize(points.size());
    keys_.resize(points.size());
    if (points.empty())
        return;

    Eigen::Vector3f minimum = points.front();
    Eigen::Vector3f maximum = points.front();
    for (const auto &point : points)
    {
        if (!point.allFinite())
            throw std::invalid_argument("VoxelGrouper: point coordinates must be finite");
        minimum = minimum.cwiseMin(point);
        maximum = maximum.cwiseMax(point);
    }

    // The first point is the center of its voxel. This prevents that voxel borders coincide with axis aligned
    // planes through the origin or with the border of the point cloud.
    const double inverseSize = 1.0 / static_cast<double>(voxelSize);
    const Eigen::Vector3d firstCenter = points.front().cast<double>();
    const Eigen::Vector3d cellsBelow =
        ((firstCenter - minimum.cast<double>()) * inverseSize).array().ceil().matrix() + Eigen::Vector3d::Ones();
    const Eigen::Vector3d origin = firstCenter - (cellsBelow.array() + 0.5).matrix() * static_cast<double>(voxelSize);
    const Eigen::Vector3d extent = (maximum.cast<double>() - origin) * inverseSize;

    std::array<int, 3> bits{};
    for (int axis = 0; axis < 3; ++axis)
    {
        if (extent(axis) > static_cast<double>(std::uint64_t{1} << 40))
            throw std::overflow_error("VoxelGrouper: extent of the point cloud is too large");
        bits[axis] = bitWidth(static_cast<std::uint64_t>(extent(axis)) + 1);
    }
    const int numKeyBits = bits[0] + bits[1] + bits[2];
    if (numKeyBits > 63)
        throw std::overflow_error("VoxelGrouper: extent of the point cloud is too large");

    for (std::size_t i = 0; i < points.size(); ++i)
    {
        const Eigen::Vector3d cell = (points[i].cast<double>() - origin) * inverseSize;
        keys_[i] = (static_cast<std::uint64_t>(cell.z()) << (bits[0] + bits[1])) |
                   (static_cast<std::uint64_t>(cell.y()) << bits[0]) | static_cast<std::uint64_t>(cell.x());
    }

    std::iota(pointIndices_.begin(), pointIndices_.end(), 0u);
    sortByKey(numKeyBits);

    std::size_t begin = 0;
    for (std::size_t i = 1; i <= keys_.size(); ++i)
    {
        if (i == keys_.size() || keys_[i] != keys_[begin])
        {
            voxels_.push_back({begin, i});
            begin = i;
        }
    }
}

void VoxelGrouper::sortByKey(int numKeyBits)
{
    keysBuffer_.resize(keys_.size());
    indicesBuffer_.resize(pointIndices_.size());

    for (int shift = 0; shift < numKeyBits; shift += kRadixBits)
    {
        std::array<std::size_t, kRadixBuckets> offsets{};
        for (const std::uint64_t key : keys_)
            ++offsets[(key >> shift) & (kRadixBuckets - 1)];

        std::size_t sum = 0;
        for (std::size_t &offset : offsets)
        {
            const std::size_t count = offset;
            offset = sum;
            sum += count;
        }

        for (std::size_t i = 0; i < keys_.size(); ++i)
        {
            const std::size_t target = offsets[(keys_[i] >> shift) & (kRadixBuckets - 1)]++;
            keysBuffer_[target] = keys_[i];
            indicesBuffer_[target] = pointIndices_[i];
        }
        keys_.swap(keysBuffer_);
        pointIndices_.swap(indicesBuffer_);
    }
}

std::vector<std::uint32_t> selectRandomPointPerVoxel(const std::vector<Eigen::Vector3f> &points, float voxelSize,
                                                     VoxelGrouper &grouper, std::mt19937 &randomGenerator)
{
    grouper.group(points, voxelSize);

    std::vector<std::uint32_t> selected;
    selected.reserve(grouper.numVoxels());
    for (std::size_t voxelId = 0; voxelId < grouper.numVoxels(); ++voxelId)
    {
        const IndexRange range = grouper.voxel(voxelId);
        // Multiply-shift mapping instead of std::uniform_int_distribution, whose output is not portable.
        const std::uint64_t offset = (static_cast<std::uint64_t>(randomGenerator()) * range.size()) >> 32;
        selected.push_back(grouper.pointIndices()[range.begin + offset]);
    }
    std::sort(selected.begin(), selected.end());
    return selected;
}

ProximityGrid::ProximityGrid(const std::vector<Eigen::Vector3f> &points, float radius)
    : inverseCellSize_(1.0f / radius), squaredRadius_(radius * radius)
{
    if (!(radius > 0.0f))
        throw std::invalid_argument("ProximityGrid: radius must be positive");

    std::size_t numSlots = 16;
    while (numSlots < 2 * points.size())
        numSlots *= 2;
    slots_.assign(numSlots, Cell{Eigen::Vector3i::Zero(), 0, 0});

    // First pass: number of points per cell. Second pass: offsets. Third pass: copy of the points.
    std::vector<std::uint32_t> slotOfPoint(points.size());
    for (std::size_t i = 0; i < points.size(); ++i)
    {
        const Eigen::Vector3i coordinates = cellOf(points[i]);
        const std::size_t slot = slotOf(coordinates);
        slots_[slot].coordinates = coordinates;
        ++slots_[slot].end;
        slotOfPoint[i] = static_cast<std::uint32_t>(slot);
    }

    std::uint32_t sum = 0;
    for (Cell &cell : slots_)
    {
        const std::uint32_t count = cell.end;
        cell.begin = sum;
        cell.end = sum;
        sum += count;
    }

    sortedPoints_.resize(points.size());
    for (std::size_t i = 0; i < points.size(); ++i)
        sortedPoints_[slots_[slotOfPoint[i]].end++] = points[i];
}

Eigen::Vector3i ProximityGrid::cellOf(const Eigen::Vector3f &point) const
{
    return (point * inverseCellSize_).array().floor().matrix().cast<int>();
}

std::size_t ProximityGrid::slotOf(const Eigen::Vector3i &coordinates) const
{
    const std::uint64_t hash = static_cast<std::uint64_t>(static_cast<std::uint32_t>(coordinates.x())) * 73856093u ^
                               static_cast<std::uint64_t>(static_cast<std::uint32_t>(coordinates.y())) * 19349663u ^
                               static_cast<std::uint64_t>(static_cast<std::uint32_t>(coordinates.z())) * 83492791u;
    std::size_t slot = static_cast<std::size_t>((hash * 0x9E3779B97F4A7C15ull) >> 32) & (slots_.size() - 1);
    while (slots_[slot].end != slots_[slot].begin && slots_[slot].coordinates != coordinates)
        slot = (slot + 1) & (slots_.size() - 1);
    return slot;
}

bool ProximityGrid::cellHasNeighbor(const Eigen::Vector3i &coordinates, const Eigen::Vector3f &query) const
{
    const Cell &cell = slots_[slotOf(coordinates)];
    for (std::uint32_t i = cell.begin; i < cell.end; ++i)
        if ((sortedPoints_[i] - query).squaredNorm() <= squaredRadius_)
            return true;
    return false;
}

bool ProximityGrid::hasNeighbor(const Eigen::Vector3f &query) const
{
    const Eigen::Vector3i center = cellOf(query);
    if (cellHasNeighbor(center, query))
        return true;

    for (int dx = -1; dx <= 1; ++dx)
        for (int dy = -1; dy <= 1; ++dy)
            for (int dz = -1; dz <= 1; ++dz)
                if ((dx != 0 || dy != 0 || dz != 0) && cellHasNeighbor(center + Eigen::Vector3i(dx, dy, dz), query))
                    return true;
    return false;
}

} // namespace dmsa
