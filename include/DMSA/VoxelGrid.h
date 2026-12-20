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

namespace dmsa
{

/// Half-open index range [begin, end).
struct IndexRange
{
    std::size_t begin = 0;
    std::size_t end = 0;
    std::size_t size() const { return end - begin; }
};

/// Groups points by voxel.
///
/// Voxel keys are sorted with a radix sort, so that the members of each voxel are contiguous in memory and the
/// result is deterministic. Buffers are reused between calls.
class VoxelGrouper
{
public:
    /// @throws std::invalid_argument if the voxel size is not positive or a coordinate is not finite
    /// @throws std::overflow_error if the extent of the cloud cannot be represented with 63 bit voxel keys
    void group(const std::vector<Eigen::Vector3f> &points, float voxelSize);

    std::size_t numVoxels() const { return voxels_.size(); }
    IndexRange voxel(std::size_t voxelId) const { return voxels_[voxelId]; }

    /// Point indices ordered by voxel, to be used together with voxel(). Ascending within each voxel.
    const std::vector<std::uint32_t> &pointIndices() const { return pointIndices_; }

private:
    void sortByKey(int numKeyBits);

    std::vector<std::uint64_t> keys_, keysBuffer_;
    std::vector<std::uint32_t> pointIndices_, indicesBuffer_;
    std::vector<IndexRange> voxels_;
};

/// Keeps one random point per voxel and returns the ascending indices of the selected points.
std::vector<std::uint32_t> selectRandomPointPerVoxel(const std::vector<Eigen::Vector3f> &points, float voxelSize,
                                                     VoxelGrouper &grouper, std::mt19937 &randomGenerator);

/// Answers "is there any point within a fixed radius" queries with a hash grid.
class ProximityGrid
{
public:
    ProximityGrid(const std::vector<Eigen::Vector3f> &points, float radius);

    bool hasNeighbor(const Eigen::Vector3f &query) const;

private:
    struct Cell
    {
        Eigen::Vector3i coordinates;
        std::uint32_t begin;
        std::uint32_t end; // equals begin for unused slots
    };

    Eigen::Vector3i cellOf(const Eigen::Vector3f &point) const;
    std::size_t slotOf(const Eigen::Vector3i &coordinates) const;
    bool cellHasNeighbor(const Eigen::Vector3i &coordinates, const Eigen::Vector3f &query) const;

    float inverseCellSize_;
    float squaredRadius_;
    std::vector<Eigen::Vector3f> sortedPoints_;
    std::vector<Cell> slots_; // open addressing, size is a power of two
};

} // namespace dmsa
