/* Copyright (C) 2024 David Skuddis - All Rights Reserved
 * You may use, distribute and modify this code under the
 * terms of the MIT license.
 *
 * You should have received a copy of the MIT license with
 * this file. If not, please write to: davidskuddis@web.de, or visit: https://opensource.org/license/mit/
 */

#include <map>
#include <set>

#include <gtest/gtest.h>

#include "DMSA/PointSetStatistics.h"
#include "DMSA/VoxelGrid.h"
#include "TestUtilities.h"

using namespace dmsa;

namespace
{

std::vector<Eigen::Vector3f> randomPoints(std::size_t count, double scale, unsigned seed = 1)
{
    std::mt19937 generator(seed);
    std::vector<Eigen::Vector3f> points;
    for (std::size_t i = 0; i < count; ++i)
        points.push_back(dmsa_test::randomVector(generator, scale).cast<float>());
    return points;
}

} // namespace

TEST(VoxelGrouper, PartitionsAllPointsIntoVoxelSizedGroups)
{
    const auto points = randomPoints(5000, 8.0);
    VoxelGrouper grouper;
    grouper.group(points, 0.5f);

    std::set<std::uint32_t> visited;
    for (std::size_t voxelId = 0; voxelId < grouper.numVoxels(); ++voxelId)
    {
        const IndexRange range = grouper.voxel(voxelId);
        ASSERT_GT(range.size(), 0u);
        Eigen::Vector3f minimum = points[grouper.pointIndices()[range.begin]];
        Eigen::Vector3f maximum = minimum;
        for (std::size_t i = range.begin; i < range.end; ++i)
        {
            const std::uint32_t index = grouper.pointIndices()[i];
            EXPECT_TRUE(visited.insert(index).second);
            if (i > range.begin)
                EXPECT_LT(grouper.pointIndices()[i - 1], index);
            minimum = minimum.cwiseMin(points[index]);
            maximum = maximum.cwiseMax(points[index]);
        }
        EXPECT_LE((maximum - minimum).maxCoeff(), 0.5f + 1e-4f);
    }
    EXPECT_EQ(visited.size(), points.size());
}

TEST(VoxelGrouper, NumberOfVoxelsMatchesReference)
{
    const auto points = randomPoints(3000, 5.0);
    std::set<std::tuple<int, int, int>> cells;
    for (const auto &point : points)
    {
        const Eigen::Vector3d cell = (point - points.front()).cast<double>() / 0.7;
        cells.emplace(std::floor(cell.x() + 0.5), std::floor(cell.y() + 0.5), std::floor(cell.z() + 0.5));
    }
    VoxelGrouper grouper;
    grouper.group(points, 0.7f);
    EXPECT_EQ(grouper.numVoxels(), cells.size());
}

TEST(VoxelGrouper, HandlesEmptyAndInvalidInput)
{
    VoxelGrouper grouper;
    grouper.group({}, 0.1f);
    EXPECT_EQ(grouper.numVoxels(), 0u);
    EXPECT_THROW(grouper.group({Eigen::Vector3f::Zero()}, 0.0f), std::invalid_argument);
    EXPECT_THROW(grouper.group({Eigen::Vector3f::Constant(std::nanf(""))}, 1.0f), std::invalid_argument);
    EXPECT_THROW(grouper.group({Eigen::Vector3f::Zero(), Eigen::Vector3f::Constant(1e30f)}, 0.1f), std::overflow_error);
}

TEST(RandomVoxelSelection, IsReproducibleAndSelectsAllMembersWithEqualProbability)
{
    const std::vector<Eigen::Vector3f> points = {{0.0f, 0.0f, 0.0f}, {0.01f, 0.0f, 0.0f}, {0.02f, 0.0f, 0.0f}};
    VoxelGrouper grouper;
    std::mt19937 generator(7);
    std::map<std::uint32_t, int> counts;
    for (int i = 0; i < 3000; ++i)
    {
        const auto selected = selectRandomPointPerVoxel(points, 1.0f, grouper, generator);
        ASSERT_EQ(selected.size(), 1u);
        ++counts[selected.front()];
    }
    for (std::uint32_t i = 0; i < 3; ++i)
        EXPECT_NEAR(counts[i], 1000, 120);

    const auto cloud = randomPoints(1000, 2.0);
    std::mt19937 first(3), second(3);
    EXPECT_EQ(selectRandomPointPerVoxel(cloud, 0.5f, grouper, first),
              selectRandomPointPerVoxel(cloud, 0.5f, grouper, second));
}

TEST(ProximityGrid, MatchesBruteForceSearch)
{
    const auto points = randomPoints(800, 3.0, 1);
    const auto queries = randomPoints(2000, 3.5, 2);
    const ProximityGrid grid(points, 0.3f);
    int numNeighbors = 0;
    for (const auto &query : queries)
    {
        bool expected = false;
        for (const auto &point : points)
            expected |= (point - query).squaredNorm() <= 0.3f * 0.3f;
        EXPECT_EQ(grid.hasNeighbor(query), expected);
        numNeighbors += expected;
    }
    EXPECT_GT(numNeighbors, 100);
    EXPECT_FALSE(ProximityGrid({}, 0.3f).hasNeighbor(Eigen::Vector3f::Zero()));
}

TEST(PointMoments, TransformationMatchesTransformedPoints)
{
    std::mt19937 generator(4);
    const Pose pose(expSo3({0.4, -1.0, 0.3}), {5.0, -3.0, 2.0});
    PointMoments local, expected;
    for (int i = 0; i < 20; ++i)
    {
        const Eigen::Vector3d point = dmsa_test::randomVector(generator, 2.0);
        local.add(point);
        expected.add(pose * point);
    }
    const PointMoments transformed = local.transformed(pose.rotation, pose.translation);
    EXPECT_TRUE(transformed.sum.isApprox(expected.sum, 1e-12));
    EXPECT_TRUE(transformed.outerSum.isApprox(expected.outerSum, 1e-12));
    EXPECT_TRUE(transformed.scatter().isApprox(expected.scatter(), 1e-9));
}

TEST(PointSetGaussian, LimitsTheVarianceOfPlanes)
{
    std::mt19937 generator(4);
    PointMoments moments;
    for (int i = 0; i < 100; ++i)
    {
        Eigen::Vector3d point = dmsa_test::randomVector(generator, 1.0);
        point.z() = 0.0;
        moments.add(point);
    }
    const PointSetGaussian gaussian = makeGaussian(moments, GaussianSettings());
    EXPECT_NEAR(gaussian.information(2, 2), 1.0 / (0.01 * 0.01), 1e-6);
    EXPECT_NEAR(gaussian.weight, 0.01, 1e-12);
    EXPECT_TRUE(gaussian.information.isApprox(gaussian.information.transpose(), 1e-12));
}
