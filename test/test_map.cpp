/* Copyright (C) 2024 David Skuddis - All Rights Reserved
 * You may use, distribute and modify this code under the
 * terms of the MIT license.
 *
 * You should have received a copy of the MIT license with
 * this file. If not, please write to: davidskuddis@web.de, or visit: https://opensource.org/license/mit/
 */

#include <cstdio>
#include <fstream>

#include <gtest/gtest.h>

#include "DMSA/KeyframeMap.h"
#include "DMSA/TrajectoryLog.h"

using namespace dmsa;

namespace
{

/// Horizontal plane at the given height with normals that point upwards.
Keyframe makePlane(const Eigen::Vector3d &position, float height)
{
    Keyframe keyframe;
    keyframe.gridSize = 0.2f;
    keyframe.pose.translation = position;
    for (int x = -10; x <= 10; ++x)
        for (int y = -10; y <= 10; ++y)
            keyframe.points.push_back({{0.2f * static_cast<float>(x), 0.2f * static_cast<float>(y), height},
                                       Eigen::Vector3f::UnitZ(),
                                       x + 10});
    return keyframe;
}

std::vector<Eigen::Vector3f> positionsOf(const Keyframe &keyframe)
{
    std::vector<Eigen::Vector3f> result;
    for (const MapPoint &point : keyframe.points)
        result.push_back(point.position + keyframe.pose.translation.cast<float>());
    return result;
}

} // namespace

TEST(KeyframeMap, OdometryMeasurementIsNotChangedByOptimization)
{
    KeyframeMap map(10);
    map.add(makePlane({0.0, 0.0, 0.0}, -1.0f));
    map.add(makePlane({1.0, 0.0, 0.0}, -1.0f));
    map.setPoses(1, {Pose(Eigen::Matrix3d::Identity(), {2.0, 0.0, 0.0})});
    EXPECT_DOUBLE_EQ(map.at(1).pose.translation.x(), 2.0);
    EXPECT_DOUBLE_EQ(map.at(1).odometryFromPrevious.translation.x(), 1.0);
    EXPECT_THROW(map.setPoses(1, {Pose(), Pose()}), std::out_of_range);
}

TEST(KeyframeMap, OdometryCanBeReplacedAfterLoopClosure)
{
    KeyframeMap map(10);
    map.add(makePlane({0.0, 0.0, 0.0}, -1.0f));
    map.add(makePlane({1.0, 0.0, 0.0}, -1.0f));
    map.setPoses(1, {Pose(Eigen::Matrix3d::Identity(), {2.0, 0.0, 0.0})});
    map.resetOdometry();
    EXPECT_DOUBLE_EQ(map.at(1).odometryFromPrevious.translation.x(), 2.0);
}

TEST(KeyframeMap, KeepsInactiveKeyframes)
{
    KeyframeMap map(2);
    for (int i = 0; i < 5; ++i)
        map.add(makePlane({double(i), 0.0, 0.0}, -1.0f));
    EXPECT_EQ(map.size(), 5);
    EXPECT_EQ(map.firstActiveId(), 3);
}

TEST(KeyframeMap, SelectsVisibleOverlappingPoints)
{
    KeyframeMap map(10);
    map.add(makePlane({0.0, 0.0, 0.0}, -1.0f));
    map.add(makePlane({1.0, 0.0, 0.0}, -1.0f));
    std::mt19937 generator(1);
    const auto scan = positionsOf(map.at(1));

    const StaticPointSelection selection = map.selectStaticPoints({1.0, 0.0, 0.0}, scan, 0.2f, 0.1f, 3, 30.0, 2, generator);
    EXPECT_NEAR(selection.overlap, 1.0, 1e-9);
    EXPECT_EQ(selection.bestKeyframeId, 1);
    EXPECT_EQ(selection.oldestKeyframeId, 0);

    // The surface is not visible from below.
    const StaticPointSelection below = map.selectStaticPoints({1.0, 0.0, -5.0}, scan, 0.2f, 0.1f, 3, 30.0, 2, generator);
    EXPECT_TRUE(below.points.empty());
    EXPECT_EQ(below.overlap, 0.0);
    EXPECT_EQ(below.bestKeyframeId, -1);
}

TEST(KeyframeMap, PrefersOverlapOverDistance)
{
    // Three keyframes at the sensor position observe something else, the matching keyframe is further away.
    KeyframeMap map(10);
    Keyframe matching = makePlane({5.0, 0.0, 0.0}, -1.0f);
    for (MapPoint &point : matching.points)
        point.position.x() -= 5.0f;
    map.add(matching);
    for (int i = 0; i < 3; ++i)
        map.add(makePlane({0.0, 0.0, 0.0}, -2.0f));
    std::mt19937 generator(1);
    const StaticPointSelection selection =
        map.selectStaticPoints({0.0, 0.0, 0.0}, positionsOf(map.at(0)), 0.2f, 0.1f, 3, 30.0, 2, generator);
    EXPECT_EQ(selection.bestKeyframeId, 0);
    EXPECT_NEAR(selection.overlap, 1.0, 1e-9);
}

TEST(KeyframeMap, NormalsPointTowardsTheSensor)
{
    Keyframe keyframe = makePlane(Eigen::Vector3d::Zero(), -1.0f);
    for (MapPoint &point : keyframe.points)
        point.normal.setZero();
    estimateNormals(keyframe.points, 6, 2);
    for (const MapPoint &point : keyframe.points)
        EXPECT_GT(point.normal.z(), 0.999f);
}

TEST(TrajectoryLog, PosesFollowTheirKeyframe)
{
    KeyframeMap map(10);
    map.add(makePlane({0.0, 0.0, 0.0}, -1.0f));
    TrajectoryLog log;
    log.add(5.0, 0, Pose(Eigen::Matrix3d::Identity(), {1.0, 0.0, 0.0}));
    map.setPoses(0, {Pose(expSo3({0.0, 0.0, 0.5 * 3.14159265358979}), {10.0, 0.0, 0.0})});
    const auto poses = log.worldPoses(map);
    ASSERT_EQ(poses.size(), 1u);
    EXPECT_TRUE(poses[0].pose.translation.isApprox(Eigen::Vector3d(10.0, 1.0, 0.0), 1e-9));

    const std::string fileName = testing::TempDir() + "dmsa_test_poses.txt";
    writeTumFile(fileName, poses);
    std::ifstream file(fileName);
    double stamp = 0.0, x = 0.0;
    file >> stamp >> x;
    EXPECT_DOUBLE_EQ(stamp, 5.0);
    EXPECT_NEAR(x, 10.0, 1e-6);
    std::remove(fileName.c_str());
    EXPECT_THROW(writeTumFile("/nonexistent/directory/poses.txt", poses), std::runtime_error);
}
