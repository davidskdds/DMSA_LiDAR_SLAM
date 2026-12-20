/* Copyright (C) 2024 David Skuddis - All Rights Reserved
 * You may use, distribute and modify this code under the
 * terms of the MIT license.
 *
 * You should have received a copy of the MIT license with
 * this file. If not, please write to: davidskuddis@web.de, or visit: https://opensource.org/license/mit/
 */

#include <gtest/gtest.h>

#include "DMSA/LoopClosure.h"
#include "DMSA/PoseGraph.h"
#include "TestUtilities.h"

using namespace dmsa;

namespace
{

/// Closed loop on a circle with constant orientation changes.
std::vector<Pose> makeCircle(int count)
{
    std::vector<Pose> poses;
    for (int i = 0; i < count; ++i)
    {
        const double angle = 2.0 * 3.14159265358979 * i / (count - 1);
        poses.emplace_back(expSo3({0.0, 0.0, angle}),
                           Eigen::Vector3d(10.0 * std::sin(angle), 10.0 - 10.0 * std::cos(angle), 0.0));
    }
    return poses;
}

/// Keyframe inside a box shaped room with the true pose, stored with a possibly wrong pose.
Keyframe makeRoomKeyframe(const Pose &truePose, const Pose &storedPose, const Eigen::Vector3d &halfSize, unsigned seed)
{
    std::mt19937 generator(seed);
    Keyframe keyframe;
    keyframe.gridSize = 0.15f;
    keyframe.pose = storedPose;
    for (int i = 0; i < 12000; ++i)
    {
        const Eigen::Vector3d direction = dmsa_test::randomVector(generator, 1.0).normalized();
        const Eigen::Vector3d worldDirection = truePose.rotation * direction;
        const double distance = dmsa_test::castRayInRoom(truePose.translation, worldDirection, halfSize);
        const Eigen::Vector3d hit = truePose.translation + distance * worldDirection;
        Eigen::Index axis = 0;
        (halfSize - hit.cwiseAbs()).minCoeff(&axis);
        const Eigen::Vector3d normal = -Eigen::Vector3d::Unit(axis) * (hit(axis) > 0 ? 1.0 : -1.0);
        keyframe.points.push_back({(distance * direction).cast<float>(),
                                   (truePose.rotation.transpose() * normal).cast<float>(), i % 32});
    }
    return keyframe;
}

/// The sensor moves away and returns. The drift accumulates after the first eleven keyframes.
KeyframeMap makeDriftedMap(const Eigen::Vector3d &halfSize, const Eigen::Vector3d &drift)
{
    KeyframeMap map(5);
    for (int i = 0; i < 25; ++i)
    {
        const double ratio = i / 24.0;
        const Pose truePose(expSo3({0.0, 0.0, 0.3 * ratio}), {1.5 * std::sin(3.14159 * ratio), 0.5 * ratio, 0.0});
        const Pose storedPose(truePose.rotation, truePose.translation + std::max(0.0, (i - 10) / 14.0) * drift);
        map.add(makeRoomKeyframe(truePose, storedPose, halfSize, static_cast<unsigned>(i)));
    }
    return map;
}

} // namespace

TEST(PoseGraph, DistributesDrift)
{
    const std::vector<Pose> expected = makeCircle(30);
    std::vector<PoseGraphEdge> edges;
    std::vector<Pose> poses = {expected.front()};
    const Pose drift(expSo3({0.001, -0.002, 0.004}), {0.02, -0.01, 0.01});
    for (int i = 1; i < 30; ++i)
    {
        const Pose measurement = expected[static_cast<std::size_t>(i - 1)].inverse() *
                                 expected[static_cast<std::size_t>(i)] * drift;
        edges.push_back({i - 1, i, measurement, 0.01, 0.05});
        poses.push_back(poses.back() * measurement);
    }
    const double initialError = (poses.back().translation - expected.back().translation).norm();
    edges.push_back({0, 29, expected.front().inverse() * expected.back(), 0.0001, 0.0001});
    const double initialCost = poseGraphCost(edges, poses);
    ASSERT_TRUE(optimizePoseGraph(edges, poses));
    EXPECT_LT(poseGraphCost(edges, poses), 1e-3 * initialCost);
    EXPECT_LT((poses.back().translation - expected.back().translation).norm(), 0.01 * initialError);
    EXPECT_EQ(poses.front().translation, expected.front().translation);
}

TEST(PoseGraph, ConvergesQuadraticallyForConsistentMeasurements)
{
    // Wrong Jacobians would need many more iterations.
    const std::vector<Pose> expected = makeCircle(10);
    std::vector<PoseGraphEdge> edges;
    for (int i = 1; i < 10; ++i)
        edges.push_back({i - 1, i, expected[static_cast<std::size_t>(i - 1)].inverse() * expected[static_cast<std::size_t>(i)]});
    std::mt19937 generator(3);
    std::vector<Pose> poses = expected;
    for (std::size_t i = 1; i < poses.size(); ++i)
    {
        poses[i].rotation = expSo3(dmsa_test::randomVector(generator, 0.05)) * poses[i].rotation;
        poses[i].translation += dmsa_test::randomVector(generator, 0.2);
    }
    ASSERT_TRUE(optimizePoseGraph(edges, poses, 5));
    EXPECT_LT(poseGraphCost(edges, poses), 1e-10);
}

TEST(PoseGraph, RejectsInvalidEdges)
{
    std::vector<Pose> poses(3);
    EXPECT_THROW(optimizePoseGraph({{0, 3, Pose()}}, poses), std::invalid_argument);
    EXPECT_THROW(optimizePoseGraph({{1, 1, Pose()}}, poses), std::invalid_argument);
}

TEST(LoopClosure, CorrectsDrift)
{
    const Eigen::Vector3d drift(0.4, -0.2, 0.1);
    const KeyframeMap map = makeDriftedMap({4.0, 3.0, 1.5}, drift);
    LoopClosureSettings settings;
    settings.numThreads = 2;
    LoopClosure loopClosure(settings);
    const auto poses = loopClosure.detectAndOptimize(map, 20);
    ASSERT_TRUE(poses.has_value());
    EXPECT_EQ(loopClosure.numLoops(), 1);
    const Eigen::Vector3d truePosition = map.latest().pose.translation - drift;
    // Some drift remains: the odometry edges absorb 1 / 15 of it, and the keyframes that are merged for the registration
    // have drifted relative to each other.
    EXPECT_LT((poses->back().translation - truePosition).norm(), 0.15 * drift.norm());
    EXPECT_FALSE(loopClosure.detectAndOptimize(map, 20).has_value()) << "no repeated search";
}

TEST(LoopClosure, KeyframeOptimizationReducesTheRemainingDrift)
{
    const Eigen::Vector3d drift(0.4, -0.2, 0.1);
    const KeyframeMap map = makeDriftedMap({4.0, 3.0, 1.5}, drift);
    const auto maxError = [&](const std::vector<Pose> &poses) {
        double result = 0.0;
        for (int id = 0; id < map.size(); ++id)
        {
            const Eigen::Vector3d truePosition = map.at(id).pose.translation - std::max(0.0, (id - 10) / 14.0) * drift;
            result = std::max(result, (poses[static_cast<std::size_t>(id)].translation - truePosition).norm());
        }
        return result;
    };

    LoopClosureSettings settings;
    settings.numThreads = 2;
    const auto poseGraphResult = LoopClosure(settings).detectAndOptimize(map, 20);
    settings.optimizeKeyframes = true;
    settings.keyframeAlignment.problem.pointSets.voxelSizes = {2.0f, 5.0f};
    settings.keyframeAlignment.problem.pointSets.numThreads = 2;
    settings.keyframeAlignment.problem.useGravity = false;
    const auto result = LoopClosure(settings).detectAndOptimize(map, 20);
    ASSERT_TRUE(poseGraphResult.has_value() && result.has_value());
    EXPECT_LT(maxError(*result), 0.5 * maxError(*poseGraphResult)) << maxError(*poseGraphResult);
    EXPECT_LT(maxError(*result), 0.03);
}

TEST(LoopClosure, ReconnectsTheMapAfterTrackingLoss)
{
    // Only the latest keyframe was added after the loss, the previous ones have a different error.
    const Eigen::Vector3d halfSize(4.0, 3.0, 1.5);
    const Eigen::Vector3d error(1.0, -0.6, 0.2);
    KeyframeMap map(5);
    for (int i = 0; i < 15; ++i)
    {
        const Pose truePose(Eigen::Matrix3d::Identity(), {0.1 * i, 0.0, 0.0});
        const bool isLost = i == 14;
        Keyframe keyframe = makeRoomKeyframe(truePose, Pose(truePose.rotation, truePose.translation +
                                                            (isLost ? error : Eigen::Vector3d::Zero())),
                                             halfSize, static_cast<unsigned>(i));
        keyframe.isConnected = !isLost;
        map.add(keyframe);
    }
    LoopClosure loopClosure{LoopClosureSettings()};
    const auto poses = loopClosure.detectAndOptimize(map, 14);
    ASSERT_TRUE(poses.has_value());
    EXPECT_LT((poses->back().translation - Eigen::Vector3d(1.4, 0.0, 0.0)).norm(), 0.03);
}

TEST(LoopClosure, RejectsAmbiguousAndDistantCandidates)
{
    // Without visible ends, the position along a corridor is not observable.
    LoopClosure corridor{LoopClosureSettings()};
    EXPECT_FALSE(corridor.detectAndOptimize(makeDriftedMap({10000.0, 1.5, 1.5}, {0.4, 0.0, 0.0}), 20).has_value());

    LoopClosure distant{LoopClosureSettings()};
    EXPECT_FALSE(distant.detectAndOptimize(makeDriftedMap({4.0, 3.0, 1.5}, {20.0, 0.0, 0.0}), 20).has_value());

    // Registered keyframes do not need a loop closure.
    LoopClosure linked{LoopClosureSettings()};
    EXPECT_FALSE(linked.detectAndOptimize(makeDriftedMap({4.0, 3.0, 1.5}, {0.4, 0.0, 0.0}), 5).has_value());
}
