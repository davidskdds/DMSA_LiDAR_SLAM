/* Copyright (C) 2024 David Skuddis - All Rights Reserved
 * You may use, distribute and modify this code under the
 * terms of the MIT license.
 *
 * You should have received a copy of the MIT license with
 * this file. If not, please write to: davidskuddis@web.de, or visit: https://opensource.org/license/mit/
 */

#include <cmath>
#include <limits>

#include <gtest/gtest.h>

#include "DMSA/DmsaSlam.h"
#include "TestUtilities.h"

using namespace dmsa;

namespace
{

const Eigen::Vector3d kRoomHalfSize(6.0, 4.0, 1.8);
constexpr double kScanPeriod = 0.1;
constexpr double kStart = 1000.0;

/// Smooth motion that starts at rest.
Pose truePose(double stamp)
{
    const double t = std::max(0.0, stamp - kStart - 1.0);
    const double s = t * t / (1.0 + t);
    return {expSo3({0.1 * std::sin(0.5 * s), 0.05 * std::sin(0.7 * s), 0.4 * std::sin(0.4 * s)}),
            {1.5 * std::sin(0.5 * s), 1.0 - std::cos(0.4 * s), 0.2 * std::sin(0.6 * s)}};
}

ImuSample trueImu(double stamp, const Eigen::Vector3d &gyroscopeBias)
{
    constexpr double h = 1e-4;
    const Pose before = truePose(stamp - h), now = truePose(stamp), after = truePose(stamp + h);
    ImuSample sample;
    sample.stamp = stamp;
    const Eigen::Vector3d acceleration =
        (after.translation - 2.0 * now.translation + before.translation) / (h * h);
    sample.acceleration = now.rotation.transpose() * (acceleration + Eigen::Vector3d(0.0, 0.0, 9.805));
    sample.angularVelocity = logSo3(before.rotation.transpose() * after.rotation) / (2.0 * h) + gyroscopeBias;
    return sample;
}

LidarScan simulateScan(double start, const Eigen::Vector3d &roomHalfSize = kRoomHalfSize)
{
    LidarScan scan;
    constexpr int kNumRings = 16;
    constexpr int kNumColumns = 600;
    for (int column = 0; column < kNumColumns; ++column)
    {
        const double stamp = start + kScanPeriod * column / kNumColumns;
        const Pose pose = truePose(stamp);
        const double azimuth = 2.0 * M_PI * column / kNumColumns;
        for (int ring = 0; ring < kNumRings; ++ring)
        {
            const double elevation = (-30.0 + 4.0 * ring) * M_PI / 180.0;
            const Eigen::Vector3d direction(std::cos(elevation) * std::cos(azimuth),
                                            std::cos(elevation) * std::sin(azimuth), std::sin(elevation));
            const double range =
                dmsa_test::castRayInRoom(pose.translation, pose.rotation * direction, roomHalfSize);
            scan.points.push_back({(range * direction).cast<float>(), ring, stamp});
        }
    }
    return scan;
}

Config testConfig()
{
    Config config;
    config.maxNumPointsPerScan = 1000;
    config.distNewKeyframe = 1.0;
    config.numThreads = 2;
    return config;
}

struct RunResult
{
    std::vector<StampedPose> trajectory;
    double maxError = 0.0;
    int numKeyframes = 0;
    Eigen::Vector3d gyroscopeBias;
};

RunResult runSimulation(const Config &config, int numScans, const Eigen::Vector3d &gyroscopeBias = Eigen::Vector3d::Zero())
{
    DmsaSlam slam(config);
    double imuStamp = kStart - 0.2;
    for (int i = 0; i < numScans; ++i)
    {
        const double scanStart = kStart + kScanPeriod * i;
        if (config.useImu)
            for (; imuStamp < scanStart + kScanPeriod; imuStamp += 0.005)
                slam.addImuMeasurement(trueImu(imuStamp, gyroscopeBias));
        slam.addScan(simulateScan(scanStart));
    }
    slam.finish();

    RunResult result;
    result.trajectory = slam.trajectory();
    result.numKeyframes = slam.map().size();
    result.gyroscopeBias = slam.gyroscopeBias();
    const Pose worldToTruth = truePose(result.trajectory.front().stamp) * result.trajectory.front().pose.inverse();
    for (const StampedPose &entry : result.trajectory)
        result.maxError = std::max(result.maxError, ((worldToTruth * entry.pose).translation -
                                                     truePose(entry.stamp).translation)
                                                        .norm());
    return result;
}

} // namespace

TEST(DmsaSlam, TracksSimulatedMotionWithImu)
{
    const Eigen::Vector3d bias(0.01, -0.02, 0.015);
    const RunResult result = runSimulation(testConfig(), 50, bias);
    EXPECT_EQ(result.trajectory.size(), 46u);
    EXPECT_LT(result.maxError, 0.03);
    EXPECT_GE(result.numKeyframes, 2);
    EXPECT_LT((result.gyroscopeBias - bias).norm(), 0.01);
}

TEST(DmsaSlam, TracksSimulatedMotionWithoutImu)
{
    Config config = testConfig();
    config.useImu = false;
    EXPECT_LT(runSimulation(config, 40).maxError, 0.05);
}

TEST(DmsaSlam, IsReproducible)
{
    Config config = testConfig();
    const RunResult first = runSimulation(config, 20);
    config.numThreads = 4;
    const RunResult second = runSimulation(config, 20);
    ASSERT_EQ(first.trajectory.size(), second.trajectory.size());
    for (std::size_t i = 0; i < first.trajectory.size(); ++i)
        EXPECT_EQ(first.trajectory[i].pose.translation, second.trajectory[i].pose.translation);
}

TEST(DmsaSlam, AlignsTheMapWithGravityIfTheImuStartsLate)
{
    // The sensor is tilted, the first IMU measurement is available after one second.
    const Eigen::Matrix3d tilt = expSo3({0.5, -0.3, 0.0});
    const Eigen::Vector3d bias(0.02, -0.01, 0.03);
    DmsaSlam slam(testConfig());
    double imuStamp = kStart + 1.0;
    for (int i = 0; i < 25; ++i)
    {
        const double scanStart = kStart + kScanPeriod * i;
        for (; imuStamp < scanStart + kScanPeriod; imuStamp += 0.005)
            slam.addImuMeasurement({imuStamp, tilt.transpose() * Eigen::Vector3d(0.0, 0.0, 9.805), bias});
        LidarScan scan;
        // sensor at rest, the measurements are rotated into the tilted frame
        const LidarScan levelScan = simulateScan(kStart);
        for (LidarPoint point : levelScan.points)
        {
            point.position = tilt.transpose().cast<float>() * point.position;
            point.stamp += scanStart - kStart;
            scan.points.push_back(point);
        }
        slam.addScan(scan);
    }
    slam.finish();
    const auto trajectory = slam.trajectory();
    ASSERT_GT(trajectory.size(), 5u);
    for (const StampedPose &entry : trajectory)
    {
        EXPECT_LT((entry.pose.rotation.row(2) - tilt.row(2)).norm(), 0.01);
        EXPECT_LT(entry.pose.translation.norm(), 0.02);
    }
    EXPECT_LT((slam.gyroscopeBias() - bias).norm(), 1e-3) << "static period after the first measurements";
}

TEST(DmsaSlam, ContinuesWithoutImuIfThereAreNoMeasurements)
{
    DmsaSlam slam(testConfig());
    for (int i = 0; i < 30; ++i)
        slam.addScan(simulateScan(kStart + kScanPeriod * i));
    slam.finish();
    EXPECT_GT(slam.trajectory().size(), 5u);
}

TEST(DmsaSlam, DoesNotMoveIfTheSurroundingsAreUnknown)
{
    // The sensor stands still. After a pause, the surroundings are completely different.
    DmsaSlam slam(testConfig());
    double imuStamp = kStart - 0.2;
    int numLostScans = 0;
    for (int i = 0; i < 20; ++i)
    {
        const bool isKnown = i < 9;
        const double scanStart = kStart + kScanPeriod * i + (isKnown ? 0.0 : 3.0);
        for (; imuStamp < scanStart + kScanPeriod; imuStamp += 0.005)
            slam.addImuMeasurement({imuStamp, {0.0, 0.0, 9.805}, Eigen::Vector3d::Zero()});
        LidarScan scan = simulateScan(kStart, isKnown ? kRoomHalfSize : Eigen::Vector3d(7.6, 5.6, 3.4));
        for (LidarPoint &point : scan.points)
            point.stamp += scanStart - kStart;
        const auto result = slam.addScan(scan);
        numLostScans += result && !result->isTracking ? 1 : 0;
    }
    slam.finish();
    EXPECT_GT(numLostScans, 0);
    for (const StampedPose &entry : slam.trajectory())
        EXPECT_LT(entry.pose.translation.norm(), 0.05) << entry.stamp - kStart;
}

TEST(DmsaSlam, OptimizesAllKeyframesAtTheEnd)
{
    Config config = testConfig();
    config.distNewKeyframe = 0.2;
    config.lastNKeyframesForOptim = 3;
    DmsaSlam slam(config);
    EXPECT_FALSE(slam.optimizeMap()) << "empty map";

    double imuStamp = kStart - 0.2;
    for (int i = 0; i < 50; ++i)
    {
        const double scanStart = kStart + kScanPeriod * i;
        for (; imuStamp < scanStart + kScanPeriod; imuStamp += 0.005)
            slam.addImuMeasurement(trueImu(imuStamp, Eigen::Vector3d::Zero()));
        slam.addScan(simulateScan(scanStart));
    }
    slam.finish();
    const auto error = [&slam]() {
        const auto trajectory = slam.trajectory();
        const Pose worldToTruth = truePose(trajectory.front().stamp) * trajectory.front().pose.inverse();
        double result = 0.0;
        for (const StampedPose &entry : trajectory)
            result = std::max(result, ((worldToTruth * entry.pose).translation - truePose(entry.stamp).translation).norm());
        return result;
    };
    ASSERT_GT(slam.map().size(), config.lastNKeyframesForOptim);
    const double errorBefore = error();
    EXPECT_TRUE(slam.optimizeMap());
    EXPECT_LT(error(), errorBefore + 0.005);
}

TEST(DmsaSlam, SurvivesInvalidInput)
{
    Config config = testConfig();
    config.useImu = false;
    DmsaSlam slam(config);
    LidarScan corrupt = simulateScan(kStart + 0.3);
    corrupt.points[0].position.setConstant(std::numeric_limits<float>::quiet_NaN());
    corrupt.points[1].position.setConstant(std::numeric_limits<float>::infinity());
    corrupt.points[2].stamp = 0.0;
    corrupt.points[3].stamp = std::numeric_limits<double>::quiet_NaN();

    EXPECT_FALSE(slam.finish().has_value());
    slam.addScan(LidarScan());
    for (int i = 0; i < 8; ++i)
        EXPECT_NO_THROW(slam.addScan(i == 3 ? corrupt : simulateScan(kStart + kScanPeriod * i)));
    slam.addScan(simulateScan(kStart + 500.0)); // gap
    EXPECT_NO_THROW(slam.finish());
    for (const StampedPose &entry : slam.trajectory())
        EXPECT_TRUE(entry.pose.translation.allFinite());
}

TEST(Config, RejectsInvalidParameters)
{
    EXPECT_NO_THROW(Config().validate());
    Config config;
    config.numControlPoses = 2;
    EXPECT_THROW(DmsaSlam{config}, std::invalid_argument);
    config = Config();
    config.sigmaAcc = 0.0;
    EXPECT_THROW(config.validate(), std::invalid_argument);
    config = Config();
    config.lidarToImu.rotation.setZero();
    EXPECT_THROW(config.validate(), std::invalid_argument);
}

TEST(ScanPreprocessor, LimitsTheNumberOfPoints)
{
    Config config;
    config.maxNumPointsPerScan = 500;
    const LidarScan scan = simulateScan(kStart);
    const LidarScan limited = ScanPreprocessor(config).process(scan);
    EXPECT_LE(limited.points.size(), 500u);
    EXPECT_GE(limited.points.size(), 490u);

    config.minDistanceDs = 30.0f;
    EXPECT_GT(ScanPreprocessor(config).process(scan).points.size(), 500u);
}

TEST(ScanPreprocessor, AdaptsTheGridSizeToTheEnvironment)
{
    Config config;
    config.maxNumPointsPerScan = 500;
    config.minGridSize = 0.15f;
    const auto gridSizeFor = [&config](const Eigen::Vector3d &roomHalfSize) {
        std::mt19937 generator(5);
        LidarScan scan;
        for (int i = 0; i < 20000; ++i)
        {
            const Eigen::Vector3d direction = dmsa_test::randomVector(generator, 1.0).normalized();
            const double range = dmsa_test::castRayInRoom(Eigen::Vector3d::Zero(), direction, roomHalfSize);
            scan.points.push_back({(range * direction).cast<float>(), i % 16, 10.0});
        }
        return ScanPreprocessor(config).process(scan).gridSize;
    };
    const Eigen::Vector3d staircase(0.5, 0.5, 1.0);
    EXPECT_FLOAT_EQ(gridSizeFor({10.0, 10.0, 3.0}), 0.4f);
    EXPECT_FLOAT_EQ(gridSizeFor(staircase), 0.15f);
    config.minGridSize = 0.05f;
    EXPECT_LT(gridSizeFor(staircase), 0.15f);
}

TEST(ScanPreprocessor, TransformsToImuFrameAndRemovesClosePoints)
{
    Config config;
    config.minDist = 1.0f;
    config.lidarToImu.translation = Eigen::Vector3d(0.0, 0.0, 5.0);
    ScanPreprocessor preprocessor(config);
    LidarScan scan;
    scan.points.push_back({{0.5f, 0.0f, 0.0f}, 1, 10.0});
    scan.points.push_back({{2.0f, 0.0f, 0.0f}, 2, 10.0});
    const LidarScan result = preprocessor.process(scan);
    ASSERT_EQ(result.points.size(), 1u);
    EXPECT_TRUE(result.points[0].position.isApprox(Eigen::Vector3f(2.0f, 0.0f, 5.0f)));
    EXPECT_EQ(result.points[0].ring, 2);
}
