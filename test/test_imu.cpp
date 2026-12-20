/* Copyright (C) 2024 David Skuddis - All Rights Reserved
 * You may use, distribute and modify this code under the
 * terms of the MIT license.
 *
 * You should have received a copy of the MIT license with
 * this file. If not, please write to: davidskuddis@web.de, or visit: https://opensource.org/license/mit/
 */

#include <random>

#include <gtest/gtest.h>

#include "DMSA/ImuBuffer.h"
#include "DMSA/ImuPreintegration.h"

using namespace dmsa;

TEST(ImuBuffer, InterpolatesLinearlyBetweenMeasurements)
{
    ImuBuffer buffer;
    buffer.add({1.0, {0.0, 0.0, 9.0}, {0.0, 0.0, 0.0}});
    buffer.add({1.1, {1.0, 0.0, 10.0}, {0.0, 2.0, 0.0}});
    const auto sample = buffer.interpolate(1.025, 0.1);
    ASSERT_TRUE(sample.has_value());
    EXPECT_TRUE(sample->acceleration.isApprox(Eigen::Vector3d(0.25, 0.0, 9.25), 1e-9));
    EXPECT_TRUE(sample->angularVelocity.isApprox(Eigen::Vector3d(0.0, 0.5, 0.0), 1e-9));
}

TEST(ImuBuffer, ReportsMissingMeasurements)
{
    ImuBuffer buffer;
    EXPECT_FALSE(buffer.interpolate(0.0, 0.1).has_value());
    buffer.add({1.0, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero()});
    buffer.add({3.0, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero()});
    EXPECT_TRUE(buffer.interpolate(0.95, 0.1).has_value());
    EXPECT_FALSE(buffer.interpolate(0.8, 0.1).has_value());
    EXPECT_FALSE(buffer.interpolate(2.0, 0.1).has_value());
    EXPECT_FALSE(buffer.interpolate(3.2, 0.1).has_value());
}

TEST(ImuBuffer, RejectsInvalidMeasurementsAndLimitsItsSize)
{
    ImuBuffer buffer(3);
    for (int i = 0; i < 5; ++i)
        EXPECT_TRUE(buffer.add({double(i), Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero()}));
    EXPECT_EQ(buffer.size(), 3u);
    EXPECT_DOUBLE_EQ(buffer.oldest().stamp, 2.0);
    EXPECT_FALSE(buffer.add({4.0, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero()}));
    EXPECT_FALSE(buffer.add({5.0, Eigen::Vector3d::Constant(std::nan("")), Eigen::Vector3d::Zero()}));
    EXPECT_DOUBLE_EQ(buffer.medianSamplePeriod(), 1.0);
}

TEST(ImuBuffer, GapsDoNotChangeTheSamplePeriod)
{
    ImuBuffer buffer;
    for (int i = 0; i < 200; ++i)
        buffer.add({0.01 * i + (i < 100 ? 0.0 : 500.0), Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero()});
    EXPECT_NEAR(buffer.medianSamplePeriod(), 0.01, 1e-6);
}

TEST(ImuBuffer, RecoversFromCorruptStampsAndJumps)
{
    ImuBuffer buffer;
    const auto add = [&buffer](double stamp) {
        return buffer.add({stamp, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero()});
    };
    for (int i = 0; i < 10; ++i)
        add(100.0 + 0.01 * i);

    // single stamps from the future and from the past
    add(9000.0);
    EXPECT_FALSE(add(100.10));
    EXPECT_TRUE(add(100.11));
    EXPECT_EQ(buffer.size(), 12u);
    EXPECT_DOUBLE_EQ(buffer.latest().stamp, 100.11);
    EXPECT_FALSE(add(0.0));
    EXPECT_TRUE(add(100.12));
    EXPECT_EQ(buffer.size(), 13u);

    // an earlier recording follows
    for (int i = 0; i < 10; ++i)
        add(50.0 + 0.01 * i);
    EXPECT_EQ(buffer.size(), 10u);
    EXPECT_DOUBLE_EQ(buffer.oldest().stamp, 50.0);
}

TEST(ImuPreintegration, ConstantAccelerationAndRotation)
{
    ImuPreintegration preintegration(1e-6 * Eigen::Matrix3d::Identity(), 1e-4 * Eigen::Matrix3d::Identity());
    const Eigen::Vector3d acceleration(1.0, 2.0, -3.0);
    for (int i = 0; i < 1000; ++i)
        preintegration.integrate(Eigen::Vector3d::Zero(), acceleration, 1e-3);
    EXPECT_NEAR(preintegration.duration(), 1.0, 1e-9);
    EXPECT_TRUE(preintegration.deltaVelocity().isApprox(acceleration, 1e-9));
    EXPECT_TRUE(preintegration.deltaPosition().isApprox(0.5 * acceleration, 1e-9));

    ImuPreintegration rotation(1e-6 * Eigen::Matrix3d::Identity(), 1e-4 * Eigen::Matrix3d::Identity());
    const Eigen::Vector3d angularVelocity(0.3, -0.5, 1.0);
    for (int i = 0; i < 1000; ++i)
        rotation.integrate(angularVelocity, acceleration, 1e-3);
    EXPECT_TRUE(rotation.deltaRotation().isApprox(expSo3(angularVelocity), 1e-9));
}

TEST(ImuPreintegration, CovarianceMatchesMonteCarloSimulation)
{
    const double sigmaGyroscope = 0.5;
    const double sigmaAccelerometer = 2.0;
    const double timeStep = 0.005;
    const int numSteps = 60;
    const Eigen::Vector3d angularVelocity(1.0, -2.0, 3.0);
    const Eigen::Vector3d acceleration(1.0, 9.0, -3.0);
    const Eigen::Matrix3d gyroscopeCovariance = sigmaGyroscope * sigmaGyroscope * Eigen::Matrix3d::Identity();
    const Eigen::Matrix3d accelerometerCovariance =
        sigmaAccelerometer * sigmaAccelerometer * Eigen::Matrix3d::Identity();

    ImuPreintegration reference(gyroscopeCovariance, accelerometerCovariance);
    for (int i = 0; i < numSteps; ++i)
        reference.integrate(angularVelocity, acceleration, timeStep);

    std::mt19937 generator(5);
    std::normal_distribution<double> normal;
    const auto noise = [&](double sigma) {
        return Eigen::Vector3d(sigma * normal(generator), sigma * normal(generator), sigma * normal(generator));
    };
    const int numRuns = 4000;
    Matrix9d covariance = Matrix9d::Zero();
    for (int run = 0; run < numRuns; ++run)
    {
        ImuPreintegration sample(gyroscopeCovariance, accelerometerCovariance);
        for (int i = 0; i < numSteps; ++i)
            sample.integrate(angularVelocity + noise(sigmaGyroscope), acceleration + noise(sigmaAccelerometer),
                             timeStep);
        Eigen::Matrix<double, 9, 1> error;
        error << logSo3(reference.deltaRotation().transpose() * sample.deltaRotation()),
            sample.deltaVelocity() - reference.deltaVelocity(), sample.deltaPosition() - reference.deltaPosition();
        covariance += error * error.transpose() / numRuns;
    }
    EXPECT_LT((covariance - reference.covariance()).norm(), 0.08 * reference.covariance().norm());
    EXPECT_LT((covariance - reference.covariance()).topLeftCorner(3, 3).norm(),
              0.08 * reference.covariance().topLeftCorner(3, 3).norm());
}
