/* Copyright (C) 2024 David Skuddis - All Rights Reserved
 * You may use, distribute and modify this code under the
 * terms of the MIT license.
 *
 * You should have received a copy of the MIT license with
 * this file. If not, please write to: davidskuddis@web.de, or visit: https://opensource.org/license/mit/
 */

#include <cmath>
#include <vector>

#include <boost/math/interpolators/barycentric_rational.hpp>
#include <gtest/gtest.h>

#include "DMSA/BarycentricInterpolation.h"
#include "DMSA/ContinuousTrajectory.h"

using namespace dmsa;

TEST(BarycentricInterpolation, MatchesBoostForIrregularNodes)
{
    const std::vector<double> nodes = {0.0, 0.1, 0.25, 0.3, 0.45, 0.5};
    const std::vector<double> values = {1.0, -2.0, 0.5, 3.0, 2.0, -1.0};
    const boost::math::barycentric_rational<double> reference(nodes.data(), values.data(), nodes.size(), 2);

    const Eigen::Map<const Eigen::VectorXd> nodeVector(nodes.data(), 6);
    const Eigen::Map<const Eigen::VectorXd> valueVector(values.data(), 6);
    const BarycentricInterpolation interpolation(nodeVector, 2);

    for (double t = 0.0; t <= 0.5; t += 0.0137)
    {
        EXPECT_NEAR(interpolation.valueWeights(t).dot(valueVector), reference(t), 1e-9) << t;
        EXPECT_NEAR(interpolation.derivativeWeights(t).dot(valueVector), reference.prime(t), 1e-6) << t;
    }
}

TEST(BarycentricInterpolation, ReproducesNodeValuesAndParabolas)
{
    const Eigen::VectorXd nodes = Eigen::VectorXd::LinSpaced(6, 0.0, 0.5);
    const BarycentricInterpolation interpolation(nodes);
    const Eigen::VectorXd values = (3.0 * nodes.array().square() - 2.0 * nodes.array() + 1.0).matrix();

    for (int i = 0; i < 6; ++i)
    {
        EXPECT_NEAR(interpolation.valueWeights(nodes(i)).dot(values), values(i), 1e-12);
        EXPECT_NEAR(interpolation.derivativeWeights(nodes(i)).dot(values), 6.0 * nodes(i) - 2.0, 1e-9);
    }
    EXPECT_NEAR(interpolation.valueWeights(0.123).dot(values), 3.0 * 0.123 * 0.123 - 0.246 + 1.0, 1e-12);
}

TEST(BarycentricInterpolation, RejectsInvalidNodes)
{
    EXPECT_THROW(BarycentricInterpolation(Eigen::Vector3d(0.0, 1.0, 1.0)), std::invalid_argument);
    EXPECT_THROW(BarycentricInterpolation(Eigen::VectorXd::Zero(1)), std::invalid_argument);
}

TEST(ContinuousTrajectory, SegmentsAreClampedToTheInterval)
{
    const ContinuousTrajectory trajectory(10.0, 10.5, 6);
    EXPECT_EQ(trajectory.segmentAt(9.0).index, 0);
    EXPECT_DOUBLE_EQ(trajectory.segmentAt(9.0).ratio, 0.0);
    EXPECT_EQ(trajectory.segmentAt(11.0).index, 4);
    EXPECT_DOUBLE_EQ(trajectory.segmentAt(11.0).ratio, 1.0);
    EXPECT_EQ(trajectory.segmentAt(10.25).index, 2);
    EXPECT_NEAR(trajectory.segmentAt(10.25).ratio, 0.5, 1e-9);
}

TEST(ContinuousTrajectory, ConstantMotionIsInterpolatedExactly)
{
    ContinuousTrajectory trajectory(0.0, 0.5, 6);
    const Eigen::Vector3d velocity(1.0, -2.0, 0.3);
    const Eigen::Vector3d angularVelocity(0.2, 0.5, -1.0);
    for (int i = 0; i < 6; ++i)
    {
        const double t = trajectory.controlStamp(i);
        trajectory.setControlPose(i, Pose(expSo3(t * angularVelocity), t * velocity));
    }
    const Pose pose = trajectory.poseAt(0.237);
    EXPECT_TRUE(pose.translation.isApprox(0.237 * velocity, 1e-10));
    EXPECT_TRUE(pose.rotation.isApprox(expSo3(0.237 * angularVelocity), 1e-10));
    EXPECT_TRUE(trajectory.velocityAt(0.1).isApprox(velocity, 1e-9));
}

TEST(ContinuousTrajectory, RejectsEmptyInterval)
{
    EXPECT_THROW(ContinuousTrajectory(1.0, 1.0, 6), std::invalid_argument);
    EXPECT_THROW(ContinuousTrajectory(0.0, 1.0, 2), std::invalid_argument);
}
