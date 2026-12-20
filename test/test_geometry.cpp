/* Copyright (C) 2024 David Skuddis - All Rights Reserved
 * You may use, distribute and modify this code under the
 * terms of the MIT license.
 *
 * You should have received a copy of the MIT license with
 * this file. If not, please write to: davidskuddis@web.de, or visit: https://opensource.org/license/mit/
 */

#include <cmath>

#include <gtest/gtest.h>

#include "DMSA/Geometry.h"
#include "TestUtilities.h"

using namespace dmsa;

TEST(Geometry, ExpMatchesEigenForAllMagnitudes)
{
    for (const double angle : {0.0, 1e-12, 1e-6, 0.99e-4, 1.01e-4, 0.1, 1.0, 3.0, 3.14159})
    {
        const Eigen::Vector3d axis = Eigen::Vector3d(1.0, -2.0, 0.5).normalized();
        const Eigen::Matrix3d expected = Eigen::AngleAxisd(angle, axis).toRotationMatrix();
        EXPECT_TRUE(expSo3(angle * axis).isApprox(expected, 1e-12)) << angle;
    }
}

TEST(Geometry, LogInvertsExp)
{
    for (const double angle : {0.0, 1e-12, 1e-6, 1e-4, 0.1, 1.0, 3.0, M_PI - 1e-6, M_PI - 1e-10})
    {
        const Eigen::Vector3d vector = angle * Eigen::Vector3d(0.3, 0.9, -0.7).normalized();
        EXPECT_LT((logSo3(expSo3(vector)) - vector).norm(), 1e-8) << angle;
    }
}

TEST(Geometry, LogHandlesHalfTurn)
{
    // The matrix logarithm returns zero here.
    const Eigen::Matrix3d rotation = Eigen::Vector3d(1.0, -1.0, -1.0).asDiagonal();
    EXPECT_NEAR(logSo3(rotation).norm(), M_PI, 1e-12);
    EXPECT_TRUE(expSo3(logSo3(rotation)).isApprox(rotation, 1e-12));
}

TEST(Geometry, RightJacobianMatchesNumericDerivative)
{
    for (const double angle : {1e-6, 0.99e-4, 1.01e-4, 0.5, 2.5})
    {
        const Eigen::Vector3d vector = angle * Eigen::Vector3d(0.3, 0.9, -0.7).normalized();
        const Eigen::Vector3d increment(2e-6, -1e-6, 3e-6);
        const Eigen::Vector3d expected = logSo3(expSo3(vector).transpose() * expSo3(vector + increment));
        EXPECT_LT((rightJacobianSo3(vector) * increment - expected).norm(), 1e-10) << angle;
        EXPECT_TRUE((rightJacobianSo3(vector) * rightJacobianInverseSo3(vector)).isIdentity(1e-9)) << angle;
    }
}

TEST(Geometry, PoseInverseAndComposition)
{
    const Pose a(expSo3({0.1, 0.2, -0.4}), {1.0, 2.0, 3.0});
    const Pose b(expSo3({-0.7, 0.1, 0.3}), {-4.0, 0.5, 1.0});
    const Eigen::Vector3d point(0.3, -0.2, 5.0);
    EXPECT_TRUE(((a * b) * point).isApprox(a * (b * point), 1e-12));
    EXPECT_TRUE((a.inverse() * (a * point)).isApprox(point, 1e-12));
}

TEST(Geometry, InterpolationIsExactAtTheEndsAndHalvesTheRotation)
{
    const Pose a(expSo3({0.0, 0.0, 0.2}), {0.0, 0.0, 0.0});
    const Pose b(expSo3({0.0, 0.0, 1.0}), {2.0, 0.0, 0.0});
    EXPECT_TRUE(interpolate(a, b, 0.0).rotation.isApprox(a.rotation, 1e-12));
    EXPECT_TRUE(interpolate(a, b, 1.0).rotation.isApprox(b.rotation, 1e-12));
    EXPECT_NEAR(logSo3(interpolate(a, b, 0.5).rotation).z(), 0.6, 1e-12);
    EXPECT_NEAR(interpolate(a, b, 0.5).translation.x(), 1.0, 1e-12);
}
