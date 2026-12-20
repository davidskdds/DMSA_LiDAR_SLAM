/* Copyright (C) 2024 David Skuddis - All Rights Reserved
 * You may use, distribute and modify this code under the
 * terms of the MIT license.
 *
 * You should have received a copy of the MIT license with
 * this file. If not, please write to: davidskuddis@web.de, or visit: https://opensource.org/license/mit/
 */

#include "DMSA/Geometry.h"

#include <cmath>

namespace dmsa
{

namespace
{
// Below this angle the series expansions are exact to double precision.
constexpr double kSmallAngle = 1e-4;
} // namespace

Eigen::Matrix3d skew(const Eigen::Vector3d &vector)
{
    Eigen::Matrix3d result;
    result << 0.0, -vector.z(), vector.y(),
        vector.z(), 0.0, -vector.x(),
        -vector.y(), vector.x(), 0.0;
    return result;
}

Eigen::Matrix3d expSo3(const Eigen::Vector3d &axisAngle)
{
    const double squaredAngle = axisAngle.squaredNorm();
    const double angle = std::sqrt(squaredAngle);

    double sinFactor = 1.0; // sin(angle) / angle
    double cosFactor = 0.5; // (1 - cos(angle)) / angle^2
    if (angle < kSmallAngle)
    {
        sinFactor = 1.0 - squaredAngle / 6.0;
        cosFactor = 0.5 - squaredAngle / 24.0;
    }
    else
    {
        const double sinHalf = std::sin(0.5 * angle);
        sinFactor = std::sin(angle) / angle;
        cosFactor = 2.0 * sinHalf * sinHalf / squaredAngle;
    }

    const Eigen::Matrix3d cross = skew(axisAngle);
    return Eigen::Matrix3d::Identity() + sinFactor * cross + cosFactor * cross * cross;
}

Eigen::Vector3d logSo3(const Eigen::Matrix3d &rotation)
{
    // The quaternion representation is well conditioned on the whole group, also for angles close to pi.
    Eigen::Quaterniond quaternion(rotation);
    if (quaternion.w() < 0.0)
        quaternion.coeffs() = -quaternion.coeffs();

    const double vectorNorm = quaternion.vec().norm();
    if (vectorNorm < kSmallAngle)
    {
        const double ratio = vectorNorm / quaternion.w();
        return (2.0 / quaternion.w()) * (1.0 - ratio * ratio / 3.0) * quaternion.vec();
    }
    return (2.0 * std::atan2(vectorNorm, quaternion.w()) / vectorNorm) * quaternion.vec();
}

Eigen::Matrix3d rightJacobianSo3(const Eigen::Vector3d &axisAngle)
{
    const double squaredAngle = axisAngle.squaredNorm();
    const double angle = std::sqrt(squaredAngle);

    double linearFactor = 0.5 - squaredAngle / 24.0;
    double quadraticFactor = 1.0 / 6.0 - squaredAngle / 120.0;
    if (angle >= kSmallAngle)
    {
        const double sinHalf = std::sin(0.5 * angle);
        linearFactor = 2.0 * sinHalf * sinHalf / squaredAngle;
        quadraticFactor = (angle - std::sin(angle)) / (squaredAngle * angle);
    }

    const Eigen::Matrix3d cross = skew(axisAngle);
    return Eigen::Matrix3d::Identity() - linearFactor * cross + quadraticFactor * cross * cross;
}

Eigen::Matrix3d rightJacobianInverseSo3(const Eigen::Vector3d &axisAngle)
{
    const double squaredAngle = axisAngle.squaredNorm();
    const double angle = std::sqrt(squaredAngle);

    double quadraticFactor = 1.0 / 12.0 + squaredAngle / 720.0;
    if (angle >= kSmallAngle)
        quadraticFactor = (1.0 - 0.5 * angle / std::tan(0.5 * angle)) / squaredAngle;

    const Eigen::Matrix3d cross = skew(axisAngle);
    return Eigen::Matrix3d::Identity() + 0.5 * cross + quadraticFactor * cross * cross;
}

Eigen::Matrix3d normalizeRotation(const Eigen::Matrix3d &rotation)
{
    return Eigen::Quaterniond(rotation).normalized().toRotationMatrix();
}

Pose interpolate(const Pose &a, const Pose &b, double ratio)
{
    const Eigen::Vector3d relativeRotation = logSo3(a.rotation.transpose() * b.rotation);
    return {a.rotation * expSo3(ratio * relativeRotation), a.translation + ratio * (b.translation - a.translation)};
}

} // namespace dmsa
