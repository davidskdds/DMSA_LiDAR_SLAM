/* Copyright (C) 2024 David Skuddis - All Rights Reserved
 * You may use, distribute and modify this code under the
 * terms of the MIT license.
 *
 * You should have received a copy of the MIT license with
 * this file. If not, please write to: davidskuddis@web.de, or visit: https://opensource.org/license/mit/
 */

#pragma once

#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

namespace dmsa
{

/// Rigid transform that maps local coordinates into the parent (usually world) frame.
struct Pose
{
    Eigen::Matrix3d rotation = Eigen::Matrix3d::Identity();
    Eigen::Vector3d translation = Eigen::Vector3d::Zero();

    Pose() = default;
    Pose(const Eigen::Matrix3d &rotationIn, const Eigen::Vector3d &translationIn)
        : rotation(rotationIn), translation(translationIn) {}

    Eigen::Vector3d operator*(const Eigen::Vector3d &point) const { return rotation * point + translation; }

    Pose operator*(const Pose &other) const
    {
        return {rotation * other.rotation, rotation * other.translation + translation};
    }

    Pose inverse() const { return {rotation.transpose(), -(rotation.transpose() * translation)}; }
};

/// Skew-symmetric matrix [v]x with [v]x * w = v.cross(w).
Eigen::Matrix3d skew(const Eigen::Vector3d &vector);

/// Rotation matrix of an axis-angle vector (Rodrigues formula, stable for small angles).
Eigen::Matrix3d expSo3(const Eigen::Vector3d &axisAngle);

/// Axis-angle vector of a rotation matrix with an angle in [0, pi]. Stable for small angles and at pi.
Eigen::Vector3d logSo3(const Eigen::Matrix3d &rotation);

/// Right Jacobian of SO(3): Exp(v + d) ~ Exp(v) * Exp(Jr(v) * d).
Eigen::Matrix3d rightJacobianSo3(const Eigen::Vector3d &axisAngle);

/// Inverse of the right Jacobian of SO(3): Log(Exp(v) * Exp(d)) ~ v + JrInv(v) * d.
Eigen::Matrix3d rightJacobianInverseSo3(const Eigen::Vector3d &axisAngle);

/// Re-orthonormalises a rotation matrix that accumulated round-off errors.
Eigen::Matrix3d normalizeRotation(const Eigen::Matrix3d &rotation);

/// Interpolates on SO(3) and linearly in translation, ratio 0 returns a and ratio 1 returns b.
Pose interpolate(const Pose &a, const Pose &b, double ratio);

} // namespace dmsa
