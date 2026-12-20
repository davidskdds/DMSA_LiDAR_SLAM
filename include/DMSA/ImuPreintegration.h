/* Copyright (C) 2024 David Skuddis - All Rights Reserved
 * You may use, distribute and modify this code under the
 * terms of the MIT license.
 *
 * You should have received a copy of the MIT license with
 * this file. If not, please write to: davidskuddis@web.de, or visit: https://opensource.org/license/mit/
 */

#pragma once

#include <Eigen/Core>

#include "DMSA/Geometry.h"

namespace dmsa
{

using Matrix9d = Eigen::Matrix<double, 9, 9>;

/// IMU preintegration and covariance propagation according to "IMU Preintegration on Manifold for Efficient
/// Visual-Inertial Maximum-a-Posteriori Estimation" (Forster, Carlone, Dellaert, Scaramuzza), supplementary material.
/// The order of the error state is rotation, velocity, position.
/// https://rpg.ifi.uzh.ch/docs/RSS15_Forster.pdf
class ImuPreintegration
{
public:
    /// @param gyroscopeCovariance discrete noise covariance of the angular velocity per integration step
    /// @param accelerometerCovariance discrete noise covariance of the acceleration per integration step
    ImuPreintegration(const Eigen::Matrix3d &gyroscopeCovariance, const Eigen::Matrix3d &accelerometerCovariance)
        : gyroscopeCovariance_(gyroscopeCovariance), accelerometerCovariance_(accelerometerCovariance) {}

    /// Integrates bias-corrected measurements that are constant during the time step.
    void integrate(const Eigen::Vector3d &angularVelocity, const Eigen::Vector3d &acceleration, double timeStep);

    const Eigen::Matrix3d &deltaRotation() const { return deltaRotation_; }
    const Eigen::Vector3d &deltaVelocity() const { return deltaVelocity_; }
    const Eigen::Vector3d &deltaPosition() const { return deltaPosition_; }
    const Matrix9d &covariance() const { return covariance_; }
    double duration() const { return duration_; }

private:
    Eigen::Matrix3d gyroscopeCovariance_;
    Eigen::Matrix3d accelerometerCovariance_;

    Eigen::Matrix3d deltaRotation_ = Eigen::Matrix3d::Identity();
    Eigen::Vector3d deltaVelocity_ = Eigen::Vector3d::Zero();
    Eigen::Vector3d deltaPosition_ = Eigen::Vector3d::Zero();
    Matrix9d covariance_ = Matrix9d::Zero();
    double duration_ = 0.0;
};

} // namespace dmsa
