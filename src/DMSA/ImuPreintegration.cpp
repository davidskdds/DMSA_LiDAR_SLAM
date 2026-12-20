/* Copyright (C) 2024 David Skuddis - All Rights Reserved
 * You may use, distribute and modify this code under the
 * terms of the MIT license.
 *
 * You should have received a copy of the MIT license with
 * this file. If not, please write to: davidskuddis@web.de, or visit: https://opensource.org/license/mit/
 */

#include "DMSA/ImuPreintegration.h"

namespace dmsa
{

void ImuPreintegration::integrate(const Eigen::Vector3d &angularVelocity, const Eigen::Vector3d &acceleration,
                                  double timeStep)
{
    const double squaredTimeStep = timeStep * timeStep;
    const Eigen::Vector3d rotationVector = timeStep * angularVelocity;
    const Eigen::Matrix3d rotationIncrement = expSo3(rotationVector);
    const Eigen::Matrix3d rotatedSkew = deltaRotation_ * skew(acceleration);

    Matrix9d transition = Matrix9d::Identity();
    transition.block<3, 3>(0, 0) = rotationIncrement.transpose();
    transition.block<3, 3>(3, 0) = -timeStep * rotatedSkew;
    transition.block<3, 3>(6, 0) = -0.5 * squaredTimeStep * rotatedSkew;
    transition.block<3, 3>(6, 3) = timeStep * Eigen::Matrix3d::Identity();

    Eigen::Matrix<double, 9, 3> gyroscopeInput = Eigen::Matrix<double, 9, 3>::Zero();
    gyroscopeInput.block<3, 3>(0, 0) = timeStep * rightJacobianSo3(rotationVector);

    Eigen::Matrix<double, 9, 3> accelerometerInput = Eigen::Matrix<double, 9, 3>::Zero();
    accelerometerInput.block<3, 3>(3, 0) = timeStep * deltaRotation_;
    accelerometerInput.block<3, 3>(6, 0) = 0.5 * squaredTimeStep * deltaRotation_;

    covariance_ = (transition * covariance_ * transition.transpose() +
                   gyroscopeInput * gyroscopeCovariance_ * gyroscopeInput.transpose() +
                   accelerometerInput * accelerometerCovariance_ * accelerometerInput.transpose())
                      .eval();

    // The orientation in the middle of the step makes the integration accurate to second order.
    const Eigen::Vector3d rotatedAcceleration = deltaRotation_ * expSo3(0.5 * rotationVector) * acceleration;
    deltaPosition_ += timeStep * deltaVelocity_ + 0.5 * squaredTimeStep * rotatedAcceleration;
    deltaVelocity_ += timeStep * rotatedAcceleration;
    deltaRotation_ = deltaRotation_ * rotationIncrement;
    duration_ += timeStep;
}

} // namespace dmsa
