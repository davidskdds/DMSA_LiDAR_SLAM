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

#include "DMSA/Geometry.h"

namespace dmsa
{

/// Normal equations H * x = -gradient of a pose optimisation.
///
/// Each pose except the first one, which defines the gauge, has six parameters: a rotation vector omega and a
/// translation v, both expressed in the world frame. They are applied as R <- Exp(omega) * R and t <- t + v.
struct NormalEquations
{
    Eigen::MatrixXd hessian; ///< only the lower triangle is valid
    Eigen::VectorXd gradient;

    void reset(int numPoses)
    {
        const Eigen::Index size = 6 * (numPoses - 1);
        hessian.setZero(size, size);
        gradient.setZero(size);
    }

    /// Index of the first parameter of a pose, negative for the fixed first pose.
    static Eigen::Index parameterIndex(int poseId) { return 6 * static_cast<Eigen::Index>(poseId - 1); }
};

/// Cost function of a set of poses that can be minimised with the DmsaOptimizer.
class OptimizationProblem
{
public:
    virtual ~OptimizationProblem() = default;

    virtual const std::vector<Pose> &poses() const = 0;

    /// Updates the poses and all quantities that depend on them.
    virtual void setPoses(const std::vector<Pose> &poses) = 0;

    /// Creates the Gaussians at the current poses. They are constant until the next call.
    /// @return number of created point sets
    virtual int buildPointSets() = 0;

    /// Sum of all squared errors at the current poses.
    virtual double cost() const = 0;

    /// Adds Gauss-Newton Hessian and gradient of half the cost at the current poses.
    virtual void linearize(NormalEquations &equations) const = 0;
};

} // namespace dmsa
