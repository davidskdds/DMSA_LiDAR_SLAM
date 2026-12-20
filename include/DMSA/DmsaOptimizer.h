/* Copyright (C) 2024 David Skuddis - All Rights Reserved
 * You may use, distribute and modify this code under the
 * terms of the MIT license.
 *
 * You should have received a copy of the MIT license with
 * this file. If not, please write to: davidskuddis@web.de, or visit: https://opensource.org/license/mit/
 */

#pragma once

#include <Eigen/Core>

#include "DMSA/OptimizationProblem.h"

namespace dmsa
{

struct OptimizerSettings
{
    int maxIterations = 15;
    int minPointSets = 30;       ///< the optimisation is not started or aborted with fewer sets
    double stepScale = 1.0;      ///< factor on the Levenberg-Marquardt step
    double maxStep = 0.05;       ///< limit for each parameter change between consecutive poses [rad], [m]
    double minStepNorm = 1e-5;   ///< stop if the step is smaller
    int maxDampingAttempts = 6;  ///< number of increased damping factors that are tested if a step is rejected
    double initialDamping = 1e-6; ///< relative to the mean diagonal element of the Hessian
};

enum class StopReason
{
    MaxIterations,
    SmallStep,
    NoImprovement,
    TooFewPointSets,
    NumericalFailure
};

const char *toString(StopReason reason);

struct OptimizationSummary
{
    StopReason stopReason = StopReason::MaxIterations;
    int numAcceptedSteps = 0;
    int numPointSets = 0;
    bool isUsable() const
    {
        return stopReason != StopReason::TooFewPointSets && stopReason != StopReason::NumericalFailure;
    }
};

/// Dense Multi Scan Adjustment: alternates between the estimation of Gaussians from the points in each voxel and a
/// damped Gauss-Newton step that minimises the Mahalanobis distances of the points to these Gaussians.
///
/// The poses of the problem are only changed by steps that reduce the cost. After a rejected step or a numerical
/// problem the last accepted poses are restored.
class DmsaOptimizer
{
public:
    explicit DmsaOptimizer(const OptimizerSettings &settings) : settings_(settings) {}

    OptimizationSummary optimize(OptimizationProblem &problem);

private:
    OptimizerSettings settings_;
    NormalEquations equations_;
    Eigen::MatrixXd dampedHessian_;
};

/// Applies an increment of the normal equations to the poses.
std::vector<Pose> applyIncrement(const std::vector<Pose> &poses, const Eigen::VectorXd &increment);

/// Largest absolute parameter change between consecutive poses that is caused by an increment.
double maxRelativeChange(const std::vector<Pose> &poses, const Eigen::VectorXd &increment);

/// Adds factor * squaredNorm(change between consecutive poses) to the Hessian. In contrast to a multiple of the
/// identity, poses without measurements keep their position relative to their neighbours.
void addRelativeDamping(const std::vector<Pose> &poses, double factor, Eigen::MatrixXd &hessian);

} // namespace dmsa
