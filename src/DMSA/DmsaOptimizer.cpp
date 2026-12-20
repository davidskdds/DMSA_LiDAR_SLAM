/* Copyright (C) 2024 David Skuddis - All Rights Reserved
 * You may use, distribute and modify this code under the
 * terms of the MIT license.
 *
 * You should have received a copy of the MIT license with
 * this file. If not, please write to: davidskuddis@web.de, or visit: https://opensource.org/license/mit/
 */

#include "DMSA/DmsaOptimizer.h"

#include <algorithm>
#include <cmath>

#include <Eigen/Cholesky>

namespace dmsa
{

namespace
{

using Vector6d = Eigen::Matrix<double, 6, 1>;
using Matrix6d = Eigen::Matrix<double, 6, 6>;

constexpr double kMinDamping = 1e-9;
constexpr double kDampingDecrease = 0.2;
constexpr double kDampingIncrease = 20.0;

Vector6d parametersOf(const Eigen::VectorXd &increment, std::size_t poseId)
{
    if (poseId == 0)
        return Vector6d::Zero();
    return increment.segment<6>(NormalEquations::parameterIndex(static_cast<int>(poseId)));
}

/// Jacobian of the relative change (rotation, translation) with respect to the parameters of the previous pose.
Matrix6d previousPoseJacobian(const Pose &previous, const Pose &current)
{
    Matrix6d jacobian = -Matrix6d::Identity();
    jacobian.block<3, 3>(3, 0) = skew(current.translation - previous.translation);
    return jacobian;
}

} // namespace

const char *toString(StopReason reason)
{
    switch (reason)
    {
    case StopReason::MaxIterations: return "maximum number of iterations";
    case StopReason::SmallStep: return "small step";
    case StopReason::NoImprovement: return "no improvement";
    case StopReason::TooFewPointSets: return "too few point sets";
    case StopReason::NumericalFailure: return "numerical failure";
    }
    return "unknown";
}

std::vector<Pose> applyIncrement(const std::vector<Pose> &poses, const Eigen::VectorXd &increment)
{
    std::vector<Pose> result = poses;
    for (std::size_t i = 1; i < poses.size(); ++i)
    {
        const Vector6d parameters = parametersOf(increment, i);
        result[i].rotation = normalizeRotation(expSo3(parameters.head<3>()) * poses[i].rotation);
        result[i].translation += parameters.tail<3>();
    }
    return result;
}

double maxRelativeChange(const std::vector<Pose> &poses, const Eigen::VectorXd &increment)
{
    double maximum = 0.0;
    for (std::size_t i = 1; i < poses.size(); ++i)
    {
        const Vector6d change = parametersOf(increment, i) +
                                previousPoseJacobian(poses[i - 1], poses[i]) * parametersOf(increment, i - 1);
        maximum = std::max(maximum, change.cwiseAbs().maxCoeff());
    }
    return maximum;
}

void addRelativeDamping(const std::vector<Pose> &poses, double factor, Eigen::MatrixXd &hessian)
{
    for (std::size_t i = 1; i < poses.size(); ++i)
    {
        const Eigen::Index current = NormalEquations::parameterIndex(static_cast<int>(i));
        hessian.diagonal().segment<6>(current).array() += factor;
        if (i == 1)
            continue;

        const Eigen::Index previous = current - 6;
        const Matrix6d jacobian = previousPoseJacobian(poses[i - 1], poses[i]);
        hessian.block<6, 6>(previous, previous) += factor * jacobian.transpose() * jacobian;
        hessian.block<6, 6>(current, previous) += factor * jacobian;
    }
}

OptimizationSummary DmsaOptimizer::optimize(OptimizationProblem &problem)
{
    OptimizationSummary summary;
    if (problem.poses().size() < 2)
    {
        summary.stopReason = StopReason::TooFewPointSets;
        return summary;
    }

    double damping = settings_.initialDamping;

    for (int iteration = 0; iteration < settings_.maxIterations; ++iteration)
    {
        summary.numPointSets = problem.buildPointSets();
        if (summary.numPointSets < settings_.minPointSets)
        {
            summary.stopReason = StopReason::TooFewPointSets;
            return summary;
        }

        const std::vector<Pose> acceptedPoses = problem.poses();
        const double initialCost = problem.cost();

        equations_.reset(static_cast<int>(acceptedPoses.size()));
        problem.linearize(equations_);
        if (!std::isfinite(initialCost) || !equations_.gradient.allFinite())
        {
            summary.stopReason = StopReason::NumericalFailure;
            return summary;
        }
        const double diagonalMean = std::max(equations_.hessian.diagonal().mean(), 1e-12);

        bool isAccepted = false;
        double stepNorm = 0.0;
        for (int attempt = 0; attempt < settings_.maxDampingAttempts && !isAccepted; ++attempt)
        {
            dampedHessian_ = equations_.hessian;
            addRelativeDamping(acceptedPoses, damping * diagonalMean, dampedHessian_);

            const Eigen::LLT<Eigen::Ref<Eigen::MatrixXd>> decomposition(dampedHessian_);
            if (decomposition.info() == Eigen::Success)
            {
                Eigen::VectorXd step = -settings_.stepScale * decomposition.solve(equations_.gradient);
                if (step.allFinite())
                {
                    const double largestChange = maxRelativeChange(acceptedPoses, step);
                    if (largestChange > settings_.maxStep)
                        step *= settings_.maxStep / largestChange;
                    stepNorm = step.norm();

                    problem.setPoses(applyIncrement(acceptedPoses, step));
                    isAccepted = problem.cost() < initialCost;
                }
            }
            damping = isAccepted ? std::max(kMinDamping, damping * kDampingDecrease) : damping * kDampingIncrease;
        }

        if (!isAccepted)
        {
            problem.setPoses(acceptedPoses);
            summary.stopReason = StopReason::NoImprovement;
            return summary;
        }

        ++summary.numAcceptedSteps;
        if (stepNorm < settings_.minStepNorm)
        {
            summary.stopReason = StopReason::SmallStep;
            return summary;
        }
    }

    summary.stopReason = StopReason::MaxIterations;
    return summary;
}

} // namespace dmsa
