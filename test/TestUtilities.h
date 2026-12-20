/* Copyright (C) 2024 David Skuddis - All Rights Reserved
 * You may use, distribute and modify this code under the
 * terms of the MIT license.
 *
 * You should have received a copy of the MIT license with
 * this file. If not, please write to: davidskuddis@web.de, or visit: https://opensource.org/license/mit/
 */

#pragma once

#include <random>
#include <vector>

#include <Eigen/Core>

#include "DMSA/DmsaOptimizer.h"
#include "DMSA/OptimizationProblem.h"

namespace dmsa_test
{

inline Eigen::Vector3d randomVector(std::mt19937 &generator, double scale)
{
    std::uniform_real_distribution<double> distribution(-scale, scale);
    const double x = distribution(generator);
    const double y = distribution(generator);
    return {x, y, distribution(generator)};
}

/// Numeric gradient of half the cost with the parametrisation of the normal equations.
inline Eigen::VectorXd numericGradient(dmsa::OptimizationProblem &problem, double increment = 1e-6)
{
    const std::vector<dmsa::Pose> poses = problem.poses();
    Eigen::VectorXd gradient(6 * (static_cast<Eigen::Index>(poses.size()) - 1));
    for (Eigen::Index i = 0; i < gradient.size(); ++i)
    {
        const Eigen::VectorXd step = increment * Eigen::VectorXd::Unit(gradient.size(), i);
        problem.setPoses(dmsa::applyIncrement(poses, step));
        const double upper = problem.cost();
        problem.setPoses(dmsa::applyIncrement(poses, -step));
        gradient(i) = 0.5 * (upper - problem.cost()) / (2.0 * increment);
    }
    problem.setPoses(poses);
    return gradient;
}

/// Points on the walls, the floor and the ceiling of a box shaped room. Returns the distance to the wall along a ray.
inline double castRayInRoom(const Eigen::Vector3d &origin, const Eigen::Vector3d &direction,
                            const Eigen::Vector3d &halfSize)
{
    double distance = 1e9;
    for (int axis = 0; axis < 3; ++axis)
        if (std::abs(direction(axis)) > 1e-9)
            distance = std::min(distance, ((direction(axis) > 0 ? halfSize(axis) : -halfSize(axis)) - origin(axis)) /
                                              direction(axis));
    return distance;
}

} // namespace dmsa_test
