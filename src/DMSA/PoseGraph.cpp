/* Copyright (C) 2024 David Skuddis - All Rights Reserved
 * You may use, distribute and modify this code under the
 * terms of the MIT license.
 *
 * You should have received a copy of the MIT license with
 * this file. If not, please write to: davidskuddis@web.de, or visit: https://opensource.org/license/mit/
 */

#include "DMSA/PoseGraph.h"

#include <cmath>
#include <stdexcept>

#include <Eigen/Sparse>
#include <Eigen/SparseCholesky>

namespace dmsa
{

namespace
{

using Vector6d = Eigen::Matrix<double, 6, 1>;
using Matrix6d = Eigen::Matrix<double, 6, 6>;

/// Errors of rotation and translation divided by their standard deviations.
Vector6d edgeError(const PoseGraphEdge &edge, const std::vector<Pose> &poses)
{
    const Pose relative =
        poses[static_cast<std::size_t>(edge.from)].inverse() * poses[static_cast<std::size_t>(edge.to)];
    Vector6d error;
    error << logSo3(edge.measurement.rotation.transpose() * relative.rotation) / edge.rotationDeviation,
        (relative.translation - edge.measurement.translation) / edge.translationDeviation;
    return error;
}

} // namespace

double poseGraphCost(const std::vector<PoseGraphEdge> &edges, const std::vector<Pose> &poses)
{
    double cost = 0.0;
    for (const PoseGraphEdge &edge : edges)
        cost += edgeError(edge, poses).squaredNorm();
    return cost;
}

bool optimizePoseGraph(const std::vector<PoseGraphEdge> &edges, std::vector<Pose> &poses, int maxIterations)
{
    constexpr double kMinStepNorm = 1e-8;
    constexpr double kMaxDamping = 1e6;

    const int numPoses = static_cast<int>(poses.size());
    for (const PoseGraphEdge &edge : edges)
        if (edge.from < 0 || edge.to < 0 || edge.from >= numPoses || edge.to >= numPoses || edge.from == edge.to)
            throw std::invalid_argument("Pose graph edge with invalid node");
    if (numPoses < 2 || edges.empty())
        return true;

    const Eigen::Index numParameters = 6 * (static_cast<Eigen::Index>(numPoses) - 1);
    std::vector<Pose> current = poses;
    double cost = poseGraphCost(edges, current);
    double damping = 1e-9;

    for (int iteration = 0; iteration < maxIterations; ++iteration)
    {
        Eigen::VectorXd gradient = Eigen::VectorXd::Zero(numParameters);
        std::vector<Eigen::Triplet<double>> triplets;
        triplets.reserve(144 * edges.size());

        for (const PoseGraphEdge &edge : edges)
        {
            // The parametrisation is the same as in NormalEquations: R <- Exp(omega) * R, t <- t + v.
            const Pose &from = current[static_cast<std::size_t>(edge.from)];
            const Pose &to = current[static_cast<std::size_t>(edge.to)];
            const Vector6d error = edgeError(edge, current);
            const Eigen::Vector3d rotationError = edge.rotationDeviation * error.head<3>();
            const Eigen::Matrix3d fromTransposed = from.rotation.transpose();

            const Eigen::Matrix3d rotationJacobian =
                rightJacobianInverseSo3(rotationError) * to.rotation.transpose() / edge.rotationDeviation;
            const Eigen::Matrix3d translationJacobian = fromTransposed / edge.translationDeviation;
            Matrix6d jacobianFrom = Matrix6d::Zero();
            jacobianFrom.topLeftCorner<3, 3>() = -rotationJacobian;
            jacobianFrom.bottomLeftCorner<3, 3>() = translationJacobian * skew(to.translation - from.translation);
            jacobianFrom.bottomRightCorner<3, 3>() = -translationJacobian;
            Matrix6d jacobianTo = Matrix6d::Zero();
            jacobianTo.topLeftCorner<3, 3>() = rotationJacobian;
            jacobianTo.bottomRightCorner<3, 3>() = translationJacobian;

            const int nodes[2] = {edge.from, edge.to};
            const Matrix6d *jacobians[2] = {&jacobianFrom, &jacobianTo};
            for (int a = 0; a < 2; ++a)
            {
                if (nodes[a] == 0)
                    continue;
                const Eigen::Index row = 6 * (nodes[a] - 1);
                gradient.segment<6>(row) += jacobians[a]->transpose() * error;
                for (int b = 0; b < 2; ++b)
                {
                    if (nodes[b] == 0)
                        continue;
                    const Eigen::Index column = 6 * (nodes[b] - 1);
                    const Matrix6d block = jacobians[a]->transpose() * *jacobians[b];
                    for (int i = 0; i < 6; ++i)
                        for (int j = 0; j < 6; ++j)
                            triplets.emplace_back(static_cast<int>(row + i), static_cast<int>(column + j), block(i, j));
                }
            }
        }
        Eigen::SparseMatrix<double> hessian(numParameters, numParameters);
        hessian.setFromTriplets(triplets.begin(), triplets.end());
        const double meanDiagonal = hessian.diagonal().mean();

        bool isImproved = false;
        double stepNorm = 0.0;
        while (!isImproved && damping < kMaxDamping)
        {
            Eigen::SparseMatrix<double> dampedHessian = hessian;
            for (Eigen::Index i = 0; i < numParameters; ++i)
                dampedHessian.coeffRef(i, i) += damping * meanDiagonal;
            const Eigen::SimplicialLDLT<Eigen::SparseMatrix<double>> solver(dampedHessian);
            const Eigen::VectorXd step = solver.info() == Eigen::Success
                                             ? Eigen::VectorXd(-solver.solve(gradient))
                                             : Eigen::VectorXd::Constant(numParameters, std::nan(""));
            if (step.allFinite())
            {
                std::vector<Pose> candidate = current;
                for (int i = 1; i < numPoses; ++i)
                {
                    Pose &pose = candidate[static_cast<std::size_t>(i)];
                    const Eigen::Index index = 6 * (i - 1);
                    pose.rotation = normalizeRotation(expSo3(step.segment<3>(index)) * pose.rotation);
                    pose.translation += step.segment<3>(index + 3);
                }
                const double newCost = poseGraphCost(edges, candidate);
                if (newCost <= cost)
                {
                    current = std::move(candidate);
                    cost = newCost;
                    stepNorm = step.norm();
                    isImproved = true;
                    damping = std::max(1e-12, 0.1 * damping);
                    continue;
                }
            }
            damping *= 10.0;
        }
        if (!isImproved || stepNorm < kMinStepNorm)
            break;
    }

    for (const Pose &pose : current)
        if (!pose.rotation.allFinite() || !pose.translation.allFinite())
            return false;
    poses = std::move(current);
    return true;
}

} // namespace dmsa
