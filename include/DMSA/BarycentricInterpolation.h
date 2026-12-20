/* Copyright (C) 2024 David Skuddis - All Rights Reserved
 * You may use, distribute and modify this code under the
 * terms of the MIT license.
 *
 * You should have received a copy of the MIT license with
 * this file. If not, please write to: davidskuddis@web.de, or visit: https://opensource.org/license/mit/
 */

#pragma once

#include <Eigen/Core>

namespace dmsa
{

/// Floater-Hormann barycentric rational interpolation with fixed nodes.
///
/// The interpolant is linear in the node values. The weights therefore only depend on the node positions and can
/// be computed once per trajectory: value(t) = weights(t).dot(nodeValues).
class BarycentricInterpolation
{
public:
    BarycentricInterpolation() = default;

    /// @param nodes strictly increasing node positions, at least two
    /// @param order approximation order, is limited to numNodes - 1
    explicit BarycentricInterpolation(const Eigen::VectorXd &nodes, int order = 2);

    int numNodes() const { return static_cast<int>(nodes_.size()); }
    const Eigen::VectorXd &nodes() const { return nodes_; }

    /// Weight of each node value for the interpolated value at the given position.
    Eigen::VectorXd valueWeights(double position) const;

    /// Weight of each node value for the first derivative at the given position.
    Eigen::VectorXd derivativeWeights(double position) const;

private:
    /// Index of the node that coincides with the position or -1.
    int findCoincidentNode(double position) const;

    Eigen::VectorXd nodes_;
    Eigen::VectorXd barycentricWeights_;
    double coincidenceTolerance_ = 0.0;
};

} // namespace dmsa
