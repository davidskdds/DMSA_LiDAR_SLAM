/* Copyright (C) 2024 David Skuddis - All Rights Reserved
 * You may use, distribute and modify this code under the
 * terms of the MIT license.
 *
 * You should have received a copy of the MIT license with
 * this file. If not, please write to: davidskuddis@web.de, or visit: https://opensource.org/license/mit/
 */

#include "DMSA/BarycentricInterpolation.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace dmsa
{

BarycentricInterpolation::BarycentricInterpolation(const Eigen::VectorXd &nodes, int order) : nodes_(nodes)
{
    const int count = static_cast<int>(nodes.size());
    if (count < 2 || order < 0)
        throw std::invalid_argument("BarycentricInterpolation requires at least two nodes and a non-negative order");
    for (int i = 1; i < count; ++i)
        if (!(nodes(i) > nodes(i - 1)))
            throw std::invalid_argument("BarycentricInterpolation nodes must be strictly increasing");

    order = std::min(order, count - 1);
    coincidenceTolerance_ = 1e-9 * (nodes(count - 1) - nodes(0)) / (count - 1);

    barycentricWeights_.resize(count);
    for (int k = 0; k < count; ++k)
    {
        double sum = 0.0;
        for (int first = std::max(0, k - order); first <= std::min(k, count - 1 - order); ++first)
        {
            double product = 1.0;
            for (int j = first; j <= first + order; ++j)
                if (j != k)
                    product /= std::abs(nodes(k) - nodes(j));
            sum += product;
        }
        barycentricWeights_(k) = (k % 2 == 0) ? sum : -sum;
    }
}

int BarycentricInterpolation::findCoincidentNode(double position) const
{
    for (int i = 0; i < numNodes(); ++i)
        if (std::abs(position - nodes_(i)) <= coincidenceTolerance_)
            return i;
    return -1;
}

Eigen::VectorXd BarycentricInterpolation::valueWeights(double position) const
{
    const int coincidentNode = findCoincidentNode(position);
    if (coincidentNode >= 0)
        return Eigen::VectorXd::Unit(numNodes(), coincidentNode);

    const Eigen::VectorXd weights = (barycentricWeights_.array() / (position - nodes_.array())).matrix();
    return weights / weights.sum();
}

Eigen::VectorXd BarycentricInterpolation::derivativeWeights(double position) const
{
    const int coincidentNode = findCoincidentNode(position);
    if (coincidentNode >= 0)
    {
        // Row of the differentiation matrix. Rows sum up to zero because constants have no derivative.
        Eigen::VectorXd derivative = Eigen::VectorXd::Zero(numNodes());
        for (int i = 0; i < numNodes(); ++i)
            if (i != coincidentNode)
                derivative(i) = barycentricWeights_(i) / barycentricWeights_(coincidentNode) /
                                (nodes_(coincidentNode) - nodes_(i));
        derivative(coincidentNode) = -derivative.sum();
        return derivative;
    }

    // Quotient rule for l_i = (w_i / (t - t_i)) / sum_j (w_j / (t - t_j)).
    const Eigen::ArrayXd difference = position - nodes_.array();
    const Eigen::ArrayXd numerator = barycentricWeights_.array() / difference;
    const Eigen::ArrayXd numeratorDerivative = -numerator / difference;
    const double denominator = numerator.sum();
    const double denominatorDerivative = numeratorDerivative.sum();
    return ((numeratorDerivative - numerator * (denominatorDerivative / denominator)) / denominator).matrix();
}

} // namespace dmsa
