/* Copyright (C) 2024 David Skuddis - All Rights Reserved
 * You may use, distribute and modify this code under the
 * terms of the MIT license.
 *
 * You should have received a copy of the MIT license with
 * this file. If not, please write to: davidskuddis@web.de, or visit: https://opensource.org/license/mit/
 */

#include "DMSA/PointSetStatistics.h"

#include <algorithm>
#include <cmath>

#include <Eigen/Eigenvalues>

namespace dmsa
{

PointSetGaussian makeGaussian(const PointMoments &moments, const GaussianSettings &settings)
{
    const Eigen::Matrix3d covariance = moments.scatter() / (moments.count - 1.0);
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(covariance);
    const Eigen::Vector3d eigenvalues = solver.eigenvalues(); // ascending

    const double minVariance = settings.minStandardDeviation * settings.minStandardDeviation;
    const Eigen::Vector3d inverseVariances = eigenvalues.cwiseMax(minVariance).cwiseInverse();

    PointSetGaussian result;
    result.information = solver.eigenvectors() * inverseVariances.asDiagonal() * solver.eigenvectors().transpose();
    // Sets shall have the same influence independent of their number of points.
    result.weight = 1.0 / moments.count;

    if (settings.planarityExponent > 0.0)
    {
        const Eigen::Vector3d deviations = eigenvalues.cwiseMax(minVariance).cwiseSqrt();
        const double planarity = std::clamp((deviations(1) - deviations(0)) / deviations(2), 0.0, 1.0);
        result.weight *= std::max(1e-3, std::pow(planarity, settings.planarityExponent));
    }
    return result;
}

} // namespace dmsa
