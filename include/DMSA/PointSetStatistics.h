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

/// Number, sum and sum of outer products of a set of points.
///
/// These moments are sufficient to evaluate the adjustment error of a rigidly moving group of points. The costs of an
/// evaluation do not depend on the number of points in the group.
struct PointMoments
{
    double count = 0.0;
    Eigen::Vector3d sum = Eigen::Vector3d::Zero();
    Eigen::Matrix3d outerSum = Eigen::Matrix3d::Zero();

    void add(const Eigen::Vector3d &point)
    {
        count += 1.0;
        sum += point;
        outerSum.noalias() += point * point.transpose();
    }

    void add(const PointMoments &other)
    {
        count += other.count;
        sum += other.sum;
        outerSum += other.outerSum;
    }

    /// Moments of the same points after the transformation x -> rotation * x + translation.
    PointMoments transformed(const Eigen::Matrix3d &rotation, const Eigen::Vector3d &translation) const
    {
        PointMoments result;
        const Eigen::Vector3d rotatedSum = rotation * sum;
        const Eigen::Matrix3d mixed = rotatedSum * translation.transpose();
        result.count = count;
        result.sum = rotatedSum + count * translation;
        result.outerSum = rotation * outerSum * rotation.transpose() + mixed + mixed.transpose() +
                          count * translation * translation.transpose();
        return result;
    }

    /// Sum of (x - mean) * (x - mean)^T.
    Eigen::Matrix3d scatter() const { return outerSum - sum * sum.transpose() / count; }
};

/// Gaussian that describes the points of one voxel.
struct PointSetGaussian
{
    Eigen::Matrix3d information = Eigen::Matrix3d::Identity();
    double weight = 1.0;

    /// Weighted sum of the squared Mahalanobis distances between the points and their mean.
    double cost(const PointMoments &moments) const
    {
        return weight * information.cwiseProduct(moments.scatter()).sum();
    }
};

struct GaussianSettings
{
    /// Lower limit for the standard deviation along each principal axis [m].
    double minStandardDeviation = 0.01;
    /// Exponent of the planarity (in [0, 1]) in the set weight, 0 disables the weighting.
    double planarityExponent = 0.0;
};

/// Estimates information matrix and unnormalised weight from the moments of at least two points.
PointSetGaussian makeGaussian(const PointMoments &moments, const GaussianSettings &settings);

} // namespace dmsa
