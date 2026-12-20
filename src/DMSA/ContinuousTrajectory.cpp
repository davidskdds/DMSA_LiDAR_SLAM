/* Copyright (C) 2024 David Skuddis - All Rights Reserved
 * You may use, distribute and modify this code under the
 * terms of the MIT license.
 *
 * You should have received a copy of the MIT license with
 * this file. If not, please write to: davidskuddis@web.de, or visit: https://opensource.org/license/mit/
 */

#include "DMSA/ContinuousTrajectory.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace dmsa
{

namespace
{
constexpr int kMinControlPoses = 3;
} // namespace

ContinuousTrajectory::ContinuousTrajectory(double startStamp, double endStamp, int numControlPoses)
    : startStamp_(startStamp), duration_(endStamp - startStamp)
{
    if (!(duration_ > 0.0) || !std::isfinite(duration_))
        throw std::invalid_argument("ContinuousTrajectory: end stamp must be greater than start stamp");
    if (numControlPoses < kMinControlPoses)
        throw std::invalid_argument("ContinuousTrajectory: at least three control poses are required");

    controlPoses_.resize(numControlPoses);
    translationInterpolation_ = BarycentricInterpolation(Eigen::VectorXd::LinSpaced(numControlPoses, 0.0, duration_));
}

void ContinuousTrajectory::setControlPoses(const std::vector<Pose> &poses)
{
    if (poses.size() != controlPoses_.size())
        throw std::invalid_argument("ContinuousTrajectory: number of control poses must not change");
    controlPoses_ = poses;
}

ContinuousTrajectory::Segment ContinuousTrajectory::segmentAt(double stamp) const
{
    const double position = std::clamp((stamp - startStamp_) / controlInterval(), 0.0, double(numControlPoses() - 1));
    Segment segment;
    segment.index = std::min(static_cast<int>(position), numControlPoses() - 2);
    segment.ratio = position - segment.index;
    return segment;
}

Pose ContinuousTrajectory::poseAt(double stamp) const
{
    const Segment segment = segmentAt(stamp);
    Pose result = interpolate(controlPoses_[segment.index], controlPoses_[segment.index + 1], segment.ratio);

    const Eigen::VectorXd weights =
        translationInterpolation_.valueWeights(std::clamp(stamp - startStamp_, 0.0, duration_));
    result.translation.setZero();
    for (int i = 0; i < numControlPoses(); ++i)
        result.translation += weights(i) * controlPoses_[i].translation;
    return result;
}

Eigen::Vector3d ContinuousTrajectory::velocityAt(double stamp) const
{
    const Eigen::VectorXd weights =
        translationInterpolation_.derivativeWeights(std::clamp(stamp - startStamp_, 0.0, duration_));
    Eigen::Vector3d velocity = Eigen::Vector3d::Zero();
    for (int i = 0; i < numControlPoses(); ++i)
        velocity += weights(i) * controlPoses_[i].translation;
    return velocity;
}

} // namespace dmsa
