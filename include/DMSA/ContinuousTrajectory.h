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

#include "DMSA/BarycentricInterpolation.h"
#include "DMSA/Geometry.h"

namespace dmsa
{

/// Continuous trajectory that is defined by a small number of equally spaced control poses.
///
/// Translations are interpolated with barycentric rational interpolation, rotations with slerp between the two
/// neighbouring control poses.
class ContinuousTrajectory
{
public:
    /// Position between two control poses: segment is the index of the first one, ratio is in [0, 1].
    struct Segment
    {
        int index = 0;
        double ratio = 0.0;
    };

    /// @throws std::invalid_argument if the interval is empty or if there are less than three control poses
    ContinuousTrajectory(double startStamp, double endStamp, int numControlPoses);

    double startStamp() const { return startStamp_; }
    double endStamp() const { return startStamp_ + duration_; }
    double duration() const { return duration_; }

    int numControlPoses() const { return static_cast<int>(controlPoses_.size()); }
    double controlInterval() const { return duration_ / (numControlPoses() - 1); }
    double controlStamp(int controlPoseId) const { return startStamp_ + controlPoseId * controlInterval(); }

    const std::vector<Pose> &controlPoses() const { return controlPoses_; }
    void setControlPoses(const std::vector<Pose> &poses);
    void setControlPose(int controlPoseId, const Pose &pose) { controlPoses_[controlPoseId] = pose; }

    /// Stamps outside of the interval are clamped.
    Segment segmentAt(double stamp) const;
    Pose poseAt(double stamp) const;
    Eigen::Vector3d velocityAt(double stamp) const;

    /// Interpolation with respect to the time since the start stamp.
    const BarycentricInterpolation &translationInterpolation() const { return translationInterpolation_; }

private:
    double startStamp_;
    double duration_;
    std::vector<Pose> controlPoses_;
    BarycentricInterpolation translationInterpolation_;
};

} // namespace dmsa
