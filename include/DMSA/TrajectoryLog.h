/* Copyright (C) 2024 David Skuddis - All Rights Reserved
 * You may use, distribute and modify this code under the
 * terms of the MIT license.
 *
 * You should have received a copy of the MIT license with
 * this file. If not, please write to: davidskuddis@web.de, or visit: https://opensource.org/license/mit/
 */

#pragma once

#include <string>
#include <vector>

#include "DMSA/Geometry.h"
#include "DMSA/KeyframeMap.h"

namespace dmsa
{

struct StampedPose
{
    double stamp = 0.0;
    Pose pose;
};

/// Records the poses of all scans relative to keyframes. Scans benefit this way from later map optimisations.
class TrajectoryLog
{
public:
    void add(double stamp, int keyframeId, const Pose &relativePose) { entries_.push_back({stamp, keyframeId, relativePose}); }
    std::size_t size() const { return entries_.size(); }

    /// Poses in the world frame according to the current state of the map.
    std::vector<StampedPose> worldPoses(const KeyframeMap &map) const;

private:
    struct Entry
    {
        double stamp;
        int keyframeId;
        Pose relativePose;
    };
    std::vector<Entry> entries_;
};

/// Writes poses in TUM format (stamp x y z qx qy qz qw).
/// @throws std::runtime_error if the file cannot be written
void writeTumFile(const std::string &fileName, const std::vector<StampedPose> &poses);

} // namespace dmsa
