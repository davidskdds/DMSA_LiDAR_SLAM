/* Copyright (C) 2024 David Skuddis - All Rights Reserved
 * You may use, distribute and modify this code under the
 * terms of the MIT license.
 *
 * You should have received a copy of the MIT license with
 * this file. If not, please write to: davidskuddis@web.de, or visit: https://opensource.org/license/mit/
 */

#pragma once

#include <optional>
#include <vector>

#include "DMSA/KeyframeAlignment.h"
#include "DMSA/KeyframeMap.h"
#include "DMSA/PoseGraph.h"

namespace dmsa
{

struct LoopClosureSettings
{
    double searchRadius = 5.0;  ///< maximum distance to the candidate keyframe [m]
    int minKeyframeGap = 10;    ///< minimum difference between the ids of the latest and the candidate keyframe
    double minOverlap = 0.6;    ///< required overlap after the registration
    double maxRelativeDrift = 0.03; ///< corrections that are larger than this ratio of the travelled distance ...
    double minAllowedDrift = 0.5;   ///< ... and larger than this distance are implausible [m]
    int numThreads = 1;

    /// Optimise all keyframes of the loop with DMSA after the pose graph.
    bool optimizeKeyframes = false;
    KeyframeAlignmentSettings keyframeAlignment;
};

/// Detects that the sensor returned to a part of the map that is not considered by the keyframe optimisation anymore,
/// and distributes the accumulated drift over all keyframes.
class LoopClosure
{
public:
    explicit LoopClosure(const LoopClosureSettings &settings) : settings_(settings) {}

    /// Searches a loop between the latest keyframe and older ones.
    /// @param oldestLinkedId oldest keyframe that is already registered to the latest keyframe
    /// @return corrected poses of all keyframes or empty if no reliable loop was found
    std::optional<std::vector<Pose>> detectAndOptimize(const KeyframeMap &map, int oldestLinkedId);

    int numLoops() const { return static_cast<int>(loops_.size()); }

private:
    std::optional<PoseGraphEdge> registerLatestKeyframe(const KeyframeMap &map, int candidateId) const;
    /// Aligns the points of all keyframes of the loop. The poses are not changed if the result contradicts the loop.
    /// @param poses result of the pose graph for all keyframes
    void alignLoop(const KeyframeMap &map, const PoseGraphEdge &loop, std::vector<Pose> &poses) const;

    LoopClosureSettings settings_;
    std::vector<PoseGraphEdge> loops_;
};

} // namespace dmsa
