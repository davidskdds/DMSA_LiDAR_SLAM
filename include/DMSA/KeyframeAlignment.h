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

#include "DMSA/DmsaOptimizer.h"
#include "DMSA/KeyframeMap.h"
#include "DMSA/KeyframeProblem.h"

namespace dmsa
{

struct KeyframeAlignmentSettings
{
    KeyframeProblemSettings problem; ///< the voxel sizes are relative to the smallest grid size of the keyframes
    OptimizerSettings optimizer;
};

/// Aligns the points of many keyframes with DMSA, also of those that are not used for tracking anymore. The first pose
/// is fixed. The odometry is replaced by the relative initial poses, so that previous corrections are not reverted.
/// @param initialPoses poses of consecutive keyframes, beginning with firstId
/// @return optimised poses or empty if the optimisation failed or there are too many keyframes
std::optional<std::vector<Pose>> alignKeyframes(const KeyframeMap &map, int firstId,
                                                const std::vector<Pose> &initialPoses,
                                                const KeyframeAlignmentSettings &settings);

} // namespace dmsa
