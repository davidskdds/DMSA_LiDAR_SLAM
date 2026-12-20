/* Copyright (C) 2024 David Skuddis - All Rights Reserved
 * You may use, distribute and modify this code under the
 * terms of the MIT license.
 *
 * You should have received a copy of the MIT license with
 * this file. If not, please write to: davidskuddis@web.de, or visit: https://opensource.org/license/mit/
 */

#include "DMSA/KeyframeAlignment.h"

#include <algorithm>
#include <iostream>
#include <limits>

namespace dmsa
{

namespace
{

/// The memory and time for the optimisation increase with the square and the cube of the number of keyframes.
constexpr std::size_t kMaxNumKeyframes = 2000;

} // namespace

std::optional<std::vector<Pose>> alignKeyframes(const KeyframeMap &map, int firstId,
                                                const std::vector<Pose> &initialPoses,
                                                const KeyframeAlignmentSettings &settings)
{
    if (initialPoses.size() < 2)
        return std::nullopt;
    if (initialPoses.size() > kMaxNumKeyframes)
    {
        std::cerr << "[dmsa] " << initialPoses.size() << " keyframes are too many for a joint optimisation, the maximum is "
                  << kMaxNumKeyframes << '\n';
        return std::nullopt;
    }

    std::vector<Keyframe> keyframes;
    keyframes.reserve(initialPoses.size());
    float gridSize = std::numeric_limits<float>::max();
    for (std::size_t i = 0; i < initialPoses.size(); ++i)
    {
        keyframes.push_back(map.at(firstId + static_cast<int>(i)));
        Keyframe &keyframe = keyframes.back();
        keyframe.pose = initialPoses[i];
        if (i > 0)
            keyframe.odometryFromPrevious = initialPoses[i - 1].inverse() * initialPoses[i];
        gridSize = std::min(gridSize, keyframe.gridSize);
    }
    std::vector<const Keyframe *> pointers;
    for (const Keyframe &keyframe : keyframes)
        pointers.push_back(&keyframe);

    KeyframeProblemSettings problemSettings = settings.problem;
    for (float &voxelSize : problemSettings.pointSets.voxelSizes)
        voxelSize *= gridSize;
    KeyframeProblem problem(pointers, problemSettings);
    if (!DmsaOptimizer(settings.optimizer).optimize(problem).isUsable())
        return std::nullopt;
    return problem.worldPoses();
}

} // namespace dmsa
