/* Copyright (C) 2024 David Skuddis - All Rights Reserved
 * You may use, distribute and modify this code under the
 * terms of the MIT license.
 *
 * You should have received a copy of the MIT license with
 * this file. If not, please write to: davidskuddis@web.de, or visit: https://opensource.org/license/mit/
 */

#pragma once

#include <vector>

#include "DMSA/PointSetStatistics.h"

namespace dmsa
{

/// Defines how points are grouped into voxels and how their distributions are estimated.
struct PointSetSettings
{
    std::vector<float> voxelSizes; ///< one set of voxels is created for each size [m]
    int minPointsPerSet = 6;
    GaussianSettings gaussian;
    int numThreads = 1;
};

} // namespace dmsa
