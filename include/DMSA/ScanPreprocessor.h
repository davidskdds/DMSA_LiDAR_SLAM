/* Copyright (C) 2024 David Skuddis - All Rights Reserved
 * You may use, distribute and modify this code under the
 * terms of the MIT license.
 *
 * You should have received a copy of the MIT license with
 * this file. If not, please write to: davidskuddis@web.de, or visit: https://opensource.org/license/mit/
 */

#pragma once

#include <random>

#include "DMSA/Config.h"
#include "DMSA/PointTypes.h"
#include "DMSA/VoxelGrid.h"

namespace dmsa
{

/// Removes invalid points, reduces the number of points and transforms them to the IMU frame.
class ScanPreprocessor
{
public:
    explicit ScanPreprocessor(const Config &config);

    /// @return filtered scan, is empty if there are no valid points
    LidarScan process(const LidarScan &rawScan);

private:
    Config config_;
    std::mt19937 randomGenerator_;
    VoxelGrouper grouper_;
};

} // namespace dmsa
