/* Copyright (C) 2024 David Skuddis - All Rights Reserved
 * You may use, distribute and modify this code under the
 * terms of the MIT license.
 *
 * You should have received a copy of the MIT license with
 * this file. If not, please write to: davidskuddis@web.de, or visit: https://opensource.org/license/mit/
 */

#include "DMSA/TrajectoryLog.h"

#include <fstream>
#include <iomanip>
#include <stdexcept>

namespace dmsa
{

std::vector<StampedPose> TrajectoryLog::worldPoses(const KeyframeMap &map) const
{
    std::vector<StampedPose> result;
    result.reserve(entries_.size());
    for (const Entry &entry : entries_)
        result.push_back({entry.stamp, map.at(entry.keyframeId).pose * entry.relativePose});
    return result;
}

void writeTumFile(const std::string &fileName, const std::vector<StampedPose> &poses)
{
    std::ofstream file(fileName);
    file << std::fixed << std::setprecision(6);
    for (const StampedPose &entry : poses)
    {
        const Eigen::Vector3d &position = entry.pose.translation;
        const Eigen::Quaterniond rotation(entry.pose.rotation);
        file << entry.stamp << ' ' << position.x() << ' ' << position.y() << ' ' << position.z() << ' ' << rotation.x()
             << ' ' << rotation.y() << ' ' << rotation.z() << ' ' << rotation.w() << '\n';
    }
    file.flush();
    if (!file)
        throw std::runtime_error("Failed to write poses to " + fileName);
}

} // namespace dmsa
