/* Copyright (C) 2024 David Skuddis - All Rights Reserved
 * You may use, distribute and modify this code under the
 * terms of the MIT license.
 *
 * You should have received a copy of the MIT license with
 * this file. If not, please write to: davidskuddis@web.de, or visit: https://opensource.org/license/mit/
 */

#pragma once

#include <optional>
#include <string>

#include <sensor_msgs/PointCloud2.h>

#include "DMSA/PointTypes.h"

/// Converts sensor_msgs::PointCloud2 messages of different LiDAR drivers.
///
/// Fields are accessed by name and with the data type that is declared in the message.
class PointCloudDecoder
{
public:
    /// @throws std::invalid_argument if the sensor type is not supported
    explicit PointCloudDecoder(const std::string &sensor);

    /// @return empty for the first message of sensors without point stamps, because the scan duration is unknown yet
    /// @throws std::runtime_error if a required field is missing or the message is inconsistent
    std::optional<dmsa::LidarScan> decode(const sensor_msgs::PointCloud2 &message);

private:
    enum class StampType
    {
        Absolute,   ///< absolute time
        Relative,   ///< relative to the stamp of the message
        Interpolated ///< no stamps, points are assumed to be equally distributed over the scan duration
    };

    StampType stampType_ = StampType::Absolute;
    std::vector<std::string> stampFields_; ///< possible names
    double stampScale_ = 1.0;              ///< conversion to seconds
    bool hasRings_ = true;                 ///< sensors with irregular scan patterns have no meaningful rings
    std::optional<double> previousMessageStamp_;
};
