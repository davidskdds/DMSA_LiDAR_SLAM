/* Copyright (C) 2024 David Skuddis - All Rights Reserved
 * You may use, distribute and modify this code under the
 * terms of the MIT license.
 *
 * You should have received a copy of the MIT license with
 * this file. If not, please write to: davidskuddis@web.de, or visit: https://opensource.org/license/mit/
 */

#include "PointCloudDecoder.h"

#include <cstdint>
#include <cstring>
#include <stdexcept>

#include <sensor_msgs/PointField.h>

namespace
{

constexpr double kNanoseconds = 1e-9;

/// Points of sensors without rings get consecutive artificial ring ids.
constexpr std::size_t kNumArtificialRings = 1000;

template <typename T>
double readAs(const std::uint8_t *data)
{
    T value;
    std::memcpy(&value, data, sizeof(T));
    return static_cast<double>(value);
}

using Reader = double (*)(const std::uint8_t *);

struct FieldAccess
{
    std::size_t offset = 0;
    Reader reader = nullptr;
    double operator()(const std::uint8_t *point) const { return reader(point + offset); }
};

FieldAccess makeFieldAccess(const sensor_msgs::PointField &field, std::size_t pointStep)
{
    using sensor_msgs::PointField;
    FieldAccess access;
    access.offset = field.offset;
    std::size_t size = 0;
    switch (field.datatype)
    {
    case PointField::INT8: access.reader = readAs<std::int8_t>; size = 1; break;
    case PointField::UINT8: access.reader = readAs<std::uint8_t>; size = 1; break;
    case PointField::INT16: access.reader = readAs<std::int16_t>; size = 2; break;
    case PointField::UINT16: access.reader = readAs<std::uint16_t>; size = 2; break;
    case PointField::INT32: access.reader = readAs<std::int32_t>; size = 4; break;
    case PointField::UINT32: access.reader = readAs<std::uint32_t>; size = 4; break;
    case PointField::FLOAT32: access.reader = readAs<float>; size = 4; break;
    case PointField::FLOAT64: access.reader = readAs<double>; size = 8; break;
    default: throw std::runtime_error("Point field '" + field.name + "' has an unknown data type");
    }
    if (access.offset + size > pointStep)
        throw std::runtime_error("Point field '" + field.name + "' exceeds the point size");
    return access;
}

/// Returns the first field with one of the names.
FieldAccess findField(const sensor_msgs::PointCloud2 &message, const std::vector<std::string> &names)
{
    for (const std::string &name : names)
        for (const sensor_msgs::PointField &field : message.fields)
            if (field.name == name)
                return makeFieldAccess(field, message.point_step);

    std::string available;
    for (const sensor_msgs::PointField &field : message.fields)
        available += " " + field.name;
    throw std::runtime_error("Point cloud has no field '" + names.front() + "', available fields:" + available +
                             ". Check the parameter 'sensor'.");
}

} // namespace

PointCloudDecoder::PointCloudDecoder(const std::string &sensor)
{
    if (sensor == "hesai" || sensor == "robosense")
    {
        stampType_ = StampType::Absolute;
        stampFields_ = {"timestamp"};
    }
    else if (sensor == "ouster")
    {
        stampType_ = StampType::Relative;
        stampFields_ = {"t"};
        stampScale_ = kNanoseconds;
    }
    else if (sensor == "velodyne")
    {
        stampType_ = StampType::Relative;
        stampFields_ = {"time"};
    }
    else if (sensor == "sick")
    {
        stampType_ = StampType::Relative;
        stampFields_ = {"ts"};
    }
    else if (sensor == "livoxXYZRTLT_s" || sensor == "livoxXYZRTLT_ns")
    {
        stampType_ = StampType::Absolute;
        stampFields_ = {"timestamp"};
        stampScale_ = sensor == "livoxXYZRTLT_ns" ? kNanoseconds : 1.0;
        hasRings_ = false;
    }
    else if (sensor == "livox_offset_time" || sensor == "livox_wei")
    {
        stampType_ = StampType::Relative;
        stampFields_ = {"offset_time", "t"};
        stampScale_ = kNanoseconds;
        hasRings_ = false;
    }
    else if (sensor == "unknown")
    {
        stampType_ = StampType::Interpolated;
        hasRings_ = false;
    }
    else
    {
        throw std::invalid_argument("Unsupported sensor type '" + sensor + "'");
    }
}

std::optional<dmsa::LidarScan> PointCloudDecoder::decode(const sensor_msgs::PointCloud2 &message)
{
    const double messageStamp = message.header.stamp.toSec();
    const std::optional<double> previousMessageStamp = previousMessageStamp_;
    previousMessageStamp_ = messageStamp;
    if (stampType_ == StampType::Interpolated && !previousMessageStamp)
        return std::nullopt;

    const std::size_t numPoints = static_cast<std::size_t>(message.width) * message.height;
    dmsa::LidarScan scan;
    if (numPoints == 0)
        return scan;
    if (message.is_bigendian)
        throw std::runtime_error("Big endian point clouds are not supported");
    if (message.data.size() < (message.height - 1) * static_cast<std::size_t>(message.row_step) +
                                  static_cast<std::size_t>(message.width) * message.point_step)
        throw std::runtime_error("Point cloud message contains less data than declared");

    const FieldAccess x = findField(message, {"x"});
    const FieldAccess y = findField(message, {"y"});
    const FieldAccess z = findField(message, {"z"});
    FieldAccess ring;
    FieldAccess stamp;
    if (hasRings_)
        ring = findField(message, {"ring"});
    if (stampType_ != StampType::Interpolated)
        stamp = findField(message, stampFields_);

    const double stampOffset = stampType_ == StampType::Absolute ? 0.0 : messageStamp;
    const double pointPeriod =
        previousMessageStamp ? (messageStamp - *previousMessageStamp) / static_cast<double>(numPoints) : 0.0;

    scan.points.resize(numPoints);
    for (std::size_t i = 0; i < numPoints; ++i)
    {
        const std::uint8_t *data =
            message.data.data() + (i / message.width) * message.row_step + (i % message.width) * message.point_step;
        dmsa::LidarPoint &point = scan.points[i];
        point.position = Eigen::Vector3d(x(data), y(data), z(data)).cast<float>();
        point.ring = static_cast<int>(hasRings_ ? static_cast<std::size_t>(ring(data)) : i % kNumArtificialRings);
        point.stamp = stampOffset + (stampType_ == StampType::Interpolated ? static_cast<double>(i) * pointPeriod
                                                                           : stampScale_ * stamp(data));
    }
    return scan;
}
