/* Copyright (C) 2024 David Skuddis - All Rights Reserved
 * You may use, distribute and modify this code under the
 * terms of the MIT license.
 *
 * You should have received a copy of the MIT license with
 * this file. If not, please write to: davidskuddis@web.de, or visit: https://opensource.org/license/mit/
 */

#include <cstring>

#include <gtest/gtest.h>
#include <sensor_msgs/PointField.h>

#include "PointCloudDecoder.h"

using sensor_msgs::PointField;

namespace
{

struct FieldDescription
{
    std::string name;
    std::uint32_t offset;
    std::uint8_t datatype;
};

sensor_msgs::PointCloud2 makeMessage(const std::vector<FieldDescription> &fields, std::uint32_t pointStep,
                                     std::uint32_t numPoints)
{
    sensor_msgs::PointCloud2 message;
    message.header.stamp.fromSec(100.0);
    message.width = numPoints;
    message.height = 1;
    message.point_step = pointStep;
    message.row_step = pointStep * numPoints;
    message.data.resize(message.row_step);
    for (const FieldDescription &description : fields)
    {
        PointField field;
        field.name = description.name;
        field.offset = description.offset;
        field.datatype = description.datatype;
        field.count = 1;
        message.fields.push_back(field);
    }
    return message;
}

template <typename T>
void write(sensor_msgs::PointCloud2 &message, std::size_t point, std::size_t offset, T value)
{
    std::memcpy(&message.data[point * message.point_step + offset], &value, sizeof(T));
}

} // namespace

TEST(PointCloudDecoder, ReadsHesaiWithAbsoluteStamps)
{
    auto message = makeMessage({{"x", 0, PointField::FLOAT32}, {"y", 4, PointField::FLOAT32},
                                {"z", 8, PointField::FLOAT32}, {"timestamp", 12, PointField::FLOAT64},
                                {"ring", 20, PointField::UINT16}}, 22, 2);
    write(message, 1, 0, 1.5f);
    write(message, 1, 8, -2.0f);
    write(message, 1, 12, 100.05);
    write(message, 1, 20, std::uint16_t{300});
    const auto scan = PointCloudDecoder("hesai").decode(message);
    ASSERT_TRUE(scan.has_value());
    ASSERT_EQ(scan->points.size(), 2u);
    EXPECT_FLOAT_EQ(scan->points[1].position.x(), 1.5f);
    EXPECT_FLOAT_EQ(scan->points[1].position.z(), -2.0f);
    EXPECT_DOUBLE_EQ(scan->points[1].stamp, 100.05);
    EXPECT_EQ(scan->points[1].ring, 300);
}

TEST(PointCloudDecoder, ReadsRelativeNanosecondsOfOusterAndLivox)
{
    for (const std::string sensor : {"ouster", "livox_offset_time", "livox_wei"})
    {
        auto message = makeMessage({{"x", 0, PointField::FLOAT32}, {"y", 4, PointField::FLOAT32},
                                    {"z", 8, PointField::FLOAT32}, {"t", 12, PointField::UINT32},
                                    {"ring", 16, PointField::UINT8}}, 17, 3);
        write(message, 2, 12, std::uint32_t{50000000});
        write(message, 2, 16, std::uint8_t{7});
        const auto scan = PointCloudDecoder(sensor).decode(message);
        ASSERT_TRUE(scan.has_value()) << sensor;
        EXPECT_NEAR(scan->points[2].stamp, 100.05, 1e-6) << sensor;
        EXPECT_EQ(scan->points[2].ring, sensor == "ouster" ? 7 : 2) << sensor;
    }
}

TEST(PointCloudDecoder, InterpolatesMissingStamps)
{
    auto message = makeMessage({{"x", 0, PointField::FLOAT32}, {"y", 4, PointField::FLOAT32},
                                {"z", 8, PointField::FLOAT32}}, 12, 4);
    PointCloudDecoder decoder("unknown");
    EXPECT_FALSE(decoder.decode(message).has_value());
    message.header.stamp.fromSec(100.2);
    const auto scan = decoder.decode(message);
    ASSERT_TRUE(scan.has_value());
    EXPECT_NEAR(scan->points[2].stamp, 100.3, 1e-6);
}

TEST(PointCloudDecoder, ReportsInvalidInput)
{
    EXPECT_THROW(PointCloudDecoder("not_a_sensor"), std::invalid_argument);
    auto message = makeMessage({{"x", 0, PointField::FLOAT32}, {"y", 4, PointField::FLOAT32},
                                {"z", 8, PointField::FLOAT32}}, 12, 4);
    EXPECT_THROW(PointCloudDecoder("ouster").decode(message), std::runtime_error);
    message.data.resize(20);
    PointCloudDecoder decoder("unknown");
    EXPECT_FALSE(decoder.decode(message).has_value());
    EXPECT_THROW(decoder.decode(message), std::runtime_error);
}

TEST(PointCloudDecoder, AcceptsEmptyClouds)
{
    const auto scan = PointCloudDecoder("hesai").decode(sensor_msgs::PointCloud2());
    ASSERT_TRUE(scan.has_value());
    EXPECT_TRUE(scan->points.empty());
}
