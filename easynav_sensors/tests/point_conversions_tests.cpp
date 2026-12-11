// Copyright 2025 Intelligent Robotics Lab
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <cmath>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

#include "gtest/gtest.h"

#include "crom/sensor_msgs/msg/point_field.hpp"

#include "easynav_sensors/types/PointPerception.hpp"

using crom::sensor_msgs::msg::PointCloud2;
using crom::sensor_msgs::msg::PointField;

namespace
{

pcl::PointCloud<pcl::PointXYZ> cloud_of(const std::vector<std::array<float, 3>> & points)
{
  pcl::PointCloud<pcl::PointXYZ> cloud;
  for (const auto & p : points) {
    cloud.points.emplace_back(p[0], p[1], p[2]);
  }
  cloud.width = static_cast<std::uint32_t>(cloud.points.size());
  cloud.height = 1;
  return cloud;
}

// A cloud message with the fields it is told, each a float32 unless a datatype is given.
PointCloud2 message_with(
  const std::vector<std::pair<std::string, std::uint32_t>> & fields, std::uint32_t point_step,
  std::uint32_t width, std::uint32_t height = 1)
{
  PointCloud2 msg;
  for (const auto & [name, offset] : fields) {
    PointField field;
    field.name = name;
    field.offset = offset;
    field.datatype = PointField::FLOAT32;
    field.count = 1;
    msg.fields.push_back(field);
  }
  msg.point_step = point_step;
  msg.width = width;
  msg.height = height;
  msg.row_step = point_step * width;
  msg.data.assign(static_cast<std::size_t>(msg.row_step) * height, 0);
  return msg;
}

void put(PointCloud2 & msg, std::size_t point, std::uint32_t offset, float value)
{
  std::memcpy(&msg.data[point * msg.point_step + offset], &value, sizeof(float));
}

std::string refusal(const PointCloud2 & msg)
{
  pcl::PointCloud<pcl::PointXYZ> cloud;
  try {
    easynav::convert(msg, cloud);
  } catch (const std::runtime_error & e) {
    return e.what();
  }
  return "";
}

}  // namespace

TEST(PointConversionsTest, AScanBecomesPointsInItsPlane)
{
  crom::sensor_msgs::msg::LaserScan scan;
  scan.header.frame_id = "laser";
  scan.angle_min = 0.0f;
  scan.angle_increment = static_cast<float>(std::acos(-1.0) / 2.0);
  scan.range_min = 0.1f;
  scan.range_max = 10.0f;
  const float inf = std::numeric_limits<float>::infinity();
  const float nan = std::numeric_limits<float>::quiet_NaN();
  scan.ranges = {1.0f, 2.0f, 0.05f, 11.0f, inf, nan, 0.1f, 10.0f};
  pcl::PointCloud<pcl::PointXYZ> cloud;
  easynav::convert(scan, cloud);
  // One point per ray, so that each keeps its place.
  ASSERT_EQ(cloud.points.size(), 8u);
  EXPECT_EQ(cloud.header.frame_id, "laser");
  EXPECT_NEAR(cloud.points[0].x, 1.0f, 1e-6);
  EXPECT_NEAR(cloud.points[0].y, 0.0f, 1e-6);
  EXPECT_NEAR(cloud.points[1].x, 0.0f, 1e-6);
  EXPECT_NEAR(cloud.points[1].y, 2.0f, 1e-6);
  EXPECT_FLOAT_EQ(cloud.points[1].z, 0.0f);
  // Out of range, infinite or not a number: no point there.
  for (const std::size_t i : {2u, 3u, 4u, 5u}) {
    EXPECT_TRUE(std::isnan(cloud.points[i].x)) << i;
  }
  // The limits themselves are in range.
  EXPECT_FALSE(std::isnan(cloud.points[6].x));
  EXPECT_FALSE(std::isnan(cloud.points[7].x));
  // An empty scan, and one converted into a cloud that already had points.
  scan.ranges.clear();
  easynav::convert(scan, cloud);
  EXPECT_TRUE(cloud.points.empty());
}

TEST(PointConversionsTest, PointsToAMessageAndBack)
{
  const auto cloud = cloud_of({{1.0f, 2.0f, 3.0f}, {-4.5f, 0.0f, 1e-3f}, {7.0f, -8.0f, 9.0f}});
  const PointCloud2 msg = easynav::points_to_rosmsg(cloud);
  // The layout everybody expects of x, y, z points.
  ASSERT_EQ(msg.fields.size(), 3u);
  EXPECT_EQ(msg.fields[0].name, "x");
  EXPECT_EQ(msg.fields[2].name, "z");
  EXPECT_EQ(msg.fields[2].offset, 8u);
  EXPECT_EQ(msg.fields[1].datatype, PointField::FLOAT32);
  EXPECT_EQ(msg.point_step, 16u);
  EXPECT_EQ(msg.width, 3u);
  EXPECT_EQ(msg.height, 1u);
  EXPECT_EQ(msg.row_step, 48u);
  EXPECT_EQ(msg.data.size(), 48u);
  EXPECT_FALSE(msg.is_bigendian);

  pcl::PointCloud<pcl::PointXYZ> back;
  easynav::convert(msg, back);
  ASSERT_EQ(back.points.size(), 3u);
  for (std::size_t i = 0; i < 3; ++i) {
    EXPECT_FLOAT_EQ(back.points[i].x, cloud.points[i].x) << i;
    EXPECT_FLOAT_EQ(back.points[i].y, cloud.points[i].y) << i;
    EXPECT_FLOAT_EQ(back.points[i].z, cloud.points[i].z) << i;
  }
}

TEST(PointConversionsTest, APerceptionKeepsItsFrameAndItsStamp)
{
  easynav::PointPerception perception;
  perception.data = cloud_of({{1.0f, 0.0f, 0.0f}});
  perception.frame_id = "camera";
  perception.stamp = crom::Time::from_nanoseconds(12'000'000'345);
  const auto msg = easynav::perception_to_rosmsg(perception);
  EXPECT_EQ(msg.header.frame_id, "camera");
  EXPECT_EQ(msg.header.stamp.sec, 12);
  EXPECT_EQ(msg.header.stamp.nanosec, 345u);
  EXPECT_EQ(msg.width, 1u);
}

TEST(PointConversionsTest, ACloudWithoutPointsIsAPerceptionOfNothing)
{
  // Empty either way a driver says it.
  for (PointCloud2 msg : {PointCloud2(), message_with({{"x", 0}, {"y", 4}, {"z", 8}}, 16, 0)}) {
    pcl::PointCloud<pcl::PointXYZ> cloud = cloud_of({{1.0f, 1.0f, 1.0f}});
    EXPECT_NO_THROW(easynav::convert(msg, cloud));
    EXPECT_TRUE(cloud.points.empty()) << "what it had before is gone";
  }
  const auto msg = easynav::points_to_rosmsg(pcl::PointCloud<pcl::PointXYZ>());
  EXPECT_EQ(msg.width, 0u);
  EXPECT_TRUE(msg.data.empty());
  EXPECT_EQ(msg.fields.size(), 3u);
}

TEST(PointConversionsTest, TheFieldsAreWhereTheMessageSays)
{
  // As a depth camera gives them: more fields, in another order, with padding.
  auto msg = message_with({{"rgb", 0}, {"z", 20}, {"x", 4}, {"intensity", 8}, {"y", 12}}, 32, 2);
  put(msg, 0, 4, 1.0f);
  put(msg, 0, 12, 2.0f);
  put(msg, 0, 20, 3.0f);
  put(msg, 1, 4, -1.0f);
  put(msg, 1, 12, -2.0f);
  put(msg, 1, 20, -3.0f);
  put(msg, 1, 8, 99.0f);  // Not a coordinate
  pcl::PointCloud<pcl::PointXYZ> cloud;
  easynav::convert(msg, cloud);
  ASSERT_EQ(cloud.points.size(), 2u);
  EXPECT_FLOAT_EQ(cloud.points[0].x, 1.0f);
  EXPECT_FLOAT_EQ(cloud.points[0].y, 2.0f);
  EXPECT_FLOAT_EQ(cloud.points[0].z, 3.0f);
  EXPECT_FLOAT_EQ(cloud.points[1].x, -1.0f);
  EXPECT_FLOAT_EQ(cloud.points[1].z, -3.0f);
}

TEST(PointConversionsTest, AnOrganizedCloudKeepsItsShapeAlsoWithPaddedRows)
{
  auto msg = message_with({{"x", 0}, {"y", 4}, {"z", 8}}, 16, 2, 3);
  // Each row has eight bytes more than its points.
  msg.row_step = 2 * 16 + 8;
  msg.data.assign(static_cast<std::size_t>(msg.row_step) * 3, 0);
  for (std::uint32_t row = 0; row < 3; ++row) {
    for (std::uint32_t column = 0; column < 2; ++column) {
      const float value = static_cast<float>(10 * row + column);
      std::memcpy(&msg.data[row * msg.row_step + column * 16], &value, sizeof(float));
    }
  }
  pcl::PointCloud<pcl::PointXYZ> cloud;
  easynav::convert(msg, cloud);
  ASSERT_EQ(cloud.points.size(), 6u);
  EXPECT_EQ(cloud.width, 2u);
  EXPECT_EQ(cloud.height, 3u);
  EXPECT_FLOAT_EQ(cloud.points[0].x, 0.0f);
  EXPECT_FLOAT_EQ(cloud.points[1].x, 1.0f);
  EXPECT_FLOAT_EQ(cloud.points[2].x, 10.0f);
  EXPECT_FLOAT_EQ(cloud.points[5].x, 21.0f);
  // And back: the same shape.
  const auto again = easynav::points_to_rosmsg(cloud);
  EXPECT_EQ(again.width, 2u);
  EXPECT_EQ(again.height, 3u);
  EXPECT_EQ(again.data.size(), 6u * 16u);
}

TEST(PointConversionsTest, AMessageThatIsNotPointsIsRefusedAndSaysWhy)
{
  const auto good = [] {
      auto msg = message_with({{"x", 0}, {"y", 4}, {"z", 8}}, 16, 4);
      return msg;
    };
  EXPECT_EQ(refusal(good()), "");

  EXPECT_NE(refusal(message_with({{"x", 0}, {"y", 4}}, 16, 4)).find("no x, y and z"),
    std::string::npos);
  EXPECT_NE(
    refusal(message_with({{"X", 0}, {"y", 4}, {"z", 8}}, 16, 4)).find("no x, y and z"),
    std::string::npos);

  auto doubles = good();
  doubles.fields[1].datatype = PointField::FLOAT64;
  EXPECT_NE(refusal(doubles).find("'y' of the cloud is not a float32"), std::string::npos);

  // Fields that are not inside the points.
  EXPECT_NE(
    refusal(message_with({{"x", 0}, {"y", 4}, {"z", 14}}, 16, 4)).find("outside its points"),
    std::string::npos);
  EXPECT_NE(
    refusal(message_with({{"x", 0}, {"y", 4}, {"z", 4000}}, 16, 4)).find("outside its points"),
    std::string::npos);

  // Less data than the points it says.
  auto truncated = good();
  truncated.data.resize(3 * 16 + 15);
  EXPECT_NE(
    refusal(truncated).find("4 x 1 points of 16 bytes and brings 63 bytes"), std::string::npos);
  auto tall = message_with({{"x", 0}, {"y", 4}, {"z", 8}}, 16, 2, 3);
  tall.data.resize(5 * 16);
  EXPECT_NE(refusal(tall).find("2 x 3 points"), std::string::npos);
  auto huge = good();
  huge.width = std::numeric_limits<std::uint32_t>::max();
  huge.height = std::numeric_limits<std::uint32_t>::max();
  EXPECT_NE(refusal(huge), "") << "a size that does not fit is not believed";

  auto no_step = good();
  no_step.point_step = 0;
  EXPECT_NE(refusal(no_step), "");

  auto big_endian = good();
  big_endian.is_bigendian = true;
  EXPECT_NE(refusal(big_endian).find("big-endian"), std::string::npos);
}
