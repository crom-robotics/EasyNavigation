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

#include <chrono>
#include <cmath>
#include <cstring>
#include <memory>
#include <string>
#include <vector>

#include "gtest/gtest.h"

#include "pluginlib/class_loader.hpp"

#include "sensor_msgs/msg/laser_scan.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"

#include "easynav_common/TFInfo.hpp"
#include "easynav_common/Time.hpp"
#include "easynav_common/testing/Domain.hpp"
#include "easynav_common/testing/LogCapture.hpp"
#include "easynav_common/types/NavState.hpp"
#include "easynav_sensors/types/OdometryPerception.hpp"
#include "easynav_sensors/types/PointPerception.hpp"

using easynav::testing::in_rt_cycles;
using easynav::testing::Parameters;
using namespace std::chrono_literals;

namespace
{

const std::int64_t kMs = 1'000'000;

pcl::PointCloud<pcl::PointXYZ> line(std::size_t points)
{
  pcl::PointCloud<pcl::PointXYZ> cloud;
  for (std::size_t i = 0; i < points; ++i) {
    cloud.points.emplace_back(static_cast<float>(i), 0.0f, 0.0f);
  }
  cloud.width = static_cast<std::uint32_t>(points);
  cloud.height = 1;
  return cloud;
}

}  // namespace

class PerceptionHandlersTest : public ::testing::Test
{
protected:
  void SetUp() override {easynav::set_tf_info(easynav::TFInfo());}

  easynav::testing::Domain domain_;
  easynav::NavState nav_state_;
  crom::Component driver_ {"driver", "/", Parameters().arguments()};
};

TEST_F(PerceptionHandlersTest, TheHandlersAreFoundAsPlugins)
{
  pluginlib::ClassLoader<easynav::PerceptionHandler> loader(
    "easynav_sensors", "easynav::PerceptionHandler");
  const auto classes = loader.getDeclaredClasses();
  for (const char * name : {"easynav_sensors/PointPerceptionHandler",
      "easynav_sensors/OdometryPerceptionHandler"})
  {
    EXPECT_NE(std::find(classes.begin(), classes.end(), name), classes.end()) << name;
    EXPECT_NE(loader.createSharedInstance(name), nullptr) << name;
  }
  EXPECT_EQ(classes.size(), 2u);
}

TEST_F(PerceptionHandlersTest, ACloudIsReadInTheCycleAfterItArrives)
{
  crom::Component node(
    "sensors_node", "/",
    Parameters().set("camera.topic", "points").set("camera.type", "sensor_msgs/msg/PointCloud2")
    .arguments());
  easynav::PointPerceptionHandler handler;
  handler.initialize(node, "camera");
  EXPECT_EQ(handler.get_sensor_name(), "camera");
  auto clouds = driver_.connect_out<sensor_msgs::msg::PointCloud2>(
    "points", crom::Options::with_capacity(1024 * 1024));
  const auto perception = std::dynamic_pointer_cast<easynav::PointPerception>(
    handler.get_perception());
  ASSERT_NE(perception, nullptr);

  const std::int64_t taken = driver_.now_ns();
  auto msg = easynav::points_to_rosmsg(line(1000));
  msg.header.frame_id = "camera_link";
  msg.header.stamp = easynav::to_stamp(taken);
  clouds.set(msg);
  in_rt_cycles(node, [&](crom::Cycle & cycle) {handler.cycle_rt(cycle, nav_state_);});
  EXPECT_TRUE(perception->valid);
  EXPECT_EQ(perception->data.size(), 1000u);
  EXPECT_FLOAT_EQ(perception->data.points[999].x, 999.0f);
  EXPECT_EQ(perception->frame_id, "camera_link");
  EXPECT_EQ(perception->stamp, taken);
  EXPECT_EQ(nav_state_.get_ptr<easynav::PointPerception>("camera"), perception);

  // A camera that sees nothing: a perception of nothing, not an error.
  auto nothing = easynav::points_to_rosmsg(line(0));
  nothing.header.frame_id = "camera_link";
  nothing.header.stamp = easynav::to_stamp(taken + kMs);
  clouds.set(nothing);
  in_rt_cycles(node, [&](crom::Cycle & cycle) {handler.cycle_rt(cycle, nav_state_);});
  EXPECT_TRUE(perception->valid);
  EXPECT_TRUE(perception->data.empty());
  EXPECT_EQ(perception->stamp, taken + kMs);
}

TEST_F(PerceptionHandlersTest, AMessageThatCannotBeReadLeavesTheLastGoodOne)
{
  crom::Component node(
    "sensors_node", "/",
    Parameters().set("camera.topic", "points").set("camera.type", "sensor_msgs/msg/PointCloud2")
    .arguments());
  easynav::PointPerceptionHandler handler;
  handler.initialize(node, "camera");
  auto clouds = driver_.connect_out<sensor_msgs::msg::PointCloud2>("points");
  const auto perception = std::dynamic_pointer_cast<easynav::PointPerception>(
    handler.get_perception());

  auto good = easynav::points_to_rosmsg(line(5));
  good.header.stamp = easynav::to_stamp(driver_.now_ns());
  clouds.set(good);
  in_rt_cycles(node, [&](crom::Cycle & cycle) {handler.cycle_rt(cycle, nav_state_);});
  ASSERT_EQ(perception->data.size(), 5u);

  easynav::testing::LogCapture log;
  auto broken = good;
  broken.header.stamp = easynav::to_stamp(driver_.now_ns());
  broken.fields.pop_back();  // No z
  clouds.set(broken);
  EXPECT_NO_THROW(
    in_rt_cycles(node, [&](crom::Cycle & cycle) {handler.cycle_rt(cycle, nav_state_);}));
  EXPECT_EQ(perception->data.size(), 5u);
  EXPECT_EQ(perception->stamp, easynav::to_ns(good.header.stamp));
  EXPECT_EQ(log.count({"Sensor [camera]: a message could not be read", "no x, y and z"}), 1u);
}

TEST_F(PerceptionHandlersTest, WhatAHandlerCannotBeGivenIsRefused)
{
  const auto refused = [&](const Parameters & parameters, auto && handler) {
      crom::Component node("sensors_node", "/", parameters.arguments());
      try {
        handler.initialize(node, "s");
      } catch (const std::runtime_error & e) {
        return std::string(e.what());
      }
      return std::string();
    };
  const auto cloud = Parameters().set("s.type", "sensor_msgs/msg/PointCloud2");
  EXPECT_NE(
    refused(cloud, easynav::PointPerceptionHandler()).find("has no 'topic'"), std::string::npos);
  EXPECT_NE(
    refused(
      Parameters().set("s.topic", "t").set("s.type", "sensor_msgs/msg/Image"),
      easynav::PointPerceptionHandler()).find("Unsupported message type"), std::string::npos);
  EXPECT_NE(
    refused(
      Parameters().set("s.topic", "t").set("s.type", "sensor_msgs/msg/PointCloud2")
      .set("s.capacity", -5), easynav::PointPerceptionHandler()).find("capacity"),
    std::string::npos);
  EXPECT_NE(
    refused(
      Parameters().set("s.topic", "t").set("s.type", "sensor_msgs/msg/LaserScan"),
      easynav::OdometryPerceptionHandler()).find("Unsupported message type"), std::string::npos);
  EXPECT_NE(
    refused(
      Parameters().set("s.type", "nav_msgs/msg/Odometry"),
      easynav::OdometryPerceptionHandler()).find("has no 'topic'"), std::string::npos);
  // A topic that is no name for a topic is refused by who opens it.
  EXPECT_NE(
    refused(
      Parameters().set("s.topic", "two words").set("s.type", "sensor_msgs/msg/LaserScan"),
      easynav::PointPerceptionHandler()), "");
}

TEST_F(PerceptionHandlersTest, APerceptionWaitsForItsTransformAndTheNewestWithOneIsShown)
{
  crom::Component node(
    "sensors_node", "/",
    Parameters().set("laser.topic", "scan").set("laser.type", "sensor_msgs/msg/LaserScan")
    .arguments());
  easynav::PointPerceptionHandler handler;
  handler.initialize(node, "laser");
  auto scans = driver_.connect_out<sensor_msgs::msg::LaserScan>("scan");
  auto told = driver_.tf_broadcaster();
  const auto perception = std::dynamic_pointer_cast<easynav::PointPerception>(
    handler.get_perception());
  const auto scan = [](std::int64_t stamp, std::size_t rays) {
      sensor_msgs::msg::LaserScan msg;
      msg.header.frame_id = "laser";
      msg.header.stamp = easynav::to_stamp(stamp);
      msg.range_max = 10.0f;
      msg.ranges.assign(rays, 1.0f);
      return msg;
    };
  const auto cycle = [&] {
      in_rt_cycles(node, [&](crom::Cycle & c) {handler.cycle_rt(c, nav_state_);});
    };
  const std::int64_t t0 = driver_.now_ns();

  // Where the laser was is known up to t0 + 10 ms (and a little ahead: 50 ms more).
  told.send("base_link", "laser", t0, crom::Transform::from_translation(0.1, 0.0, 0.0));
  told.send("base_link", "laser", t0 + 10 * kMs, crom::Transform::from_translation(0.1, 0.0, 0.0));
  scans.set(scan(t0 + 5 * kMs, 3));
  cycle();
  EXPECT_EQ(perception->data.size(), 3u);

  // One from the future of the transforms: there is no transform for it yet, so what is
  // shown is still the newest that has one.
  scans.set(scan(t0 + 500 * kMs, 7));
  cycle();
  EXPECT_EQ(perception->data.size(), 3u);
  EXPECT_EQ(perception->stamp, t0 + 5 * kMs);

  // Its transform arrives: without any new scan, it is the one shown.
  told.send("base_link", "laser", t0 + 500 * kMs, crom::Transform::from_translation(0.1, 0.0, 0.0));
  cycle();
  EXPECT_EQ(perception->data.size(), 7u);
  EXPECT_EQ(perception->stamp, t0 + 500 * kMs);
}

TEST_F(PerceptionHandlersTest, WithoutAnyTransformTheNewestPerceptionIsShown)
{
  crom::Component node(
    "sensors_node", "/",
    Parameters().set("laser.topic", "scan").set("laser.type", "sensor_msgs/msg/LaserScan")
    .arguments());
  easynav::PointPerceptionHandler handler;
  handler.initialize(node, "laser");
  auto scans = driver_.connect_out<sensor_msgs::msg::LaserScan>("scan");
  const auto perception = std::dynamic_pointer_cast<easynav::PointPerception>(
    handler.get_perception());
  const std::int64_t t0 = driver_.now_ns();
  for (std::size_t i = 1; i <= 15; ++i) {
    sensor_msgs::msg::LaserScan msg;
    msg.header.frame_id = "laser";
    msg.header.stamp = easynav::to_stamp(t0 + static_cast<std::int64_t>(i) * kMs);
    msg.range_max = 10.0f;
    msg.ranges.assign(i, 1.0f);
    scans.set(msg);
    in_rt_cycles(node, [&](crom::Cycle & c) {handler.cycle_rt(c, nav_state_);});
    // More than it keeps waiting for a transform: the newest is always the one shown.
    EXPECT_EQ(perception->data.size(), i);
    EXPECT_TRUE(perception->valid);
  }
}
