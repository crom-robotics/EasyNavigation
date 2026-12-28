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
#include <optional>
#include <string>
#include <vector>

#include "gtest/gtest.h"

#include "pluginlib/class_loader.hpp"

#include "crom/sensor_msgs/msg/laser_scan.hpp"
#include "crom/sensor_msgs/msg/point_cloud2.hpp"
#include "crom/std_msgs/msg/string.hpp"

#include "easynav_common/TFInfo.hpp"
#include "easynav_common/Time.hpp"
#include "easynav_common/testing/Domain.hpp"
#include "easynav_common/testing/LogCapture.hpp"
#include "easynav_common/types/NavState.hpp"
#include "easynav_sensors/types/OdometryPerception.hpp"
#include "easynav_sensors/types/PointPerception.hpp"
#include "easynav_common/testing/Initialize.hpp"

using easynav::NavState;
using easynav::PointPerception;
using easynav::testing::in_rt_cycles;
using easynav::testing::Parameters;
using namespace std::chrono_literals;

namespace
{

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
  easynav::testing::initialize(handler, node, "camera");
  EXPECT_EQ(handler.get_sensor_name(), "camera");
  auto clouds = driver_.connect_out<crom::sensor_msgs::msg::PointCloud2>(
    "points", crom::Options::with_capacity(1024 * 1024));
  const auto perception = std::dynamic_pointer_cast<easynav::PointPerception>(
    handler.get_perception());
  ASSERT_NE(perception, nullptr);

  const crom::Time taken = driver_.now();
  auto msg = easynav::points_to_rosmsg(line(1000));
  msg.header.frame_id = "camera_link";
  msg.header.stamp = easynav::to_stamp(taken);
  clouds.set(msg);
  in_rt_cycles(node, [&](crom::Cycle & cycle) {handler.cycle_rt(cycle);});
  EXPECT_TRUE(perception->valid);
  EXPECT_EQ(perception->data.size(), 1000u);
  EXPECT_FLOAT_EQ(perception->data.points[999].x, 999.0f);
  EXPECT_EQ(perception->frame_id, "camera_link");
  EXPECT_EQ(perception->stamp, taken);

  // A camera that sees nothing: a perception of nothing, not an error.
  auto nothing = easynav::points_to_rosmsg(line(0));
  nothing.header.frame_id = "camera_link";
  nothing.header.stamp = easynav::to_stamp(taken + 1ms);
  clouds.set(nothing);
  in_rt_cycles(node, [&](crom::Cycle & cycle) {handler.cycle_rt(cycle);});
  EXPECT_TRUE(perception->valid);
  EXPECT_TRUE(perception->data.empty());
  EXPECT_EQ(perception->stamp, taken + 1ms);
}

TEST_F(PerceptionHandlersTest, AMessageThatCannotBeReadLeavesTheLastGoodOne)
{
  crom::Component node(
    "sensors_node", "/",
    Parameters().set("camera.topic", "points").set("camera.type", "sensor_msgs/msg/PointCloud2")
    .arguments());
  easynav::PointPerceptionHandler handler;
  easynav::testing::initialize(handler, node, "camera");
  auto clouds = driver_.connect_out<crom::sensor_msgs::msg::PointCloud2>("points");
  const auto perception = std::dynamic_pointer_cast<easynav::PointPerception>(
    handler.get_perception());

  auto good = easynav::points_to_rosmsg(line(5));
  good.header.stamp = easynav::to_stamp(driver_.now());
  clouds.set(good);
  in_rt_cycles(node, [&](crom::Cycle & cycle) {handler.cycle_rt(cycle);});
  ASSERT_EQ(perception->data.size(), 5u);

  easynav::testing::LogCapture log;
  auto broken = good;
  broken.header.stamp = easynav::to_stamp(driver_.now());
  broken.fields.pop_back();  // No z
  clouds.set(broken);
  EXPECT_NO_THROW(
    in_rt_cycles(node, [&](crom::Cycle & cycle) {handler.cycle_rt(cycle);}));
  EXPECT_EQ(perception->data.size(), 5u);
  EXPECT_EQ(perception->stamp, easynav::to_time(good.header.stamp));
  EXPECT_EQ(log.count({"Sensor [camera]: a message could not be read", "no x, y and z"}), 1u);
}

TEST_F(PerceptionHandlersTest, WhatAHandlerCannotBeGivenIsRefused)
{
  const auto refused = [&](const Parameters & parameters, auto && handler) {
      crom::Component node("sensors_node", "/", parameters.arguments());
      try {
        easynav::testing::initialize(handler, node, "s");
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
  easynav::testing::initialize(handler, node, "laser");
  auto scans = driver_.connect_out<crom::sensor_msgs::msg::LaserScan>("scan");
  auto told = driver_.tf_broadcaster();
  const auto perception = std::dynamic_pointer_cast<easynav::PointPerception>(
    handler.get_perception());
  const auto scan = [](crom::Time stamp, std::size_t rays) {
      crom::sensor_msgs::msg::LaserScan msg;
      msg.header.frame_id = "laser";
      msg.header.stamp = easynav::to_stamp(stamp);
      msg.range_max = 10.0f;
      msg.ranges.assign(rays, 1.0f);
      return msg;
    };
  // One cycle of the handler: whether it says there is new data.
  const auto cycle = [&] {
      bool triggered = false;
      in_rt_cycles(node, [&](crom::Cycle & c) {triggered = handler.cycle_rt(c);});
      return triggered;
    };
  const crom::Time t0 = driver_.now();

  // Where the laser was is known up to t0 + 10 ms (and a little ahead: 50 ms more).
  told.send("base_link", "laser", t0, crom::Transform::from_translation(0.1, 0.0, 0.0));
  told.send("base_link", "laser", t0 + 10ms, crom::Transform::from_translation(0.1, 0.0, 0.0));
  scans.set(scan(t0 + 5ms, 3));
  EXPECT_TRUE(cycle());
  EXPECT_EQ(perception->data.size(), 3u);
  EXPECT_FALSE(cycle()) << "once per scan";

  // One from the future of the transforms: there is no transform for it yet, so what is
  // shown is still the newest that has one, and nothing is new for who uses it.
  scans.set(scan(t0 + 500ms, 7));
  EXPECT_FALSE(cycle()) << "it waits for its transform";
  EXPECT_EQ(perception->data.size(), 3u);
  EXPECT_EQ(perception->stamp, t0 + 5ms);
  for (int i = 0; i < 3; ++i) {
    EXPECT_FALSE(cycle()) << "still waiting";
  }

  // Its transform arrives: without any new scan, it is the one shown, and new once.
  told.send("base_link", "laser", t0 + 500ms, crom::Transform::from_translation(0.1, 0.0, 0.0));
  EXPECT_TRUE(cycle());
  EXPECT_EQ(perception->data.size(), 7u);
  EXPECT_EQ(perception->stamp, t0 + 500ms);
  EXPECT_FALSE(cycle());
}

TEST_F(PerceptionHandlersTest, WithoutAnyTransformTheNewestPerceptionIsShown)
{
  crom::Component node(
    "sensors_node", "/",
    Parameters().set("laser.topic", "scan").set("laser.type", "sensor_msgs/msg/LaserScan")
    .arguments());
  easynav::PointPerceptionHandler handler;
  easynav::testing::initialize(handler, node, "laser");
  auto scans = driver_.connect_out<crom::sensor_msgs::msg::LaserScan>("scan");
  const auto perception = std::dynamic_pointer_cast<easynav::PointPerception>(
    handler.get_perception());
  const crom::Time t0 = driver_.now();
  for (std::size_t i = 1; i <= 15; ++i) {
    crom::sensor_msgs::msg::LaserScan msg;
    msg.header.frame_id = "laser";
    msg.header.stamp = easynav::to_stamp(t0 + std::chrono::milliseconds(i));
    msg.range_max = 10.0f;
    msg.ranges.assign(i, 1.0f);
    scans.set(msg);
    in_rt_cycles(node, [&](crom::Cycle & c) {handler.cycle_rt(c);});
    // More than it keeps waiting for a transform: the newest is always the one shown.
    EXPECT_EQ(perception->data.size(), i);
    EXPECT_TRUE(perception->valid);
  }
}

// ─── What the handlers leave in the NavState ─────────────────────────────────────────────────

TEST_F(PerceptionHandlersTest, ThePointHandlerLeavesItsPerceptionUnderTheNameOfTheSensor)
{
  crom::Component node(
    "sensors_node", "/",
    Parameters().set("camera.topic", "points").set("camera.type", "sensor_msgs/msg/PointCloud2")
    .arguments());
  easynav::PointPerceptionHandler handler;
  easynav::testing::initialize(handler, node, "camera");
  auto clouds = driver_.connect_out<crom::sensor_msgs::msg::PointCloud2>(
    "points", crom::Options::with_capacity(1024 * 1024));
  const auto own = std::dynamic_pointer_cast<PointPerception>(handler.get_perception());
  NavState state;
  NavState sensors = state.view("sensors_node");
  NavState reader = state.view("reader");
  const auto send = [&](std::size_t points, crom::Time stamp) {
      auto msg = easynav::points_to_rosmsg(line(points));
      msg.header.frame_id = "camera_link";
      msg.header.stamp = easynav::to_stamp(stamp);
      clouds.set(msg);
      bool arrived = false;
      in_rt_cycles(node, [&](crom::Cycle & cycle) {arrived = handler.cycle_rt(cycle);});
      return arrived;
    };
  const crom::Time taken = driver_.now();

  // Reading its input leaves nothing: the node says when.
  EXPECT_TRUE(send(100, taken));
  EXPECT_FALSE(reader.has("camera"));
  handler.set_perception(sensors);
  ASSERT_TRUE(reader.has("camera"));
  const PointPerception & left = reader.get<PointPerception>("camera");
  EXPECT_NE(&left, own.get()) << "a value of its own";
  EXPECT_TRUE(left.valid);
  EXPECT_FALSE(left.new_data) << "the handler told it already";
  EXPECT_EQ(left.frame_id, "camera_link");
  EXPECT_EQ(left.stamp, taken);
  ASSERT_EQ(left.data.size(), 100u);
  EXPECT_FLOAT_EQ(left.data.points[99].x, 99.0f);
  EXPECT_FALSE(left.pending_available_);

  // What the handler does next changes nothing of what was left.
  EXPECT_TRUE(send(7, taken + 1ms));
  EXPECT_EQ(own->data.size(), 7u);
  reader.begin_cycle();
  EXPECT_EQ(reader.get<PointPerception>("camera").data.size(), 100u);
  EXPECT_EQ(reader.get<PointPerception>("camera").stamp, taken);

  // Not usable: left as not valid, and its own stays as it was.
  handler.set_perception(sensors, false);
  reader.begin_cycle();
  EXPECT_FALSE(reader.get<PointPerception>("camera").valid);
  EXPECT_EQ(reader.get<PointPerception>("camera").data.size(), 7u);
  EXPECT_TRUE(own->valid);
  // One the node invalidated is left as it is, usable or not.
  handler.set_perception(sensors, true);
  reader.begin_cycle();
  EXPECT_TRUE(reader.get<PointPerception>("camera").valid);
  own->valid = false;
  handler.set_perception(sensors, true);
  reader.begin_cycle();
  EXPECT_FALSE(reader.get<PointPerception>("camera").valid);
  EXPECT_FALSE(own->valid);
  // Larger and smaller clouds, one after another: each value is whole.
  crom::Time stamp = taken + 10ms;
  for (const std::size_t points : {1000u, 0u, 3u, 5000u, 1u}) {
    stamp += crom::Duration(1ms);
    ASSERT_TRUE(send(points, stamp));
    handler.set_perception(sensors);
    reader.begin_cycle();
    ASSERT_EQ(reader.get<PointPerception>("camera").data.size(), points);
    if (points > 0) {
      EXPECT_FLOAT_EQ(
        reader.get<PointPerception>("camera").data.points[points - 1].x,
        static_cast<float>(points - 1));
    }
  }
  EXPECT_EQ(state.keys_of<PointPerception>(), (std::vector<std::string>{"camera"}));
}

TEST_F(PerceptionHandlersTest, TheOdometryHandlerLeavesTheMessageUnderItsKey)
{
  using Odometry = crom::nav_msgs::msg::Odometry;
  crom::Component node(
    "sensors_node", "/",
    Parameters().set("wheels.topic", "odom").set("wheels.type", "nav_msgs/msg/Odometry")
    .set("gps.topic", "odom").set("gps.type", "nav_msgs/msg/Odometry")
    .set("gps.nav_state_key", "robot_pose").arguments());
  NavState state;
  NavState sensors = state.view("sensors_node");
  NavState reader = state.view("reader");
  // The localizer was first: the robot pose is its key, opened to the sensor that takes its
  // place when the sensor initializes.
  NavState localizer = state.view("localizer_node");
  localizer.declare<Odometry>("robot_pose");
  easynav::OdometryPerceptionHandler wheels, gps;
  wheels.initialize(node, "wheels", sensors);
  gps.initialize(node, "gps", sensors);
  EXPECT_EQ(wheels.nav_state_key(), "wheels") << "the name of the sensor by default";
  EXPECT_EQ(gps.nav_state_key(), "robot_pose");
  EXPECT_EQ(state.keys_of<Odometry>(), (std::vector<std::string>{"robot_pose", "wheels"}))
    << "declared when they initialize";
  EXPECT_FALSE(reader.has("wheels"));
  auto odometry = driver_.connect_out<Odometry>("odom");

  Odometry odom;
  odom.header.frame_id = "odom";
  odom.header.stamp = easynav::to_stamp(driver_.now());
  odom.pose.pose.position.x = 4.5;
  odometry.set(odom);
  bool arrived = false;
  in_rt_cycles(node, [&](crom::Cycle & cycle) {arrived = wheels.cycle_rt(cycle);});
  EXPECT_TRUE(arrived);
  in_rt_cycles(node, [&](crom::Cycle & cycle) {arrived = gps.cycle_rt(cycle);});
  EXPECT_TRUE(arrived);
  in_rt_cycles(node, [&](crom::Cycle & cycle) {arrived = wheels.cycle_rt(cycle);});
  EXPECT_FALSE(arrived) << "once per message";

  // Not usable: an odometry does not say whether it is valid, so nothing is left.
  wheels.set_perception(sensors, false);
  EXPECT_FALSE(reader.has("wheels"));
  wheels.set_perception(sensors);
  ASSERT_TRUE(reader.has("wheels"));
  EXPECT_EQ(reader.get<Odometry>("wheels"), odom);

  // The robot pose is a key of the localizer too: opened to this sensor, whoever was first.
  localizer.set("robot_pose", Odometry());
  EXPECT_NO_THROW(gps.set_perception(sensors));
  EXPECT_EQ(reader.get<Odometry>("robot_pose"), odom);
  EXPECT_NO_THROW(localizer.set("robot_pose", Odometry()));
  EXPECT_NO_THROW(gps.set_perception(sensors));
  // Any other key is of one writer.
  EXPECT_THROW(localizer.set("wheels", Odometry()), std::runtime_error);
}

TEST_F(PerceptionHandlersTest, AHandlerThatSaysNothingLeavesNothing)
{
  // What a handler gets if it does not say otherwise.
  class Silent : public easynav::PerceptionHandler {};
  crom::Component node("sensors_node", "/", Parameters().set("s.trigger", false).arguments());
  Silent handler;
  easynav::testing::initialize(handler, node, "s");
  EXPECT_FALSE(handler.triggers());
  EXPECT_EQ(handler.get_perception(), nullptr);
  NavState state;
  in_rt_cycles(node, [&](crom::Cycle & cycle) {EXPECT_FALSE(handler.cycle_rt(cycle));});
  handler.set_perception(state);
  handler.set_perception(state, false);
  EXPECT_FALSE(state.has("s"));
  EXPECT_EQ(state.debug_string(), "");
}

TEST_F(PerceptionHandlersTest, ACopyOfAPointPerceptionIsWhatItsReadersSee)
{
  PointPerception p;
  p.valid = true;
  p.new_data = true;
  p.frame_id = "laser";
  p.stamp = crom::Time() + 3s;
  p.data = line(4);
  p.set_pending_cloud(line(9), "laser", crom::Time() + 4s);

  PointPerception copy(p);
  PointPerception assigned;
  assigned.data = line(50);
  assigned = p;
  for (const PointPerception * other : {&copy, &assigned}) {
    EXPECT_TRUE(other->valid);
    EXPECT_EQ(other->frame_id, "laser");
    EXPECT_EQ(other->stamp, crom::Time() + 3s);
    EXPECT_EQ(other->data.size(), 4u);
    // What waits for its transform stays with the original.
    EXPECT_FALSE(other->pending_available_);
    EXPECT_TRUE(other->pending_cloud_.empty());
  }
  EXPECT_TRUE(p.pending_available_);
  EXPECT_EQ(p.pending_cloud_.size(), 9u);
  // CopyKeepsNewData: consuming the copy leaves the original.
  EXPECT_TRUE(copy.consume_new_data());
  EXPECT_TRUE(p.consume_new_data());
  // Independent: changing one does not change the other.
  copy.data.points[0].x = 77.0f;
  EXPECT_FLOAT_EQ(p.data.points[0].x, 0.0f);
  assigned = assigned;  // NOLINT: self-assignment is harmless.
  EXPECT_EQ(assigned.data.size(), 4u);
}

// ─── The cases of official EasyNav, with their names ─────────────────────────────────────────

TEST_F(PerceptionHandlersTest, TheLatestStampIsTheNewestOne)
{
  // Of the handlers the port has: odometry (IMU, GNSS, detections and images are not ported).
  const auto odom = [](int sec) {
      auto p = std::make_shared<easynav::OdometryPerception>();
      p->stamp = crom::Time() + std::chrono::seconds(sec);
      return p;
    };
  EXPECT_EQ(
    easynav::get_latest_odometry_perceptions_stamp({odom(3), odom(9), odom(5)}),
    crom::Time() + 9s);
  EXPECT_EQ(easynav::get_latest_odometry_perceptions_stamp({odom(2), odom(8)}), crom::Time() + 8s);
  EXPECT_EQ(easynav::get_latest_odometry_perceptions_stamp({odom(4)}), crom::Time() + 4s);
  EXPECT_EQ(easynav::get_latest_odometry_perceptions_stamp({}), crom::Time());
  EXPECT_EQ(easynav::get_latest_odometry_perceptions_stamp({}).nanoseconds(), 0);
  // One that is not there is skipped; only such ones: as none.
  EXPECT_EQ(
    easynav::get_latest_odometry_perceptions_stamp({nullptr, odom(6), nullptr}),
    crom::Time() + 6s);
  EXPECT_EQ(easynav::get_latest_odometry_perceptions_stamp({nullptr}), crom::Time());
}

TEST_F(PerceptionHandlersTest, TheLatestPointPerceptionStampIsTheNewest)
{
  const auto at = [](int sec) {
      auto p = std::make_shared<PointPerception>();
      p->stamp = crom::Time() + std::chrono::seconds(sec);
      return p;
    };
  EXPECT_EQ(
    easynav::get_latest_point_perceptions_stamp({at(2), at(7), at(4)}), crom::Time() + 7s);
  EXPECT_EQ(easynav::get_latest_point_perceptions_stamp({at(2), at(5)}), crom::Time() + 5s);
  EXPECT_EQ(easynav::get_latest_point_perceptions_stamp({}).nanoseconds(), 0);
  EXPECT_EQ(easynav::get_latest_point_perceptions_stamp({nullptr, at(3)}), crom::Time() + 3s);
  // The view over them says the same.
  EXPECT_EQ(
    easynav::PointPerceptionsOpsView(easynav::PointPerceptions{at(1), at(6)}).get_latest_stamp(),
    crom::Time() + 6s);
  EXPECT_EQ(
    easynav::PointPerceptionsOpsView(easynav::PointPerceptions{}).get_latest_stamp(),
    crom::Time());
}

namespace
{

// A perception of somebody's own, and the handler that keeps it: a text read from a topic.
class DummyPerception : public easynav::PerceptionBase
{
public:
  std::string content;
};

class DummyHandler : public easynav::PerceptionHandler
{
public:
  void on_initialize() override
  {
    perception_data_ = std::make_shared<DummyPerception>();
    perception_data_->content = "initialized";
    in_ =
      get_component().connect_in<crom::std_msgs::msg::String>(parameter("topic", ""));
  }

  bool cycle_rt(crom::Cycle & cycle) override
  {
    if (in_.updated()) {
      if (const auto * msg = in_.get()) {
        perception_data_->content = msg->data;
        perception_data_->stamp = cycle.now();
        perception_data_->valid = true;
        perception_data_->new_data = true;
      }
    }
    const bool trigger = perception_data_->new_data;
    perception_data_->new_data = false;
    return trigger;
  }

  void set_perception(NavState & nav_state, bool usable = true) override
  {
    DummyPerception left = *perception_data_;
    left.valid = left.valid && usable;
    nav_state.set(get_sensor_name(), left);
  }

  std::shared_ptr<easynav::PerceptionBase> get_perception() const override
  {
    return perception_data_;
  }

private:
  std::shared_ptr<DummyPerception> perception_data_;
  crom::In<crom::std_msgs::msg::String> in_;
};

}  // namespace

class PerceptionsTestCase : public PerceptionHandlersTest {};

TEST_F(PerceptionsTestCase, CustomPerceptionHandlerCanBeRegistered)
{
  crom::Component node(
    "sensors_node", "/",
    Parameters().set("dummy1.topic", "dummy_topic").set("dummy1.type", "std_msgs/msg/String")
    .arguments());
  DummyHandler handler;
  easynav::testing::initialize(handler, node, "dummy1");
  EXPECT_TRUE(handler.triggers());
  auto texts = driver_.connect_out<crom::std_msgs::msg::String>("dummy_topic");
  NavState state;
  NavState sensors = state.view("sensors_node");
  NavState reader = state.view("reader");
  const auto cycle = [&] {
      bool triggered = false;
      in_rt_cycles(node, [&](crom::Cycle & c) {triggered = handler.cycle_rt(c);});
      return triggered;
    };

  // Nothing arrived: nothing new, and what it has is its own, not valid yet.
  EXPECT_FALSE(cycle());
  const auto own = std::dynamic_pointer_cast<DummyPerception>(handler.get_perception());
  ASSERT_NE(own, nullptr);
  EXPECT_EQ(own->content, "initialized");
  EXPECT_FALSE(own->valid);

  crom::std_msgs::msg::String msg;
  msg.data = "HelloWorld";
  texts.set(msg);
  ASSERT_TRUE(cycle());
  handler.set_perception(sensors);

  // Its own type of perception, in the NavState under the name of the sensor.
  ASSERT_TRUE(reader.has("dummy1"));
  const DummyPerception & loaded = reader.get<DummyPerception>("dummy1");
  EXPECT_EQ(loaded.content, "HelloWorld");
  EXPECT_TRUE(loaded.valid);
  EXPECT_FALSE(loaded.new_data);
  EXPECT_NE(loaded.stamp, crom::Time());
  // Read as any other perception: by type, and in no group.
  ASSERT_EQ(easynav::get_by_type<DummyPerception>(reader).size(), 1u);
  EXPECT_EQ(easynav::get_no_group<DummyPerception>(reader)[0].get(), &loaded);
  EXPECT_TRUE(easynav::get_by_type<PointPerception>(reader).empty());

  // Once per message; the next one is a new value, and not usable is said as not valid.
  EXPECT_FALSE(cycle());
  msg.data = "Again";
  texts.set(msg);
  EXPECT_TRUE(cycle());
  handler.set_perception(sensors, false);
  reader.begin_cycle();
  EXPECT_EQ(reader.get<DummyPerception>("dummy1").content, "Again");
  EXPECT_FALSE(reader.get<DummyPerception>("dummy1").valid);
  EXPECT_TRUE(own->valid);
}
