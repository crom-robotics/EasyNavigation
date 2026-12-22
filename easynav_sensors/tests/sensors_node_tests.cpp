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
#include <memory>
#include <set>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "gtest/gtest.h"

#include "crom/diagnostic_msgs/msg/diagnostic_array.hpp"
#include "crom/diagnostic_msgs/msg/diagnostic_status.hpp"
#include "crom/nav_msgs/msg/odometry.hpp"
#include "crom/sensor_msgs/msg/laser_scan.hpp"
#include "crom/sensor_msgs/msg/point_cloud2.hpp"

#include "easynav_common/TFInfo.hpp"
#include "easynav_common/Time.hpp"
#include "easynav_common/testing/Domain.hpp"
#include "easynav_common/testing/LogCapture.hpp"
#include "easynav_sensors/PointPerceptionsReader.hpp"
#include "easynav_sensors/SensorsNode.hpp"
#include "easynav_sensors/types/OdometryPerception.hpp"
#include "easynav_sensors/types/PointPerception.hpp"

using crom::diagnostic_msgs::msg::DiagnosticArray;
using crom::diagnostic_msgs::msg::DiagnosticStatus;
using easynav::SensorsNode;
using easynav::testing::in_cycles;
using easynav::testing::in_rt_cycles;
using easynav::testing::Parameters;
using State = crom::State;
using namespace std::chrono_literals;

namespace
{

// A scan of `rays` rays of one metre, taken at `stamp`.
crom::sensor_msgs::msg::LaserScan scan_at(crom::Time stamp, std::size_t rays = 8)
{
  crom::sensor_msgs::msg::LaserScan scan;
  scan.header.frame_id = "laser";
  scan.header.stamp = easynav::to_stamp(stamp);
  scan.angle_increment = 0.1f;
  scan.range_min = 0.1f;
  scan.range_max = 10.0f;
  scan.ranges.assign(rays, 1.0f);
  return scan;
}

}  // namespace

class SensorsNodeTest : public ::testing::Test
{
protected:
  void SetUp() override {easynav::set_tf_info(easynav::TFInfo());}

  // The parameters of a node with one laser on "scan".
  static Parameters with_laser()
  {
    return Parameters().set("sensors", std::vector<std::string>{"laser1"})
           .set("laser1.topic", "scan").set("laser1.type", "sensor_msgs/msg/LaserScan");
  }

  // One real-time cycle of the node; the time of that cycle.
  crom::Time cycle_rt(SensorsNode & node)
  {
    node_ = &node;
    crom::Time now;
    in_rt_cycles(
      node, [&](crom::Cycle & cycle) {
        now = cycle.now();
        node.cycle_rt(cycle);
      });
    return now;
  }

  // The last status of the sensors published on "/diagnostics", if any.
  std::optional<DiagnosticStatus> diagnostic()
  {
    diagnostics_.drain(
      [&](const DiagnosticArray & array, const crom::SampleInfo &) {
        for (const auto & status : array.status) {
          if (status.name == "sensors") {last_diagnostic_ = status;}
        }
      });
    return last_diagnostic_;
  }

  // The perception of the laser in the node of the last cycle_rt().
  std::shared_ptr<easynav::PointPerception> laser() const
  {
    return node_ ?
           std::dynamic_pointer_cast<easynav::PointPerception>(node_->get_perception("laser1")) :
           nullptr;
  }

  easynav::testing::Domain domain_;
  SensorsNode * node_ {nullptr};
  // Whoever drives the sensors, in the test.
  crom::Component driver_ {"driver", "/", Parameters().arguments()};
  crom::In<DiagnosticArray> diagnostics_ {driver_.connect_in<DiagnosticArray>("/diagnostics")};
  std::optional<DiagnosticStatus> last_diagnostic_;
};

TEST_F(SensorsNodeTest, ItIsTheComponentSensorsNode)
{
  SensorsNode node(Parameters().arguments());
  EXPECT_EQ(node.name(), "sensors_node");
  EXPECT_EQ(node.state(), State::Unconfigured);
}

TEST_F(SensorsNodeTest, WithoutSensorsItConfiguresAndReportsThatAllIsUpToDate)
{
  SensorsNode node(Parameters().arguments());
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure));
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Activate));
  cycle_rt(node);
  ASSERT_TRUE(diagnostic());
  EXPECT_EQ(diagnostic()->level, DiagnosticStatus::OK);
  in_cycles(node, [&](crom::Cycle & cycle) {node.cycle(cycle);}, 2);
}

TEST_F(SensorsNodeTest, AForgetTimeThatIsNoneRefusesTheConfiguration)
{
  for (const double bad : {0.0, -1.0}) {
    SensorsNode node(with_laser().set("forget_time", bad).arguments());
    EXPECT_FALSE(easynav::make_transition(node, crom::Transition::Configure)) << bad;
    EXPECT_EQ(node.state(), State::Unconfigured);
  }
}

TEST_F(SensorsNodeTest, ASensorThatCannotBeReadRefusesTheConfiguration)
{
  const std::vector<std::string> one {"s1"};
  const std::vector<Parameters> wrong {
    // A type nobody handles, and no plugin said.
    Parameters().set("sensors", one).set("s1.topic", "t").set("s1.type", "std_msgs/msg/String"),
    // No type at all.
    Parameters().set("sensors", one).set("s1.topic", "t"),
    // A plugin that does not exist.
    Parameters().set("sensors", one).set("s1.topic", "t")
    .set("s1.type", "sensor_msgs/msg/LaserScan").set("s1.plugin", "easynav_sensors/NoSuch"),
    // The right plugin for another type.
    Parameters().set("sensors", one).set("s1.topic", "t").set("s1.type", "nav_msgs/msg/Odometry")
    .set("s1.plugin", "easynav_sensors/PointPerceptionHandler"),
    // No topic.
    Parameters().set("sensors", one).set("s1.type", "sensor_msgs/msg/LaserScan"),
    // A cloud with no room for it.
    Parameters().set("sensors", one).set("s1.topic", "t")
    .set("s1.type", "sensor_msgs/msg/PointCloud2").set("s1.capacity", 0),
  };
  for (std::size_t i = 0; i < wrong.size(); ++i) {
    SensorsNode node(wrong[i].arguments());
    EXPECT_FALSE(easynav::make_transition(node, crom::Transition::Configure)) << "case " << i;
    EXPECT_EQ(node.state(), State::Unconfigured) << "case " << i;
  }
}

TEST_F(SensorsNodeTest, OneSensorThatFailsLeavesNoneConfigured)
{
  SensorsNode node(
    with_laser().set("sensors", std::vector<std::string>{"laser1", "broken"})
    .set("broken.topic", "t").set("broken.type", "no/such/Type").arguments());
  EXPECT_FALSE(easynav::make_transition(node, crom::Transition::Configure));
  // Nothing of the good one is left: a cycle reads nothing.
  cycle_rt(node);
  EXPECT_EQ(laser(), nullptr);
}

TEST_F(SensorsNodeTest, AScanIsReadInTheCycleAfterItArrives)
{
  SensorsNode node(with_laser().arguments());
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure));
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Activate));
  auto scans = driver_.connect_out<crom::sensor_msgs::msg::LaserScan>("scan");

  // Nothing arrived: the perception is there, with nothing in it.
  cycle_rt(node);
  ASSERT_NE(laser(), nullptr);
  EXPECT_FALSE(laser()->valid);
  EXPECT_TRUE(laser()->data.empty());
  ASSERT_TRUE(diagnostic());
  EXPECT_EQ(diagnostic()->level, DiagnosticStatus::WARN);
  EXPECT_NE(diagnostic()->message.find("No data yet from: laser1"), std::string::npos);

  const crom::Time taken = driver_.now();
  scans.set(scan_at(taken, 8));
  cycle_rt(node);
  EXPECT_TRUE(laser()->valid);
  EXPECT_EQ(laser()->data.size(), 8u);
  EXPECT_EQ(laser()->frame_id, "laser");
  EXPECT_EQ(laser()->stamp, taken);
  EXPECT_EQ(diagnostic()->level, DiagnosticStatus::OK);

  // Several between two cycles: the latest one is what there is.
  scans.set(scan_at(taken + 1ms, 3));
  scans.set(scan_at(taken + 2ms, 5));
  cycle_rt(node);
  EXPECT_EQ(laser()->data.size(), 5u);
  EXPECT_EQ(laser()->stamp, taken + 2ms);
  // Nothing new: what it had stays, the same object for whoever kept it.
  const auto before = laser();
  cycle_rt(node);
  EXPECT_EQ(laser(), before);
  EXPECT_EQ(laser()->data.size(), 5u);
}

TEST_F(SensorsNodeTest, DataOlderThanTheForgetTimeIsNotValidUntilNewDataArrives)
{
  easynav::testing::LogCapture log;
  SensorsNode node(with_laser().set("forget_time", 0.05).arguments());
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure));
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Activate));
  auto scans = driver_.connect_out<crom::sensor_msgs::msg::LaserScan>("scan");

  scans.set(scan_at(driver_.now()));
  cycle_rt(node);
  ASSERT_TRUE(laser()->valid);
  EXPECT_EQ(diagnostic()->level, DiagnosticStatus::OK);

  std::this_thread::sleep_for(80ms);
  cycle_rt(node);
  EXPECT_FALSE(laser()->valid) << "nobody uses it";
  EXPECT_EQ(laser()->data.size(), 8u) << "the data is still there";
  EXPECT_EQ(diagnostic()->level, DiagnosticStatus::WARN);
  EXPECT_NE(diagnostic()->message.find("from: laser1"), std::string::npos);
  ASSERT_EQ(diagnostic()->values.size(), 2u);
  EXPECT_EQ(diagnostic()->values[0].key, "stale");
  EXPECT_EQ(diagnostic()->values[0].value, "laser1");
  EXPECT_EQ(diagnostic()->hardware_id, "sensors_node");
  // Told once, not in every cycle.
  cycle_rt(node);
  cycle_rt(node);
  EXPECT_EQ(log.count({"No data for more than", "laser1"}), 1u);

  // New data: valid again, and that is told too.
  scans.set(scan_at(driver_.now()));
  cycle_rt(node);
  EXPECT_TRUE(laser()->valid);
  EXPECT_EQ(diagnostic()->level, DiagnosticStatus::OK);

  // A message that is already old when it arrives is not fresh data, however new it is.
  std::this_thread::sleep_for(80ms);
  scans.set(scan_at(driver_.now() - 60ms, 3));
  cycle_rt(node);
  EXPECT_EQ(laser()->data.size(), 3u) << "it is the latest there is";
  EXPECT_FALSE(laser()->valid);
}

TEST_F(SensorsNodeTest, DataOfAnotherClockIsNotValidAndItIsSaidWhatToLookAt)
{
  easynav::testing::LogCapture log;
  SensorsNode node(with_laser().set("forget_time", 0.05).arguments());
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure));
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Activate));
  auto scans = driver_.connect_out<crom::sensor_msgs::msg::LaserScan>("scan");

  // Stamped by a simulator that started five seconds ago, read on the system clock.
  scans.set(scan_at(crom::Time() + 5s));
  cycle_rt(node);
  EXPECT_FALSE(laser()->valid);
  EXPECT_EQ(diagnostic()->level, DiagnosticStatus::WARN);
  EXPECT_NE(diagnostic()->message.find("different clocks"), std::string::npos);
  EXPECT_EQ(log.count({"No data for more than", "laser1", "crom clock"}), 1u);

  // Stamped far ahead: not fresh data either.
  scans.set(scan_at(driver_.now() + 1h, 4));
  cycle_rt(node);
  EXPECT_EQ(laser()->data.size(), 4u);
  EXPECT_FALSE(laser()->valid);
  // Slightly ahead (a sensor clock a bit fast) is still fresh, and the one far ahead does
  // not stay as if it were the newest: time went back to the present.
  scans.set(scan_at(driver_.now() + 10ms, 2));
  cycle_rt(node);
  EXPECT_EQ(laser()->data.size(), 2u);
  EXPECT_TRUE(laser()->valid);
  EXPECT_EQ(diagnostic()->level, DiagnosticStatus::OK);
}

TEST_F(SensorsNodeTest, OdometryIsKeptAsItIs)
{
  SensorsNode node(
    Parameters().set("sensors", std::vector<std::string>{"wheels"})
    .set("wheels.topic", "odom").set("wheels.type", "nav_msgs/msg/Odometry").arguments());
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure));
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Activate));
  auto odometry = driver_.connect_out<crom::nav_msgs::msg::Odometry>("odom");
  const auto wheels = std::dynamic_pointer_cast<easynav::OdometryPerception>(
    node.get_perception("wheels"));
  ASSERT_NE(wheels, nullptr);
  EXPECT_EQ(node.get_perception("no_such_sensor"), nullptr);

  cycle_rt(node);
  EXPECT_FALSE(wheels->valid);
  EXPECT_DOUBLE_EQ(wheels->data.pose.pose.position.x, 0.0);

  crom::nav_msgs::msg::Odometry odom;
  odom.header.frame_id = "odom";
  odom.header.stamp = easynav::to_stamp(driver_.now());
  odom.pose.pose.position.x = 1.25;
  odom.twist.twist.linear.x = 0.3;
  odometry.set(odom);
  cycle_rt(node);
  EXPECT_TRUE(wheels->valid);
  const auto read = wheels->data;
  EXPECT_DOUBLE_EQ(read.pose.pose.position.x, 1.25);
  EXPECT_DOUBLE_EQ(read.twist.twist.linear.x, 0.3);
  EXPECT_EQ(read.header.frame_id, "odom");
  EXPECT_EQ(diagnostic()->level, DiagnosticStatus::OK);
}

TEST_F(SensorsNodeTest, OdometryStaysInItsHandlerUnlessAskedFor)
{
  SensorsNode node(
    Parameters().set("sensors", std::vector<std::string>{"wheels"})
    .set("wheels.topic", "odom").set("wheels.type", "nav_msgs/msg/Odometry").arguments());
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure));
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Activate));
  auto odometry = driver_.connect_out<crom::nav_msgs::msg::Odometry>("odom");
  auto pose = driver_.connect_in<crom::nav_msgs::msg::Odometry>("odometry/filtered");
  crom::nav_msgs::msg::Odometry odom;
  odom.header.stamp = easynav::to_stamp(driver_.now());
  odometry.set(odom);
  cycle_rt(node);
  EXPECT_EQ(pose.get(), nullptr);
  EXPECT_FALSE(pose.has_writer());
}

TEST_F(SensorsNodeTest, OdometryThatIsALocalizationIsGivenAsTheRobotPose)
{
  // What "nav_state_key: robot_pose" was: the sensor in the place of the localizer.
  SensorsNode node(
    Parameters().set("sensors", std::vector<std::string>{"wheels"})
    .set("wheels.topic", "odom").set("wheels.type", "nav_msgs/msg/Odometry")
    .set("wheels.nav_state_key", "robot_pose").arguments());
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure));
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Activate));
  auto odometry = driver_.connect_out<crom::nav_msgs::msg::Odometry>("odom");
  auto pose = driver_.connect_in<crom::nav_msgs::msg::Odometry>("odometry/filtered");

  // Nothing arrived: nothing given.
  cycle_rt(node);
  EXPECT_EQ(pose.get(), nullptr);

  crom::nav_msgs::msg::Odometry odom;
  odom.header.frame_id = "map";
  odom.child_frame_id = "base_footprint";
  odom.header.stamp = easynav::to_stamp(driver_.now());
  odom.pose.pose.position.x = 1.25;
  odom.pose.covariance[0] = 0.5;
  odom.twist.twist.linear.x = 0.3;
  odometry.set(odom);
  cycle_rt(node);
  ASSERT_NE(pose.get(), nullptr);
  EXPECT_EQ(*pose.get(), odom) << "as it arrived";

  // Given once per message: its age stays that of the data, and a dead driver is seen.
  cycle_rt(node);
  EXPECT_FALSE(pose.updated());
  odom.pose.pose.position.x = 1.5;
  odom.header.stamp = easynav::to_stamp(driver_.now());
  odometry.set(odom);
  cycle_rt(node);
  ASSERT_TRUE(pose.updated());
  EXPECT_DOUBLE_EQ(pose.get()->pose.pose.position.x, 1.5);
}

TEST_F(SensorsNodeTest, OdometryCanBeGivenOnAnyTopicButNotTheOneItComesFrom)
{
  SensorsNode node(
    Parameters().set("sensors", std::vector<std::string>{"wheels"})
    .set("wheels.topic", "odom").set("wheels.type", "nav_msgs/msg/Odometry")
    .set("wheels.nav_state_key", "wheel_odometry").arguments());
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure));
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Activate));
  auto odometry = driver_.connect_out<crom::nav_msgs::msg::Odometry>("odom");
  auto given = driver_.connect_in<crom::nav_msgs::msg::Odometry>("wheel_odometry");
  crom::nav_msgs::msg::Odometry odom;
  odom.header.stamp = easynav::to_stamp(driver_.now());
  odom.pose.pose.position.y = -2.0;
  odometry.set(odom);
  cycle_rt(node);
  ASSERT_NE(given.get(), nullptr);
  EXPECT_DOUBLE_EQ(given.get()->pose.pose.position.y, -2.0);

  easynav::testing::LogCapture log;
  SensorsNode loop(
    Parameters().set("sensors", std::vector<std::string>{"wheels"})
    .set("wheels.topic", "odom").set("wheels.type", "nav_msgs/msg/Odometry")
    .set("wheels.nav_state_key", "odom").arguments());
  EXPECT_FALSE(easynav::make_transition(loop, crom::Transition::Configure));
  EXPECT_EQ(log.count({"the topic it reads it from"}, "ERROR"), 1u);
}

TEST_F(SensorsNodeTest, SensorsOfAGroupPublishOnTheTopicOfTheGroup)
{
  SensorsNode node(
    with_laser().set("sensors", std::vector<std::string>{"laser1", "laser2", "laser3", "wheels"})
    .set("laser1.group", "front").set("laser2.group", "front")
    .set("laser2.topic", "scan2").set("laser2.type", "sensor_msgs/msg/LaserScan")
    .set("laser3.topic", "scan3").set("laser3.type", "sensor_msgs/msg/LaserScan")
    .set("wheels.topic", "odom").set("wheels.type", "nav_msgs/msg/Odometry").arguments());
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure));
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Activate));
  easynav::PointPerceptionsReader front(driver_, "/perceptions/front");
  easynav::PointPerceptionsReader others(driver_);
  auto scan1 = driver_.connect_out<crom::sensor_msgs::msg::LaserScan>("scan");
  auto scan2 = driver_.connect_out<crom::sensor_msgs::msg::LaserScan>("scan2");
  auto scan3 = driver_.connect_out<crom::sensor_msgs::msg::LaserScan>("scan3");
  const crom::Time taken = driver_.now();
  scan1.set(scan_at(taken, 2));
  scan2.set(scan_at(taken, 3));
  scan3.set(scan_at(taken, 4));
  cycle_rt(node);
  EXPECT_EQ(front.read().size(), 2u) << "laser1 and laser2";
  ASSERT_EQ(others.read().size(), 1u) << "laser3: no odometry among the points";
  EXPECT_EQ(others.read().front()->data.size(), 4u);
}

TEST_F(SensorsNodeTest, ThePointsOfEverySensorArePublishedWhileSomebodyLooks)
{
  SensorsNode node(with_laser().arguments());
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure));
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Activate));
  auto scans = driver_.connect_out<crom::sensor_msgs::msg::LaserScan>("scan");
  auto told = driver_.tf_broadcaster();
  const crom::Time taken = driver_.now();
  // The laser is ahead of the robot.
  told.send_static("base_footprint", "laser", crom::Transform::from_translation(0.5, 0.0, 0.2));
  scans.set(scan_at(taken, 4));
  cycle_rt(node);

  // Nobody looks: nothing is computed nor published.
  in_cycles(node, [&](crom::Cycle & cycle) {node.cycle(cycle);}, 2);
  crom::Component viewer("viewer", "/", Parameters().arguments());
  auto perceptions = viewer.connect_in<crom::sensor_msgs::msg::PointCloud2>(
    "sensors_node/perceptions", crom::Options::with_capacity(8 * 1024 * 1024));
  EXPECT_EQ(perceptions.get(), nullptr);

  in_cycles(node, [&](crom::Cycle & cycle) {node.cycle(cycle);}, 2);
  const auto * cloud = perceptions.get();
  ASSERT_NE(cloud, nullptr);
  EXPECT_EQ(cloud->header.frame_id, "base_footprint");
  EXPECT_EQ(easynav::to_time(cloud->header.stamp), taken);
  pcl::PointCloud<pcl::PointXYZ> points;
  easynav::convert(*cloud, points);
  ASSERT_EQ(points.size(), 4u);
  // The first ray looks ahead: one metre from a laser that is half a metre ahead.
  EXPECT_NEAR(points[0].x, 1.5f, 1e-5);
  EXPECT_NEAR(points[0].z, 0.2f, 1e-5);
}

TEST_F(SensorsNodeTest, EveryPathOfItsLifeCanBeRepeated)
{
  SensorsNode node(with_laser().arguments());
  auto scans = driver_.connect_out<crom::sensor_msgs::msg::LaserScan>("scan");
  for (int i = 0; i < 3; ++i) {
    ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure)) << "round " << i;
    ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Activate)) << "round " << i;
    scans.set(scan_at(driver_.now(), 2 + i));
    cycle_rt(node);
    EXPECT_EQ(laser()->data.size(), 2u + i) << "round " << i;
    ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Deactivate)) << "round " << i;
    ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Cleanup)) << "round " << i;
  }
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure));
  easynav::make_transition(node, crom::Transition::Shutdown);
  EXPECT_EQ(node.state(), State::Finalized);
  // Over: a cycle reads nothing, and no sensor is left.
  in_rt_cycles(node, [&](crom::Cycle & cycle) {node.cycle_rt(cycle);});
  EXPECT_EQ(node.get_perception("laser1"), nullptr);
}

// ─── The perceptions on /perceptions/points ──────────────────────────────────────────────────

TEST_F(SensorsNodeTest, EachSensorPublishesItsPerceptionAndReadersKeepTheLatestOfEach)
{
  SensorsNode node(
    with_laser().set("sensors", std::vector<std::string>{"laser1", "laser2"})
    .set("laser2.topic", "scan2").set("laser2.type", "sensor_msgs/msg/LaserScan").arguments());
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure));
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Activate));
  crom::Component consumer("consumer", "/", Parameters().arguments());
  easynav::PointPerceptionsReader reader(consumer);
  auto scans = driver_.connect_out<crom::sensor_msgs::msg::LaserScan>("scan");
  auto scans2 = driver_.connect_out<crom::sensor_msgs::msg::LaserScan>("scan2");

  // Nothing yet: nothing published.
  cycle_rt(node);
  EXPECT_TRUE(reader.read().empty());

  const crom::Time taken = driver_.now();
  scans.set(scan_at(taken, 8));
  cycle_rt(node);
  ASSERT_EQ(reader.read().size(), 1u);
  EXPECT_EQ(reader.read()[0]->data.size(), 8u);
  EXPECT_EQ(reader.read()[0]->frame_id, "laser");
  EXPECT_EQ(reader.read()[0]->stamp, taken);
  EXPECT_TRUE(reader.read()[0]->valid);

  // The other one, each in its own: two perceptions, not one fused.
  auto scan2 = scan_at(taken + 1ms, 3);
  scan2.header.frame_id = "laser2";
  scans2.set(scan2);
  cycle_rt(node);
  const auto & both = reader.read();
  ASSERT_EQ(both.size(), 2u);
  std::set<std::string> frames;
  for (const auto & perception : both) {
    frames.insert(perception->frame_id);
  }
  EXPECT_EQ(frames, (std::set<std::string>{"laser", "laser2"}));

  // Nothing new: nothing is published again, and the reader keeps both.
  cycle_rt(node);
  EXPECT_EQ(reader.read().size(), 2u);

  // A new scan of the first one replaces its perception, not the other's.
  scans.set(scan_at(taken + 2ms, 5));
  cycle_rt(node);
  ASSERT_EQ(reader.read().size(), 2u);
  std::size_t points = 0;
  for (const auto & perception : reader.read()) {
    points += perception->data.size();
  }
  EXPECT_EQ(points, 5u + 3u);
}

TEST_F(SensorsNodeTest, AReaderLeavesOutThePerceptionsOfAWriterThatFellSilent)
{
  // Two sensors of points, as two writers: one goes on, the other one fell silent (a
  // process that hangs) and cannot publish its empty cloud.
  crom::Component consumer("consumer", "/", Parameters().arguments());
  easynav::PointPerceptionsReader reader(consumer, easynav::kPointPerceptionsTopic, 100ms);
  crom::Component silent("silent", "/", Parameters().arguments());
  auto silent_out = silent.connect_out<crom::sensor_msgs::msg::PointCloud2>(
    easynav::kPointPerceptionsTopic, crom::Options::with_capacity(1024 * 1024));
  auto alive = driver_.connect_out<crom::sensor_msgs::msg::PointCloud2>(
    easynav::kPointPerceptionsTopic, crom::Options::with_capacity(1024 * 1024));
  const crom::Time start = driver_.now();
  auto cloud = easynav::points_to_rosmsg(pcl::PointCloud<pcl::PointXYZ>(3, 1));
  cloud.header.frame_id = "silent";
  cloud.header.stamp = easynav::to_stamp(start);
  silent_out.set(cloud);
  cloud = easynav::points_to_rosmsg(pcl::PointCloud<pcl::PointXYZ>(5, 1));
  cloud.header.frame_id = "alive";
  cloud.header.stamp = easynav::to_stamp(start + 150ms);
  alive.set(cloud);

  // Without an instant: everything there is.
  EXPECT_EQ(reader.read().size(), 2u);
  // At an instant: only what is at most 100 ms old then.
  ASSERT_EQ(reader.read(start + 160ms).size(), 1u);
  EXPECT_EQ(reader.read(start + 160ms)[0]->frame_id, "alive");
  EXPECT_EQ(reader.read(start + 50ms).size(), 2u) << "both recent at that instant";
  EXPECT_EQ(reader.read(start + 100ms).size(), 2u) << "exactly 100 ms is still in";
  EXPECT_TRUE(reader.read(start + 300ms).empty()) << "both old";
  // The latest of each is still kept: a new one of the silent writer counts again.
  cloud.header.frame_id = "silent";
  cloud.header.stamp = easynav::to_stamp(start + 290ms);
  silent_out.set(cloud);
  ASSERT_EQ(reader.read(start + 300ms).size(), 1u);
  EXPECT_EQ(reader.read(start + 300ms)[0]->frame_id, "silent");

  // An age that is no age is refused.
  EXPECT_THROW(
    easynav::PointPerceptionsReader(consumer, easynav::kPointPerceptionsTopic, 0ms),
    std::invalid_argument);
  EXPECT_THROW(
    easynav::PointPerceptionsReader(consumer, easynav::kPointPerceptionsTopic, -1ms),
    std::invalid_argument);
}

TEST_F(SensorsNodeTest, AReaderLeavesOutPerceptionsOfAnotherClockAndSaysWhy)
{
  crom::Component consumer("consumer", "/", Parameters().arguments());
  easynav::PointPerceptionsReader reader(consumer, easynav::kPointPerceptionsTopic, 100ms);
  auto out = driver_.connect_out<crom::sensor_msgs::msg::PointCloud2>(
    easynav::kPointPerceptionsTopic, crom::Options::with_capacity(1024 * 1024));
  auto cloud = easynav::points_to_rosmsg(pcl::PointCloud<pcl::PointXYZ>(3, 1));
  cloud.header.frame_id = "laser";
  const crom::Time now = crom::Time() + 2h;

  // Stamped by a simulator (seconds since it started) and read on the system clock.
  cloud.header.stamp = easynav::to_stamp(crom::Time() + 5s);
  out.set(cloud);
  {
    easynav::testing::LogCapture log;
    EXPECT_TRUE(reader.read(now).empty());
    EXPECT_TRUE(reader.read(now).empty());
    EXPECT_EQ(log.count({"/perceptions/points", "left out", "different clocks", "crom clock"}), 1u)
      << "said once a second, with what to look at";
  }
  // The other way round: stamped ahead of now, by more than it may be old.
  cloud.header.stamp = easynav::to_stamp(now + 2h);
  out.set(cloud);
  EXPECT_TRUE(reader.read(now).empty()) << "no clock of ours is there yet";
  cloud.header.stamp = easynav::to_stamp(now + 150ms);
  out.set(cloud);
  EXPECT_TRUE(reader.read(now).empty()) << "150 ms ahead: more than 100 ms";
  cloud.header.stamp = easynav::to_stamp(now + 100ms);
  out.set(cloud);
  EXPECT_EQ(reader.read(now).size(), 1u) << "a sensor slightly ahead is still in";

  // Just old, not of another clock, a second later: said without the hint.
  const crom::Time later = now + 1100ms;
  cloud.header.stamp = easynav::to_stamp(later - 300ms);
  out.set(cloud);
  easynav::testing::LogCapture log;
  EXPECT_TRUE(reader.read(later).empty());
  EXPECT_EQ(log.count({"/perceptions/points", "0.30 s old", "left out"}), 1u);
  EXPECT_EQ(log.count({"different clocks"}), 0u);
}

TEST_F(SensorsNodeTest, APerceptionThatGrowsOldGoesOutEmptyOnceAndBackWithNewData)
{
  SensorsNode node(with_laser().set("forget_time", 0.05).arguments());
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure));
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Activate));
  crom::Component consumer("consumer", "/", Parameters().arguments());
  auto raw = consumer.connect_in<crom::sensor_msgs::msg::PointCloud2>("/perceptions/points");
  easynav::PointPerceptionsReader reader(consumer);
  auto scans = driver_.connect_out<crom::sensor_msgs::msg::LaserScan>("scan");

  scans.set(scan_at(driver_.now()));
  cycle_rt(node);
  ASSERT_TRUE(raw.updated());
  EXPECT_EQ(raw.get()->width, 8u);
  ASSERT_EQ(reader.read().size(), 1u);
  EXPECT_EQ(reader.read()[0]->data.size(), 8u);

  // Old: its points are not used any more, said once.
  std::this_thread::sleep_for(80ms);
  cycle_rt(node);
  ASSERT_TRUE(raw.updated());
  EXPECT_EQ(raw.get()->width, 0u);
  EXPECT_EQ(raw.get()->header.frame_id, "laser");
  ASSERT_EQ(reader.read().size(), 1u);
  EXPECT_TRUE(reader.read()[0]->data.empty());
  cycle_rt(node);
  EXPECT_FALSE(raw.updated()) << "empty once, not in every cycle";

  // New data: the points again.
  scans.set(scan_at(driver_.now(), 4));
  cycle_rt(node);
  ASSERT_TRUE(raw.updated());
  EXPECT_EQ(raw.get()->width, 4u);
  EXPECT_EQ(reader.read()[0]->data.size(), 4u);
}

TEST_F(SensorsNodeTest, WhileARequiredSensorHasNoRecentDataNoPerceptionIsPublished)
{
  // Two lasers: the first one required. Without it nothing is published, so that the
  // perceptions age and a controller with a contract on them is held.
  auto two = Parameters().set("sensors", std::vector<std::string>{"laser1", "laser2"})
    .set("laser1.topic", "scan").set("laser1.type", "sensor_msgs/msg/LaserScan")
    .set("laser1.required", true)
    .set("laser2.topic", "scan2").set("laser2.type", "sensor_msgs/msg/LaserScan")
    .set("forget_time", 0.05);
  SensorsNode node(two.arguments());
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure));
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Activate));
  crom::Component consumer("consumer", "/", Parameters().arguments());
  auto raw = consumer.connect_in<crom::sensor_msgs::msg::PointCloud2>("/perceptions/points");
  auto required = driver_.connect_out<crom::sensor_msgs::msg::LaserScan>("scan");
  auto other = driver_.connect_out<crom::sensor_msgs::msg::LaserScan>("scan2");
  const auto drain = [&] {
      std::size_t n = 0;
      raw.drain([&](const crom::sensor_msgs::msg::PointCloud2 &, const crom::SampleInfo &) {++n;});
      return n;
    };

  // Only the other one has data: the required one has none yet, and nothing goes out.
  easynav::testing::LogCapture log;
  other.set(scan_at(driver_.now()));
  cycle_rt(node);
  EXPECT_EQ(drain(), 0u) << "nothing without the required sensor";
  EXPECT_EQ(log.count({"Required sensor [laser1] has no recent data"}, "ERROR"), 1u);

  // Both: both go out.
  required.set(scan_at(driver_.now()));
  other.set(scan_at(driver_.now(), 4));
  cycle_rt(node);
  EXPECT_EQ(drain(), 2u);

  // The required one stops: once it is old, nothing goes out, whatever the other says.
  std::this_thread::sleep_for(80ms);
  other.set(scan_at(driver_.now(), 6));
  cycle_rt(node);
  cycle_rt(node);
  EXPECT_EQ(drain(), 0u) << "the other one is not enough";

  // It comes back: everything goes out again.
  required.set(scan_at(driver_.now()));
  other.set(scan_at(driver_.now(), 5));
  cycle_rt(node);
  EXPECT_EQ(drain(), 2u);

  // The other one, not required, stops: the required one goes on (and the other one says
  // once that its points are not used any more).
  std::this_thread::sleep_for(80ms);
  required.set(scan_at(driver_.now()));
  cycle_rt(node);
  EXPECT_EQ(drain(), 2u) << "the required one, and the other one empty";
  required.set(scan_at(driver_.now(), 3));
  cycle_rt(node);
  EXPECT_EQ(drain(), 1u);
}

TEST_F(SensorsNodeTest, ASensorOfAGroupPublishesOnTheTopicOfItsGroup)
{
  SensorsNode node(with_laser().set("laser1.group", "low").arguments());
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure));
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Activate));
  crom::Component consumer("consumer", "/", Parameters().arguments());
  easynav::PointPerceptionsReader ungrouped(consumer);
  easynav::PointPerceptionsReader low(consumer, "/perceptions/low");
  auto scans = driver_.connect_out<crom::sensor_msgs::msg::LaserScan>("scan");
  scans.set(scan_at(driver_.now()));
  cycle_rt(node);
  EXPECT_TRUE(ungrouped.read().empty());
  ASSERT_EQ(low.read().size(), 1u);
  EXPECT_EQ(low.read()[0]->data.size(), 8u);
}

TEST_F(SensorsNodeTest, AReaderMadeLaterGetsWhatTheSensorsLastSaid)
{
  SensorsNode node(with_laser().arguments());
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure));
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Activate));
  auto scans = driver_.connect_out<crom::sensor_msgs::msg::LaserScan>("scan");
  scans.set(scan_at(driver_.now()));
  cycle_rt(node);

  crom::Component consumer("consumer", "/", Parameters().arguments());
  easynav::PointPerceptionsReader reader(consumer);
  ASSERT_EQ(reader.read().size(), 1u);
  EXPECT_EQ(reader.read()[0]->data.size(), 8u);
}
