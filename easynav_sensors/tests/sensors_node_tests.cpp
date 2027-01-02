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
#include <limits>
#include <memory>
#include <optional>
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
#include "easynav_common/types/NavState.hpp"
#include "easynav_sensors/SensorsNode.hpp"
#include "easynav_sensors/types/OdometryPerception.hpp"
#include "easynav_sensors/types/PointPerception.hpp"

using crom::diagnostic_msgs::msg::DiagnosticArray;
using crom::diagnostic_msgs::msg::DiagnosticStatus;
using easynav::NavState;
using easynav::PointPerception;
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

// A cloud of 16 points in a diagonal, taken at `stamp` by "base_lidar3d".
crom::sensor_msgs::msg::PointCloud2 cloud_at(crom::Time stamp)
{
  pcl::PointCloud<pcl::PointXYZ> points;
  for (int i = 0; i < 16; ++i) {
    points.points.emplace_back(static_cast<float>(i), static_cast<float>(i), 0.0f);
  }
  points.width = 16;
  points.height = 1;
  auto msg = easynav::points_to_rosmsg(points);
  msg.header.frame_id = "base_lidar3d";
  msg.header.stamp = easynav::to_stamp(stamp);
  return msg;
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

  // The robot stands still: the odometry says so at every instant.
  static void tell_robot_still(crom::TfBroadcaster & told)
  {
    told.send_static("odom", "base_footprint", crom::Transform::from_translation(0, 0, 0));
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

  // One real-time cycle of the node; whether it says a sensor that triggers has new data.
  bool news(SensorsNode & node)
  {
    node_ = &node;
    bool arrived = false;
    in_rt_cycles(node, [&](crom::Cycle & cycle) {arrived = node.cycle_rt(cycle);});
    return arrived;
  }

  // The NavState of `node` as a plugin of another node sees it at the start of a cycle.
  NavState & seen(SensorsNode & node)
  {
    if (seen_of_ != &node) {
      seen_.emplace(node.nav_state().main().view("reader"));
      seen_of_ = &node;
    }
    seen_->begin_cycle();
    return *seen_;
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
  std::optional<NavState> seen_;
  SensorsNode * seen_of_ {nullptr};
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
  EXPECT_EQ(node.nav_state().main().owner(), "sensors_node");
  EXPECT_EQ(node.nav_state().rt().owner(), "sensors_node");
}

TEST_F(SensorsNodeTest, WithoutSensorsItConfiguresAndReportsThatAllIsUpToDate)
{
  SensorsNode node(Parameters().arguments());
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure));
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Activate));
  EXPECT_FALSE(seen(node).has("diagnostics.sensors")) << "nothing before the first cycle";
  EXPECT_FALSE(news(node));
  ASSERT_TRUE(diagnostic());
  EXPECT_EQ(diagnostic()->level, DiagnosticStatus::OK);
  // In the NavState too, in the group of the diagnostics.
  ASSERT_TRUE(seen(node).has("diagnostics.sensors"));
  const auto & status = seen(node).get<DiagnosticStatus>("diagnostics.sensors");
  EXPECT_EQ(status, *diagnostic());
  EXPECT_EQ(status.message, "Sensor data up to date");
  EXPECT_EQ(
    seen(node).get_group_keys("diagnostics"), (std::vector<std::string>{"diagnostics.sensors"}));
  in_cycles(node, [&](crom::Cycle & cycle) {node.cycle(cycle);}, 2);
  EXPECT_TRUE(easynav::get_by_type<PointPerception>(seen(node)).empty());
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
    // An odometry left under no key.
    Parameters().set("sensors", one).set("s1.topic", "t").set("s1.type", "nav_msgs/msg/Odometry")
    .set("s1.nav_state_key", ""),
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
    .set("laser1.group", "front")
    .set("broken.topic", "t").set("broken.type", "no/such/Type").arguments());
  EXPECT_FALSE(easynav::make_transition(node, crom::Transition::Configure));
  // Nothing of the good one is left: a cycle reads nothing, and its group was not made.
  cycle_rt(node);
  EXPECT_EQ(laser(), nullptr);
  EXPECT_FALSE(seen(node).has("laser1"));
  EXPECT_FALSE(seen(node).has_group("front"));
}

TEST_F(SensorsNodeTest, AScanIsReadInTheCycleAfterItArrives)
{
  SensorsNode node(with_laser().arguments());
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure));
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Activate));
  auto scans = driver_.connect_out<crom::sensor_msgs::msg::LaserScan>("scan");

  // Nothing arrived: the perception is there, with nothing in it, and not in the NavState.
  cycle_rt(node);
  ASSERT_NE(laser(), nullptr);
  EXPECT_FALSE(laser()->valid);
  EXPECT_TRUE(laser()->data.empty());
  EXPECT_FALSE(seen(node).has("laser1"));
  ASSERT_TRUE(diagnostic());
  EXPECT_EQ(diagnostic()->level, DiagnosticStatus::WARN);
  EXPECT_NE(diagnostic()->message.find("No data yet from: laser1"), std::string::npos);
  EXPECT_EQ(seen(node).get<DiagnosticStatus>("diagnostics.sensors"), *diagnostic());

  const crom::Time taken = driver_.now();
  scans.set(scan_at(taken, 8));
  cycle_rt(node);
  EXPECT_TRUE(laser()->valid);
  EXPECT_EQ(laser()->data.size(), 8u);
  EXPECT_EQ(laser()->frame_id, "laser");
  EXPECT_EQ(laser()->stamp, taken);
  EXPECT_EQ(diagnostic()->level, DiagnosticStatus::OK);
  EXPECT_EQ(seen(node).get<DiagnosticStatus>("diagnostics.sensors").level, DiagnosticStatus::OK);
  // Under the name of the sensor in the NavState: a value of its own, not the handler's.
  ASSERT_TRUE(seen(node).has("laser1"));
  {
    const auto & left = seen(node).get<PointPerception>("laser1");
    EXPECT_NE(&left, laser().get());
    EXPECT_TRUE(left.valid);
    EXPECT_FALSE(left.new_data);
    EXPECT_EQ(left.data.size(), 8u);
    EXPECT_FLOAT_EQ(left.data.points[0].x, 1.0f);
    EXPECT_EQ(left.frame_id, "laser");
    EXPECT_EQ(left.stamp, taken);
  }

  // Several between two cycles: the latest one is what there is.
  scans.set(scan_at(taken + 1ms, 3));
  scans.set(scan_at(taken + 2ms, 5));
  EXPECT_TRUE(news(node));
  EXPECT_FALSE(news(node)) << "several messages between two cycles are new once";
  EXPECT_EQ(laser()->data.size(), 5u);
  EXPECT_EQ(laser()->stamp, taken + 2ms);
  EXPECT_EQ(seen(node).get<PointPerception>("laser1").data.size(), 5u);
  EXPECT_EQ(seen(node).get<PointPerception>("laser1").stamp, taken + 2ms);
  // Nothing new: what it had stays, the same object for whoever kept it.
  const auto before = laser();
  cycle_rt(node);
  EXPECT_EQ(laser(), before);
  EXPECT_EQ(laser()->data.size(), 5u);
  EXPECT_EQ(seen(node).get<PointPerception>("laser1").data.size(), 5u);
}

TEST_F(SensorsNodeTest, CycleRtTellsWhetherASensorThatTriggersHasNewData)
{
  SensorsNode node(
    with_laser().set("sensors", std::vector<std::string>{"laser1", "laser2", "wheels"})
    .set("laser2.topic", "scan2").set("laser2.type", "sensor_msgs/msg/LaserScan")
    .set("laser2.trigger", false)
    .set("wheels.topic", "odom").set("wheels.type", "nav_msgs/msg/Odometry").arguments());
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure));
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Activate));
  auto scans = driver_.connect_out<crom::sensor_msgs::msg::LaserScan>("scan");
  auto scans2 = driver_.connect_out<crom::sensor_msgs::msg::LaserScan>("scan2");
  auto odometry = driver_.connect_out<crom::nav_msgs::msg::Odometry>("odom");

  EXPECT_FALSE(news(node)) << "nothing arrived";
  scans.set(scan_at(driver_.now()));
  EXPECT_TRUE(news(node));
  EXPECT_FALSE(news(node)) << "once per message";
  // The sensor that does not trigger: its data is left all the same.
  scans2.set(scan_at(driver_.now(), 3));
  EXPECT_FALSE(news(node));
  EXPECT_EQ(seen(node).get<PointPerception>("laser2").data.size(), 3u);
  crom::nav_msgs::msg::Odometry odom;
  odom.header.stamp = easynav::to_stamp(driver_.now());
  odometry.set(odom);
  EXPECT_TRUE(news(node)) << "odometry triggers too";
  scans.set(scan_at(driver_.now()));
  scans2.set(scan_at(driver_.now()));
  EXPECT_TRUE(news(node)) << "one that triggers among those that arrived";
  EXPECT_FALSE(news(node));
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
  EXPECT_TRUE(seen(node).get<PointPerception>("laser1").valid);
  EXPECT_EQ(diagnostic()->level, DiagnosticStatus::OK);

  std::this_thread::sleep_for(80ms);
  cycle_rt(node);
  EXPECT_FALSE(laser()->valid) << "nobody uses it";
  EXPECT_EQ(laser()->data.size(), 8u) << "the data is still there";
  EXPECT_FALSE(seen(node).get<PointPerception>("laser1").valid) << "nor in the NavState";
  EXPECT_EQ(seen(node).get<PointPerception>("laser1").data.size(), 8u);
  EXPECT_EQ(diagnostic()->level, DiagnosticStatus::WARN);
  EXPECT_NE(diagnostic()->message.find("from: laser1"), std::string::npos);
  ASSERT_EQ(diagnostic()->values.size(), 2u);
  EXPECT_EQ(diagnostic()->values[0].key, "stale");
  EXPECT_EQ(diagnostic()->values[0].value, "laser1");
  EXPECT_EQ(diagnostic()->hardware_id, "sensors_node");
  EXPECT_EQ(seen(node).get<DiagnosticStatus>("diagnostics.sensors"), *diagnostic());
  // Told once, not in every cycle.
  cycle_rt(node);
  cycle_rt(node);
  EXPECT_EQ(log.count({"No data for more than", "laser1"}), 1u);

  // New data: valid again, and that is told too.
  scans.set(scan_at(driver_.now()));
  cycle_rt(node);
  EXPECT_TRUE(laser()->valid);
  EXPECT_TRUE(seen(node).get<PointPerception>("laser1").valid);
  EXPECT_EQ(diagnostic()->level, DiagnosticStatus::OK);
  EXPECT_EQ(seen(node).get<DiagnosticStatus>("diagnostics.sensors").level, DiagnosticStatus::OK);

  // A message that is already old when it arrives is not fresh data, however new it is.
  std::this_thread::sleep_for(80ms);
  scans.set(scan_at(driver_.now() - 60ms, 3));
  cycle_rt(node);
  EXPECT_EQ(laser()->data.size(), 3u) << "it is the latest there is";
  EXPECT_FALSE(laser()->valid);
  EXPECT_EQ(seen(node).get<PointPerception>("laser1").data.size(), 3u);
  EXPECT_FALSE(seen(node).get<PointPerception>("laser1").valid);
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
  EXPECT_FALSE(seen(node).get<PointPerception>("laser1").valid);
  EXPECT_EQ(diagnostic()->level, DiagnosticStatus::WARN);
  EXPECT_NE(diagnostic()->message.find("different clocks"), std::string::npos);
  EXPECT_EQ(log.count({"No data for more than", "laser1", "crom clock"}), 1u);

  // Stamped far ahead: not fresh data either.
  scans.set(scan_at(driver_.now() + 1h, 4));
  cycle_rt(node);
  EXPECT_EQ(laser()->data.size(), 4u);
  EXPECT_FALSE(laser()->valid);
  EXPECT_FALSE(seen(node).get<PointPerception>("laser1").valid);
  // Slightly ahead (a sensor clock a bit fast) is still fresh, and the one far ahead does
  // not stay as if it were the newest: time went back to the present.
  scans.set(scan_at(driver_.now() + 10ms, 2));
  cycle_rt(node);
  EXPECT_EQ(laser()->data.size(), 2u);
  EXPECT_TRUE(laser()->valid);
  EXPECT_EQ(seen(node).get<PointPerception>("laser1").data.size(), 2u);
  EXPECT_TRUE(seen(node).get<PointPerception>("laser1").valid);
  EXPECT_EQ(diagnostic()->level, DiagnosticStatus::OK);
}

TEST_F(SensorsNodeTest, OnlyTheSilentSensorIsInvalidated)
{
  SensorsNode node(
    with_laser().set("sensors", std::vector<std::string>{"laser1", "rear", "wheels"})
    .set("rear.topic", "scan2").set("rear.type", "sensor_msgs/msg/LaserScan")
    .set("wheels.topic", "odom").set("wheels.type", "nav_msgs/msg/Odometry")
    .set("forget_time", 0.05).arguments());
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure));
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Activate));
  auto front = driver_.connect_out<crom::sensor_msgs::msg::LaserScan>("scan");
  auto rear = driver_.connect_out<crom::sensor_msgs::msg::LaserScan>("scan2");
  const auto value = [&](const std::string & key) {
      for (const auto & kv : seen(node).get<DiagnosticStatus>("diagnostics.sensors").values) {
        if (kv.key == key) {return kv.value;}
      }
      return std::string("?");
    };
  front.set(scan_at(driver_.now()));
  rear.set(scan_at(driver_.now()));
  cycle_rt(node);
  EXPECT_EQ(value("no_data"), "wheels") << "an odometry is checked too";
  EXPECT_EQ(value("stale"), "");

  // Only the front keeps publishing.
  std::this_thread::sleep_for(80ms);
  front.set(scan_at(driver_.now()));
  cycle_rt(node);
  EXPECT_TRUE(seen(node).get<PointPerception>("laser1").valid);
  EXPECT_FALSE(seen(node).get<PointPerception>("rear").valid);
  EXPECT_EQ(value("stale"), "rear");
  EXPECT_EQ(value("no_data"), "wheels");
  EXPECT_FALSE(seen(node).has("wheels")) << "no odometry arrived: none left";
}

TEST_F(SensorsNodeTest, TheDiagnosticIsOnlyWrittenOnChanges)
{
  SensorsNode node(with_laser().arguments());
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure));
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Activate));
  cycle_rt(node);
  auto marked = seen(node).get<DiagnosticStatus>("diagnostics.sensors");
  marked.message = "marker";
  // Written as the node itself: the only writer of the key.
  NavState as_node = node.nav_state().main().view("sensors_node");
  as_node.set("diagnostics.sensors", marked);

  cycle_rt(node);
  cycle_rt(node);
  EXPECT_EQ(seen(node).get<DiagnosticStatus>("diagnostics.sensors").message, "marker")
    << "unchanged: not written again";
  // A change is written.
  auto scans = driver_.connect_out<crom::sensor_msgs::msg::LaserScan>("scan");
  scans.set(scan_at(driver_.now()));
  cycle_rt(node);
  EXPECT_EQ(
    seen(node).get<DiagnosticStatus>("diagnostics.sensors").message, "Sensor data up to date");
}

TEST_F(SensorsNodeTest, ReconfiguringStartsOver)
{
  SensorsNode node(with_laser().arguments());
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure));
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Activate));
  cycle_rt(node);
  ASSERT_EQ(seen(node).get<DiagnosticStatus>("diagnostics.sensors").level, DiagnosticStatus::WARN);

  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Deactivate));
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Cleanup));
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure));
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Activate));
  // Marked, to see that it is reported again although nothing changed for the sensor.
  auto marked = seen(node).get<DiagnosticStatus>("diagnostics.sensors");
  marked.message = "marker";
  NavState as_node = node.nav_state().main().view("sensors_node");
  as_node.set("diagnostics.sensors", marked);
  cycle_rt(node);
  EXPECT_NE(
    seen(node).get<DiagnosticStatus>("diagnostics.sensors").message.find("No data yet from"),
    std::string::npos) << "reported again after reconfiguring";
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

TEST_F(SensorsNodeTest, OdometryIsStoredAsAnOdometryMessage)
{
  SensorsNode node(
    Parameters().set("sensors", std::vector<std::string>{"wheels"})
    .set("wheels.topic", "odom").set("wheels.type", "nav_msgs/msg/Odometry").arguments());
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure));
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Activate));
  auto odometry = driver_.connect_out<crom::nav_msgs::msg::Odometry>("odom");
  // The topic the port gave the robot pose on is no more.
  auto pose = driver_.connect_in<crom::nav_msgs::msg::Odometry>("odometry/filtered");

  // Nothing arrived: nothing left.
  cycle_rt(node);
  EXPECT_FALSE(seen(node).has("wheels"));

  crom::nav_msgs::msg::Odometry odom;
  odom.header.frame_id = "odom";
  odom.child_frame_id = "base_footprint";
  odom.header.stamp = easynav::to_stamp(driver_.now());
  odom.pose.pose.position.x = 1.25;
  odom.pose.covariance[0] = 0.5;
  odom.twist.twist.linear.x = 0.3;
  odometry.set(odom);
  cycle_rt(node);
  // Under the name of the sensor: the message as it arrived, not the perception.
  ASSERT_TRUE(seen(node).has("wheels"));
  EXPECT_EQ(seen(node).get<crom::nav_msgs::msg::Odometry>("wheels"), odom);
  EXPECT_TRUE(seen(node).keys_of<easynav::OdometryPerception>().empty());
  EXPECT_FALSE(seen(node).has("robot_pose"));
  EXPECT_FALSE(pose.has_writer());
  EXPECT_EQ(pose.get(), nullptr);
}

TEST_F(SensorsNodeTest, OdometryCanBeStoredUnderAnotherKey)
{
  SensorsNode node(
    Parameters().set("sensors", std::vector<std::string>{"wheels"})
    .set("wheels.topic", "odom").set("wheels.type", "nav_msgs/msg/Odometry")
    .set("wheels.nav_state_key", "wheel_odometry").arguments());
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure));
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Activate));
  auto odometry = driver_.connect_out<crom::nav_msgs::msg::Odometry>("odom");
  crom::nav_msgs::msg::Odometry odom;
  odom.header.stamp = easynav::to_stamp(driver_.now());
  odom.pose.pose.position.y = -2.0;
  odometry.set(odom);
  cycle_rt(node);
  ASSERT_TRUE(seen(node).has("wheel_odometry"));
  EXPECT_DOUBLE_EQ(
    seen(node).get<crom::nav_msgs::msg::Odometry>("wheel_odometry").pose.pose.position.y, -2.0);
  EXPECT_FALSE(seen(node).has("wheels"));

  // The key may be the name of the topic it comes from: a key is not a topic.
  SensorsNode same(
    Parameters().set("sensors", std::vector<std::string>{"wheels"})
    .set("wheels.topic", "odom").set("wheels.type", "nav_msgs/msg/Odometry")
    .set("wheels.nav_state_key", "odom").arguments());
  ASSERT_TRUE(easynav::make_transition(same, crom::Transition::Configure));
  ASSERT_TRUE(easynav::make_transition(same, crom::Transition::Activate));
  odom.header.stamp = easynav::to_stamp(driver_.now());
  odometry.set(odom);
  cycle_rt(same);
  EXPECT_TRUE(seen(same).has("odom"));
}

TEST_F(SensorsNodeTest, OdometryThatIsALocalizationIsGivenAsTheRobotPose)
{
  // "nav_state_key: robot_pose": the sensor in the place of the localizer.
  SensorsNode node(
    Parameters().set("sensors", std::vector<std::string>{"wheels"})
    .set("wheels.topic", "odom").set("wheels.type", "nav_msgs/msg/Odometry")
    .set("wheels.nav_state_key", "robot_pose").arguments());
  // The state of the whole system: the localizer node left its first pose already.
  NavState state;
  node.use_nav_state(state);
  NavState localizer = state.view("localizer_node");
  crom::nav_msgs::msg::Odometry first;
  first.header.frame_id = "first";
  localizer.set("robot_pose", first);
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure));
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Activate));
  auto odometry = driver_.connect_out<crom::nav_msgs::msg::Odometry>("odom");
  const auto pose = [&]() -> const crom::nav_msgs::msg::Odometry & {
      localizer.begin_cycle();
      return localizer.get<crom::nav_msgs::msg::Odometry>("robot_pose");
    };

  // Nothing arrived: nothing given.
  cycle_rt(node);
  EXPECT_EQ(pose().header.frame_id, "first");

  crom::nav_msgs::msg::Odometry odom;
  odom.header.frame_id = "map";
  odom.child_frame_id = "base_footprint";
  odom.header.stamp = easynav::to_stamp(driver_.now());
  odom.pose.pose.position.x = 1.25;
  odom.pose.covariance[0] = 0.5;
  odom.twist.twist.linear.x = 0.3;
  odometry.set(odom);
  {
    easynav::testing::LogCapture log;
    cycle_rt(node);
    EXPECT_EQ(log.count({"could not be left in the NavState"}, "ERROR"), 0u)
      << "a key of two writers";
  }
  EXPECT_EQ(pose(), odom) << "as it arrived";
  EXPECT_FALSE(state.view("reader").has("wheels"));

  // Given once per message: what another writer says meanwhile is not written over.
  localizer.set("robot_pose", first);
  cycle_rt(node);
  EXPECT_EQ(pose().header.frame_id, "first");
  odom.pose.pose.position.x = 1.5;
  odom.header.stamp = easynav::to_stamp(driver_.now());
  odometry.set(odom);
  cycle_rt(node);
  EXPECT_DOUBLE_EQ(pose().pose.pose.position.x, 1.5);
}

TEST_F(SensorsNodeTest, AKeySomebodyElseWritesRefusesTheConfigurationAndSaysWhose)
{
  // Each sensor declares its key when the node configures: one that another node took, or
  // whose type it would change, is said, and nothing is left half configured.
  for (const char * taken : {"laser1", "wheels"}) {
    SensorsNode node(
      with_laser().set("sensors", std::vector<std::string>{"laser1", "laser2", "wheels"})
      .set("laser2.topic", "scan2").set("laser2.type", "sensor_msgs/msg/LaserScan")
      .set("wheels.topic", "odom").set("wheels.type", "nav_msgs/msg/Odometry").arguments());
    NavState state;
    node.use_nav_state(state);
    NavState other = state.view("planner_node");
    if (std::string(taken) == "laser1") {
      other.set("laser1", PointPerception());
    } else {
      other.set("wheels", 7);
    }
    easynav::testing::LogCapture log;
    EXPECT_FALSE(easynav::make_transition(node, crom::Transition::Configure)) << taken;
    EXPECT_EQ(node.state(), State::Unconfigured) << taken;
    // Taken by another writer, or of another type.
    EXPECT_EQ(
      log.count({"Failed to load perception handler plugin", taken}, "ERROR"), 1u) << taken;
    const bool laser = std::string(taken) == "laser1";
    EXPECT_EQ(log.count({"Another writer", "planner_node"}, "ERROR"), laser ? 1u : 0u);
    EXPECT_EQ(log.count({"Type mismatch", "wheels"}, "ERROR"), laser ? 0u : 1u);
  }
}

TEST_F(SensorsNodeTest, SensorsOfAGroupAreAGroupOfTheNavState)
{
  SensorsNode node(
    with_laser().set("sensors", std::vector<std::string>{"laser2", "laser1", "laser3", "wheels"})
    .set("laser1.group", "front").set("laser2.group", "front")
    .set("laser2.topic", "scan2").set("laser2.type", "sensor_msgs/msg/LaserScan")
    .set("laser3.topic", "scan3").set("laser3.type", "sensor_msgs/msg/LaserScan")
    .set("wheels.topic", "odom").set("wheels.type", "nav_msgs/msg/Odometry").arguments());
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure));
  // The group is there from the configuration, in the order of "sensors".
  ASSERT_TRUE(seen(node).has_group("front"));
  EXPECT_EQ(seen(node).get_group_keys("front"), (std::vector<std::string>{"laser2", "laser1"}));
  EXPECT_EQ(
    seen(node).get_group_names(), (std::vector<std::string>{"diagnostics", "front"}))
    << "and that of its diagnostic, declared too";
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Activate));
  auto scan1 = driver_.connect_out<crom::sensor_msgs::msg::LaserScan>("scan");
  auto scan2 = driver_.connect_out<crom::sensor_msgs::msg::LaserScan>("scan2");
  auto scan3 = driver_.connect_out<crom::sensor_msgs::msg::LaserScan>("scan3");
  auto odometry = driver_.connect_out<crom::nav_msgs::msg::Odometry>("odom");

  // No data yet: nothing to read of the group, and that is no error.
  cycle_rt(node);
  EXPECT_TRUE(easynav::get_group<PointPerception>(seen(node), "front").empty());
  EXPECT_TRUE(easynav::get_no_group<PointPerception>(seen(node)).empty());

  const crom::Time taken = driver_.now();
  scan1.set(scan_at(taken, 2));
  cycle_rt(node);
  ASSERT_EQ(easynav::get_group<PointPerception>(seen(node), "front").size(), 1u)
    << "the one that has data";
  scan2.set(scan_at(taken, 3));
  scan3.set(scan_at(taken, 4));
  crom::nav_msgs::msg::Odometry odom;
  odom.header.stamp = easynav::to_stamp(taken);
  odometry.set(odom);
  cycle_rt(node);

  NavState & nav_state = seen(node);
  const auto front = easynav::get_group<PointPerception>(nav_state, "front");
  ASSERT_EQ(front.size(), 2u) << "laser2 and laser1";
  EXPECT_EQ(front[0]->data.size(), 3u);
  EXPECT_EQ(front[1]->data.size(), 2u);
  const auto others = easynav::get_no_group<PointPerception>(nav_state);
  ASSERT_EQ(others.size(), 1u) << "laser3: no odometry among the points";
  EXPECT_EQ(others.front()->data.size(), 4u);
  EXPECT_EQ(easynav::get_by_type<PointPerception>(nav_state).size(), 3u);
  EXPECT_EQ(easynav::get_point_perceptions(nav_state).size(), 1u);
  EXPECT_EQ(easynav::get_point_perceptions(nav_state, "front").size(), 2u);
  EXPECT_TRUE(easynav::get_point_perceptions(nav_state, "rear").empty()) << "no such group";
  // Not copies: the values of the NavState themselves.
  EXPECT_EQ(front[1].get(), &nav_state.get<PointPerception>("laser1"));
  EXPECT_EQ(others[0].get(), &nav_state.get<PointPerception>("laser3"));
  // The official way of reading a group works too (it copies).
  EXPECT_EQ(nav_state.get_group<PointPerception>("front").size(), 2u);
}

TEST_F(SensorsNodeTest, ThePointsOfEverySensorArePublishedWhileSomebodyLooks)
{
  SensorsNode node(
    with_laser().set("sensors", std::vector<std::string>{"laser1", "laser2"})
    .set("laser2.topic", "scan2").set("laser2.type", "sensor_msgs/msg/LaserScan")
    .set("laser2.group", "rear").set("forget_time", 0.5).arguments());
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure));
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Activate));
  auto scans = driver_.connect_out<crom::sensor_msgs::msg::LaserScan>("scan");
  auto scans2 = driver_.connect_out<crom::sensor_msgs::msg::LaserScan>("scan2");
  auto told = driver_.tf_broadcaster();
  const crom::Time taken = driver_.now();
  // The laser is ahead of the robot.
  told.send_static("base_footprint", "laser", crom::Transform::from_translation(0.5, 0.0, 0.2));
  tell_robot_still(told);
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

  // The sensors of a group are among them: every sensor of points.
  scans2.set(scan_at(driver_.now(), 3));
  cycle_rt(node);
  in_cycles(node, [&](crom::Cycle & cycle) {node.cycle(cycle);}, 1);
  ASSERT_NE(perceptions.get(), nullptr);
  EXPECT_EQ(perceptions.get()->width, 4u + 3u);
  // The points of one that grew old are not: only those of the other one.
  std::this_thread::sleep_for(600ms);
  scans2.set(scan_at(driver_.now(), 3));
  cycle_rt(node);
  in_cycles(node, [&](crom::Cycle & cycle) {node.cycle(cycle);}, 1);
  EXPECT_EQ(perceptions.get()->width, 3u);
  // The perceptions in the NavState are as they were: fusing changes nothing of them.
  EXPECT_EQ(seen(node).get<PointPerception>("laser1").data.size(), 4u);
  EXPECT_FLOAT_EQ(seen(node).get<PointPerception>("laser1").data.points[0].x, 1.0f);
}

TEST_F(SensorsNodeTest, ThePointsPublishedAreWhereTheRobotIsAtTheNewestStamp)
{
  SensorsNode node(
    with_laser().set("sensors", std::vector<std::string>{"laser1", "laser2"})
    .set("laser2.topic", "scan2").set("laser2.type", "sensor_msgs/msg/LaserScan")
    .set("forget_time", 10.0).arguments());
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure));
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Activate));
  auto scans = driver_.connect_out<crom::sensor_msgs::msg::LaserScan>("scan");
  auto scans2 = driver_.connect_out<crom::sensor_msgs::msg::LaserScan>("scan2");
  auto told = driver_.tf_broadcaster();
  crom::Component viewer("viewer", "/", Parameters().arguments());
  auto perceptions = viewer.connect_in<crom::sensor_msgs::msg::PointCloud2>(
    "sensors_node/perceptions", crom::Options::with_capacity(8 * 1024 * 1024));
  const auto published = [&] {
      in_cycles(node, [&](crom::Cycle & cycle) {node.cycle(cycle);}, 2);
      pcl::PointCloud<pcl::PointXYZ> points;
      if (const auto * cloud = perceptions.get()) {easynav::convert(*cloud, points);}
      return points;
    };

  // The laser is half a metre ahead of a robot that advances half a metre in 100 ms.
  const crom::Time taken = driver_.now() - 1s;
  told.send_static("base_footprint", "laser", crom::Transform::from_translation(0.5, 0.0, 0.2));
  told.send("odom", "base_footprint", taken, crom::Transform::from_translation(0.0, 0, 0));
  told.send("odom", "base_footprint", taken + 100ms, crom::Transform::from_translation(0.5, 0, 0));

  // One sensor: its points as it saw them, at its stamp.
  scans.set(scan_at(taken, 4));
  cycle_rt(node);
  auto points = published();
  ASSERT_EQ(points.size(), 4u);
  EXPECT_NEAR(points[0].x, 1.5f, 1e-5);
  EXPECT_EQ(easynav::to_time(perceptions.get()->header.stamp), taken);

  // The other one sees the same 100 ms later, half a metre further: the cloud is of then, and
  // what the first saw is half a metre closer to the robot.
  scans2.set(scan_at(taken + 100ms, 3));
  cycle_rt(node);
  points = published();
  ASSERT_EQ(points.size(), 4u + 3u);
  EXPECT_EQ(easynav::to_time(perceptions.get()->header.stamp), taken + 100ms);
  EXPECT_NEAR(points[0].x, 1.0f, 1e-5);
  EXPECT_NEAR(points[0].z, 0.2f, 1e-5);
  EXPECT_NEAR(points[4].x, 1.5f, 1e-5);

  // A scan from beyond the odometry: nothing says where the robot is then, nothing is told.
  scans2.set(scan_at(taken + 500ms, 3));
  cycle_rt(node);
  points = published();
  EXPECT_EQ(easynav::to_time(perceptions.get()->header.stamp), taken + 100ms) << "the one before";

  // The odometry of then arrives (the robot went back to where it started): all of it again.
  told.send("odom", "base_footprint", taken + 500ms, crom::Transform::from_translation(0, 0, 0));
  cycle_rt(node);
  points = published();
  ASSERT_EQ(points.size(), 4u + 3u);
  EXPECT_EQ(easynav::to_time(perceptions.get()->header.stamp), taken + 500ms);
  EXPECT_NEAR(points[0].x, 1.5f, 1e-5);
  EXPECT_NEAR(points[4].x, 1.5f, 1e-5);
  // The perceptions in the NavState are as they were, each with its stamp.
  EXPECT_EQ(seen(node).get<PointPerception>("laser1").stamp, taken);
  EXPECT_FLOAT_EQ(seen(node).get<PointPerception>("laser1").data.points[0].x, 1.0f);
}

TEST_F(SensorsNodeTest, EveryPathOfItsLifeCanBeRepeated)
{
  SensorsNode node(with_laser().set("laser1.group", "front").arguments());
  auto scans = driver_.connect_out<crom::sensor_msgs::msg::LaserScan>("scan");
  for (int i = 0; i < 3; ++i) {
    ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure)) << "round " << i;
    ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Activate)) << "round " << i;
    EXPECT_EQ(seen(node).get_group_keys("front"), (std::vector<std::string>{"laser1"}));
    scans.set(scan_at(driver_.now(), 2 + i));
    cycle_rt(node);
    EXPECT_EQ(laser()->data.size(), 2u + i) << "round " << i;
    EXPECT_TRUE(seen(node).get<PointPerception>("laser1").valid) << "round " << i;
    EXPECT_EQ(seen(node).get<PointPerception>("laser1").data.size(), 2u + i) << "round " << i;
    EXPECT_EQ(easynav::get_group<PointPerception>(seen(node), "front").size(), 1u);
    ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Deactivate)) << "round " << i;
    ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Cleanup)) << "round " << i;
    // What it left is of no sensor any more: not valid, and in no group.
    EXPECT_FALSE(seen(node).get<PointPerception>("laser1").valid) << "round " << i;
    EXPECT_TRUE(seen(node).get_group_keys("front").empty()) << "round " << i;
    EXPECT_TRUE(easynav::get_group<PointPerception>(seen(node), "front").empty());
  }
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure));
  easynav::make_transition(node, crom::Transition::Shutdown);
  EXPECT_EQ(node.state(), State::Finalized);
  // Over: a cycle reads nothing, and no sensor is left.
  in_rt_cycles(node, [&](crom::Cycle & cycle) {EXPECT_FALSE(node.cycle_rt(cycle));});
  EXPECT_EQ(node.get_perception("laser1"), nullptr);
  EXPECT_FALSE(seen(node).get<PointPerception>("laser1").valid);
}

// ─── The perceptions in the NavState ─────────────────────────────────────────────────────────

TEST_F(SensorsNodeTest, EachSensorLeavesItsPerceptionAndReadersSeeTheLatestOfEach)
{
  SensorsNode node(
    with_laser().set("sensors", std::vector<std::string>{"laser1", "laser2"})
    .set("laser2.topic", "scan2").set("laser2.type", "sensor_msgs/msg/LaserScan").arguments());
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure));
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Activate));
  // What a plugin keeps, and reads in each of its updates.
  easynav::PointPerceptionsReader reader;
  auto scans = driver_.connect_out<crom::sensor_msgs::msg::LaserScan>("scan");
  auto scans2 = driver_.connect_out<crom::sensor_msgs::msg::LaserScan>("scan2");

  // Nothing yet: nothing left.
  cycle_rt(node);
  EXPECT_TRUE(reader.read(seen(node)).empty());

  const crom::Time taken = driver_.now();
  scans.set(scan_at(taken, 8));
  cycle_rt(node);
  ASSERT_EQ(reader.read(seen(node)).size(), 1u);
  {
    const easynav::PointPerceptions & one = reader.read(seen(node));
    EXPECT_EQ(one[0]->data.size(), 8u);
    EXPECT_EQ(one[0]->frame_id, "laser");
    EXPECT_EQ(one[0]->stamp, taken);
    EXPECT_TRUE(one[0]->valid);
  }

  // The other one, each in its own: two perceptions, not one fused.
  auto scan2 = scan_at(taken + 1ms, 3);
  scan2.header.frame_id = "laser2";
  scans2.set(scan2);
  cycle_rt(node);
  {
    const auto & both = reader.read(seen(node));
    ASSERT_EQ(both.size(), 2u);
    EXPECT_EQ(both[0]->frame_id, "laser") << "sorted by the name of the sensor";
    EXPECT_EQ(both[1]->frame_id, "laser2");
  }

  // Nothing new: nothing is set again, and the reader sees both.
  cycle_rt(node);
  EXPECT_EQ(reader.read(seen(node)).size(), 2u);

  // A new scan of the first one replaces its perception, not the other's.
  scans.set(scan_at(taken + 2ms, 5));
  cycle_rt(node);
  const auto & both = reader.read(seen(node));
  ASSERT_EQ(both.size(), 2u);
  EXPECT_EQ(both[0]->data.size(), 5u);
  EXPECT_EQ(both[1]->data.size(), 3u);
  // The views of the official API over them, without copies.
  easynav::PointPerceptionsOpsView view(both);
  EXPECT_EQ(view.as_points().size(), 8u);
  EXPECT_EQ(view.get_latest_stamp(), taken + 2ms);
  EXPECT_EQ(view.get_perceptions()[0].get(), &seen_->get<PointPerception>("laser1"));
}

TEST_F(SensorsNodeTest, AReaderKeepsWhatItReadUntilItsNextCycle)
{
  SensorsNode node(with_laser().arguments());
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure));
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Activate));
  auto scans = driver_.connect_out<crom::sensor_msgs::msg::LaserScan>("scan");
  const crom::Time taken = driver_.now();
  scans.set(scan_at(taken, 8));
  cycle_rt(node);

  // The update of a plugin starts: what it reads holds still while the sensors go on.
  NavState & nav_state = seen(node);
  const easynav::PointPerceptions perceptions = easynav::get_no_group<PointPerception>(nav_state);
  ASSERT_EQ(perceptions.size(), 1u);
  for (std::size_t rays = 1; rays <= 5; ++rays) {
    scans.set(scan_at(taken + std::chrono::milliseconds(rays), rays));
    cycle_rt(node);
    EXPECT_EQ(perceptions[0]->data.size(), 8u) << rays;
    EXPECT_EQ(perceptions[0]->stamp, taken) << rays;
    EXPECT_EQ(nav_state.get<PointPerception>("laser1").data.size(), 8u) << rays;
  }
  // Its next update: the latest.
  EXPECT_EQ(seen(node).get<PointPerception>("laser1").data.size(), 5u);
}

TEST_F(SensorsNodeTest, APerceptionThatGrowsOldIsLeftNotValidOnceAndBackWithNewData)
{
  SensorsNode node(with_laser().set("forget_time", 0.05).arguments());
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure));
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Activate));
  auto scans = driver_.connect_out<crom::sensor_msgs::msg::LaserScan>("scan");
  // Written as the node: a mark that stays while the node does not set the key again.
  NavState as_node = node.nav_state().main().view("sensors_node");
  PointPerception mark;
  mark.frame_id = "mark";
  const auto marked = [&] {return seen(node).get<PointPerception>("laser1").frame_id == "mark";};

  scans.set(scan_at(driver_.now()));
  cycle_rt(node);
  EXPECT_EQ(seen(node).get<PointPerception>("laser1").data.size(), 8u);
  as_node.set("laser1", mark);
  cycle_rt(node);
  EXPECT_TRUE(marked()) << "set with new data, not in every cycle";

  // Old: its points are not used any more, said once.
  std::this_thread::sleep_for(80ms);
  EXPECT_FALSE(news(node)) << "growing old is no new data";
  EXPECT_FALSE(marked());
  EXPECT_FALSE(seen(node).get<PointPerception>("laser1").valid);
  EXPECT_EQ(seen(node).get<PointPerception>("laser1").frame_id, "laser");
  as_node.set("laser1", mark);
  for (int i = 0; i < 5; ++i) {
    EXPECT_FALSE(news(node)) << "looking again does not bring it back";
    EXPECT_FALSE(laser()->valid);
  }
  EXPECT_TRUE(marked()) << "not valid once, not in every cycle";
  // Whoever takes the points of the valid ones gets none.
  scans.set(scan_at(driver_.now() - 60ms, 4));
  cycle_rt(node);
  EXPECT_FALSE(marked()) << "new data, although old already";
  EXPECT_FALSE(seen(node).get<PointPerception>("laser1").valid);
  const auto old = easynav::get_no_group<PointPerception>(seen(node));
  EXPECT_TRUE(easynav::PointPerceptionsOpsView(old).as_points().empty());

  // New data: the points again.
  scans.set(scan_at(driver_.now(), 4));
  EXPECT_TRUE(news(node));
  EXPECT_TRUE(laser()->valid);
  EXPECT_TRUE(seen(node).get<PointPerception>("laser1").valid);
  const auto fresh = easynav::get_no_group<PointPerception>(seen(node));
  EXPECT_EQ(easynav::PointPerceptionsOpsView(fresh).as_points().size(), 4u);
}

TEST_F(SensorsNodeTest, WhileARequiredSensorHasNoRecentDataNoPerceptionIsUsable)
{
  // Two lasers and an odometry: the first laser required. Without it no perception is left
  // (they age), and those there are not valid: who needs them recent is held.
  auto two = Parameters().set("sensors", std::vector<std::string>{"laser1", "laser2", "wheels"})
    .set("laser1.topic", "scan").set("laser1.type", "sensor_msgs/msg/LaserScan")
    .set("laser1.required", true)
    .set("laser2.topic", "scan2").set("laser2.type", "sensor_msgs/msg/LaserScan")
    .set("wheels.topic", "odom").set("wheels.type", "nav_msgs/msg/Odometry")
    .set("forget_time", 0.2);
  SensorsNode node(two.arguments());
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure));
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Activate));
  auto required = driver_.connect_out<crom::sensor_msgs::msg::LaserScan>("scan");
  auto other = driver_.connect_out<crom::sensor_msgs::msg::LaserScan>("scan2");
  auto odometry = driver_.connect_out<crom::nav_msgs::msg::Odometry>("odom");
  const auto odom_at = [&](double x) {
      crom::nav_msgs::msg::Odometry odom;
      odom.header.stamp = easynav::to_stamp(driver_.now());
      odom.pose.pose.position.x = x;
      return odom;
    };
  const auto laser1 = [&]() -> const PointPerception & {
      return seen(node).get<PointPerception>("laser1");
    };
  const auto laser2 = [&]() -> const PointPerception & {
      return seen(node).get<PointPerception>("laser2");
    };
  const auto wheels_x = [&] {
      return seen(node).get<crom::nav_msgs::msg::Odometry>("wheels").pose.pose.position.x;
    };

  // Only the others have data: the required one has none yet, and nothing is left.
  easynav::testing::LogCapture log;
  other.set(scan_at(driver_.now()));
  odometry.set(odom_at(1.0));
  EXPECT_TRUE(news(node)) << "what runs next is told all the same";
  EXPECT_FALSE(seen(node).has("laser1"));
  EXPECT_FALSE(seen(node).has("laser2")) << "nothing without the required sensor";
  EXPECT_FALSE(seen(node).has("wheels"));
  EXPECT_EQ(log.count({"Required sensor [laser1] has no recent data"}, "ERROR"), 1u);

  // The required one arrives: all of them are left, also what arrived before and is recent.
  required.set(scan_at(driver_.now()));
  cycle_rt(node);
  EXPECT_TRUE(laser1().valid);
  ASSERT_TRUE(seen(node).has("laser2"));
  EXPECT_TRUE(laser2().valid);
  EXPECT_EQ(laser2().data.size(), 8u);
  other.set(scan_at(driver_.now(), 4));
  odometry.set(odom_at(2.0));
  cycle_rt(node);
  EXPECT_EQ(laser2().data.size(), 4u);
  EXPECT_DOUBLE_EQ(wheels_x(), 2.0);

  // The required one stops: once it is old none is valid, whatever the other says, and
  // from then on nothing new is left: they age.
  std::this_thread::sleep_for(300ms);
  other.set(scan_at(driver_.now(), 6));
  cycle_rt(node);
  EXPECT_FALSE(laser1().valid);
  EXPECT_FALSE(laser2().valid) << "the other one is not enough";
  const crom::Time last = laser2().stamp;
  for (std::size_t rays = 7; rays <= 9; ++rays) {
    other.set(scan_at(driver_.now(), rays));
    odometry.set(odom_at(3.0));
    cycle_rt(node);
    EXPECT_FALSE(laser1().valid);
    EXPECT_FALSE(laser2().valid);
    EXPECT_EQ(laser2().stamp, last) << "left as not valid once: it ages";
    EXPECT_DOUBLE_EQ(wheels_x(), 2.0);
  }
  EXPECT_TRUE(
    easynav::PointPerceptionsOpsView(
      easynav::get_no_group<PointPerception>(seen(node))).as_points().empty());
  // The handler of the other one has its data, and the diagnostics blame only the silent one.
  EXPECT_TRUE(node.get_perception("laser2")->valid);
  EXPECT_EQ(seen(node).get<DiagnosticStatus>("diagnostics.sensors").values[0].value, "laser1");

  // It comes back: everything is usable again, with the latest of each.
  required.set(scan_at(driver_.now()));
  cycle_rt(node);
  EXPECT_TRUE(laser1().valid);
  EXPECT_TRUE(laser2().valid) << "without new data of its own: what it had is recent";
  EXPECT_EQ(laser2().data.size(), 9u);
  EXPECT_DOUBLE_EQ(wheels_x(), 3.0);
  other.set(scan_at(driver_.now(), 5));
  odometry.set(odom_at(4.0));
  cycle_rt(node);
  EXPECT_EQ(laser2().data.size(), 5u);
  EXPECT_DOUBLE_EQ(wheels_x(), 4.0);

  // The other one, not required, stops: the required one goes on, and only the other one is
  // left as not valid.
  std::this_thread::sleep_for(300ms);
  required.set(scan_at(driver_.now()));
  cycle_rt(node);
  EXPECT_TRUE(laser1().valid);
  EXPECT_FALSE(laser2().valid);
  required.set(scan_at(driver_.now(), 3));
  cycle_rt(node);
  EXPECT_EQ(laser1().data.size(), 3u);
  EXPECT_TRUE(laser1().valid);
}

TEST_F(SensorsNodeTest, ASensorOfAGroupIsNotAmongThoseWithoutGroup)
{
  SensorsNode node(with_laser().set("laser1.group", "low").arguments());
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure));
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Activate));
  easynav::PointPerceptionsReader ungrouped;
  easynav::PointPerceptionsReader low("low");
  easynav::PointPerceptionsReader high("high");
  easynav::PointPerceptionsReader all = easynav::PointPerceptionsReader::by_type();
  auto scans = driver_.connect_out<crom::sensor_msgs::msg::LaserScan>("scan");
  scans.set(scan_at(driver_.now()));
  cycle_rt(node);
  NavState & nav_state = seen(node);
  EXPECT_TRUE(ungrouped.read(nav_state).empty());
  ASSERT_EQ(low.read(nav_state).size(), 1u);
  EXPECT_EQ(low.read(nav_state)[0]->data.size(), 8u);
  EXPECT_TRUE(high.read(nav_state).empty());
  ASSERT_EQ(all.read(nav_state).size(), 1u);
  EXPECT_EQ(all.read(nav_state)[0].get(), low.read(nav_state)[0].get()) << "the same value";
}

TEST_F(SensorsNodeTest, AReaderMadeLaterGetsWhatTheSensorsLastSaid)
{
  SensorsNode node(with_laser().arguments());
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure));
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Activate));
  auto scans = driver_.connect_out<crom::sensor_msgs::msg::LaserScan>("scan");
  scans.set(scan_at(driver_.now()));
  cycle_rt(node);

  NavState late = node.nav_state().main().view("late_node");
  easynav::PointPerceptionsReader reader;
  ASSERT_EQ(reader.read(late).size(), 1u);
  EXPECT_EQ(reader.read(late)[0]->data.size(), 8u);
}

TEST_F(SensorsNodeTest, TheNodesOfASystemShareTheStateTheyAreGiven)
{
  NavState state;
  SensorsNode node(with_laser().arguments());
  node.use_nav_state(state);
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure));
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Activate));
  auto scans = driver_.connect_out<crom::sensor_msgs::msg::LaserScan>("scan");
  scans.set(scan_at(driver_.now(), 6));
  cycle_rt(node);
  NavState controller = state.view("controller_node");
  ASSERT_TRUE(controller.has("laser1"));
  EXPECT_EQ(controller.get<PointPerception>("laser1").data.size(), 6u);
  // Only the sensors node writes the perceptions.
  EXPECT_THROW(controller.set("laser1", PointPerception()), std::runtime_error);
  // What the TUI shows of it.
  const std::string shown = state.debug_string();
  EXPECT_NE(shown.find("laser1 = {"), std::string::npos) << shown;
  EXPECT_NE(shown.find("PointPerception with 6 points in frame [laser]"), std::string::npos)
    << shown;
}

// ─── The cases of official EasyNav, with their names ─────────────────────────────────────────

class SensorsNodeTestCase : public SensorsNodeTest
{
protected:
  // Where clouds are sent: with room for them.
  crom::Out<crom::sensor_msgs::msg::PointCloud2> clouds_to(const std::string & topic)
  {
    return driver_.connect_out<crom::sensor_msgs::msg::PointCloud2>(
      topic, crom::Options::with_capacity(1024 * 1024));
  }

  // One cycle of each kind of the node, as the system runs them.
  crom::Time cycles(SensorsNode & node)
  {
    const crom::Time now = cycle_rt(node);
    in_cycles(node, [&](crom::Cycle & cycle) {node.cycle(cycle);});
    return now;
  }
};
class PluginTestCase : public SensorsNodeTestCase {};
class SensorsLifecycleTestCase : public SensorsNodeTestCase {};
class SensorsDataAgeTest : public SensorsNodeTestCase {};

TEST_F(SensorsNodeTestCase, percept_pc2)
{
  SensorsNode node(
    Parameters().set("sensors", std::vector<std::string>{"laser3d1"})
    .set("laser3d1.topic", "pc1").set("laser3d1.type", "sensor_msgs/msg/PointCloud2")
    .set("forget_time", 0.5).arguments());
  ASSERT_EQ(node.name(), "sensors_node");
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure));
  ASSERT_EQ(node.state(), State::Inactive);
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Activate));
  ASSERT_EQ(node.state(), State::Active);
  auto clouds = clouds_to("pc1");

  cycles(node);
  EXPECT_TRUE(easynav::get_no_group<PointPerception>(seen(node)).empty()) << "no data yet";
  crom::Time taken, now;
  for (int i = 0; i < 10; ++i) {
    taken = driver_.now();
    clouds.set(cloud_at(taken));
    now = cycles(node);
  }

  NavState & nav_state = seen(node);
  const auto perceptions = easynav::get_no_group<PointPerception>(nav_state);
  ASSERT_EQ(perceptions.size(), 1u);
  ASSERT_EQ(perceptions[0]->data.size(), 16u);
  EXPECT_FLOAT_EQ(perceptions[0]->data.points[15].x, 15.0f);
  EXPECT_FLOAT_EQ(perceptions[0]->data.points[15].y, 15.0f);
  EXPECT_EQ(perceptions[0]->stamp, taken) << "the last one sent";
  EXPECT_LT(std::abs((now - perceptions[0]->stamp).seconds()), 0.5) << "recent";
  EXPECT_EQ(perceptions[0]->frame_id, "base_lidar3d");
  EXPECT_TRUE(perceptions[0]->valid);
  // Under the name of the sensor, and the diagnostics say that all is well.
  EXPECT_EQ(perceptions[0].get(), &nav_state.get<PointPerception>("laser3d1"));
  EXPECT_EQ(nav_state.get<DiagnosticStatus>("diagnostics.sensors").level, DiagnosticStatus::OK);
}

TEST_F(SensorsNodeTestCase, percept_pc2_default_group)
{
  // No group said: a cloud is in none (there is no group "points" by default).
  SensorsNode node(
    Parameters().set("sensors", std::vector<std::string>{"lidar_def"})
    .set("lidar_def.topic", "pc1").set("lidar_def.type", "sensor_msgs/msg/PointCloud2")
    .set("forget_time", 0.5).arguments());
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure));
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Activate));
  auto clouds = clouds_to("pc1");
  for (int i = 0; i < 5; ++i) {
    clouds.set(cloud_at(driver_.now()));
    cycles(node);
  }
  NavState & nav_state = seen(node);
  ASSERT_FALSE(nav_state.has_group("points"))
    << "PointCloud2 without group param must NOT be in any group";
  // (The only group there is: that of the diagnostics.)
  EXPECT_EQ(nav_state.get_group_names(), (std::vector<std::string>{"diagnostics"}));
  const auto perceptions = easynav::get_no_group<PointPerception>(nav_state);
  ASSERT_EQ(perceptions.size(), 1u);
  EXPECT_EQ(perceptions[0]->frame_id, "base_lidar3d");
  EXPECT_TRUE(perceptions[0]->valid);
}

TEST_F(SensorsNodeTestCase, per_sensor_handler_mixed_types_same_group)
{
  // A scan and a cloud in one node, each read by its own handler.
  SensorsNode node(
    Parameters().set("sensors", std::vector<std::string>{"scan_sensor", "pc2_sensor"})
    .set("scan_sensor.topic", "scan_mixed").set("scan_sensor.type", "sensor_msgs/msg/LaserScan")
    .set("pc2_sensor.topic", "pc_mixed").set("pc2_sensor.type", "sensor_msgs/msg/PointCloud2")
    .set("forget_time", 2.0).arguments());
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure));
  ASSERT_EQ(node.state(), State::Inactive);
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Activate));
  ASSERT_EQ(node.state(), State::Active);
  auto scans = driver_.connect_out<crom::sensor_msgs::msg::LaserScan>("scan_mixed");
  auto clouds = clouds_to("pc_mixed");
  auto told = driver_.tf_broadcaster();
  for (const char * frame : {"base_link", "base_laser", "base_lidar3d"}) {
    told.send_static("base_footprint", frame, crom::Transform::from_translation(0.0, 0.0, 0.0));
  }
  tell_robot_still(told);
  // Somebody looks at the points of every sensor together.
  crom::Component viewer("viewer", "/", Parameters().arguments());
  auto fused = viewer.connect_in<crom::sensor_msgs::msg::PointCloud2>(
    "sensors_node/perceptions", crom::Options::with_capacity(8 * 1024 * 1024));

  // Only one of them has data: only it is there.
  auto scan = scan_at(driver_.now(), 5);
  scan.header.frame_id = "base_laser";
  scans.set(scan);
  EXPECT_TRUE(news(node));
  ASSERT_EQ(easynav::get_no_group<PointPerception>(seen(node)).size(), 1u);

  for (int i = 0; i < 5; ++i) {
    scan.header.stamp = easynav::to_stamp(driver_.now());
    scans.set(scan);
    clouds.set(cloud_at(driver_.now()));
    cycles(node);
  }

  // Both perceptions arrive in the NavState, in no group.
  NavState & nav_state = seen(node);
  ASSERT_FALSE(nav_state.has_group("points"));
  const auto perceptions = easynav::get_no_group<PointPerception>(nav_state);
  ASSERT_EQ(perceptions.size(), 2u);
  EXPECT_TRUE(perceptions[0]->valid);
  EXPECT_TRUE(perceptions[1]->valid);
  // Sorted by the name of the sensor: the cloud, then the scan; each with its own data.
  EXPECT_EQ(perceptions[0]->frame_id, "base_lidar3d");
  EXPECT_EQ(perceptions[0]->data.size(), 16u);
  EXPECT_EQ(perceptions[1]->frame_id, "base_laser");
  EXPECT_EQ(perceptions[1]->data.size(), 5u);
  EXPECT_EQ(easynav::get_by_type<PointPerception>(nav_state).size(), 2u);
  EXPECT_EQ(nav_state.get<DiagnosticStatus>("diagnostics.sensors").level, DiagnosticStatus::OK);
  // And the points of the two together are what is published.
  ASSERT_NE(fused.get(), nullptr);
  EXPECT_EQ(fused.get()->width, 16u + 5u);
}

TEST_F(PluginTestCase, explicit_plugin_does_not_override_default_for_other_sensors)
{
  // sensorA says its plugin; sensorB, of the same type, does not: the default one still.
  SensorsNode node(
    Parameters().set("sensors", std::vector<std::string>{"sensorA", "sensorB"})
    .set("sensorA.topic", "scanA").set("sensorA.type", "sensor_msgs/msg/LaserScan")
    .set("sensorA.plugin", "easynav_sensors/PointPerceptionHandler")
    .set("sensorB.topic", "scanB").set("sensorB.type", "sensor_msgs/msg/LaserScan").arguments());
  bool configured = false;
  ASSERT_NO_THROW(configured = easynav::make_transition(node, crom::Transition::Configure));
  ASSERT_TRUE(configured);
  EXPECT_EQ(node.state(), State::Inactive);
  // Both are read by a handler of points.
  for (const char * sensor : {"sensorA", "sensorB"}) {
    EXPECT_NE(
      std::dynamic_pointer_cast<PointPerception>(node.get_perception(sensor)), nullptr) << sensor;
  }
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Activate));
  auto scans_a = driver_.connect_out<crom::sensor_msgs::msg::LaserScan>("scanA");
  auto scans_b = driver_.connect_out<crom::sensor_msgs::msg::LaserScan>("scanB");
  scans_a.set(scan_at(driver_.now(), 2));
  scans_b.set(scan_at(driver_.now(), 3));
  EXPECT_TRUE(news(node));
  EXPECT_EQ(seen(node).get<PointPerception>("sensorA").data.size(), 2u);
  EXPECT_EQ(seen(node).get<PointPerception>("sensorB").data.size(), 3u);

  // The other way round, and a plugin said for a type that has another by default.
  SensorsNode other(
    Parameters().set("sensors", std::vector<std::string>{"sensorA", "sensorB", "wheels"})
    .set("sensorA.topic", "scanA").set("sensorA.type", "sensor_msgs/msg/LaserScan")
    .set("sensorB.topic", "scanB").set("sensorB.type", "sensor_msgs/msg/LaserScan")
    .set("sensorB.plugin", "easynav_sensors/PointPerceptionHandler")
    .set("wheels.topic", "odom").set("wheels.type", "nav_msgs/msg/Odometry")
    .set("wheels.plugin", "easynav_sensors/OdometryPerceptionHandler").arguments());
  ASSERT_TRUE(easynav::make_transition(other, crom::Transition::Configure));
  EXPECT_NE(std::dynamic_pointer_cast<PointPerception>(other.get_perception("sensorA")), nullptr);
  EXPECT_NE(std::dynamic_pointer_cast<PointPerception>(other.get_perception("sensorB")), nullptr);
}

TEST_F(PluginTestCase, two_sensor_types_same_group_both_populate_nav_state)
{
  // A scan and a cloud in the same group.
  SensorsNode node(
    Parameters().set("sensors", std::vector<std::string>{"laser", "cloud"})
    .set("laser.topic", "scan_mix").set("laser.type", "sensor_msgs/msg/LaserScan")
    .set("laser.group", "points")
    .set("cloud.topic", "pc_mix").set("cloud.type", "sensor_msgs/msg/PointCloud2")
    .set("cloud.group", "points").arguments());
  bool configured = false;
  ASSERT_NO_THROW(configured = easynav::make_transition(node, crom::Transition::Configure));
  ASSERT_TRUE(configured);
  ASSERT_EQ(node.state(), State::Inactive);
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Activate));

  // The group has its two sensors from the configuration; their values, once they have data
  // (official EasyNav leaves an empty perception before: here a sensor without data has none).
  EXPECT_NO_THROW(cycles(node));
  ASSERT_TRUE(seen(node).has_group("points"));
  EXPECT_EQ(seen(node).get_group_keys("points"), (std::vector<std::string>{"laser", "cloud"}));
  EXPECT_TRUE(easynav::get_group<PointPerception>(seen(node), "points").empty());

  auto scans = driver_.connect_out<crom::sensor_msgs::msg::LaserScan>("scan_mix");
  auto clouds = clouds_to("pc_mix");
  scans.set(scan_at(driver_.now(), 4));
  clouds.set(cloud_at(driver_.now()));
  EXPECT_NO_THROW(cycles(node));

  NavState & nav_state = seen(node);
  const auto perceptions = easynav::get_group<PointPerception>(nav_state, "points");
  ASSERT_EQ(perceptions.size(), 2u) << "one per sensor";
  EXPECT_EQ(perceptions[0]->data.size(), 4u) << "in the order of the sensors";
  EXPECT_EQ(perceptions[1]->data.size(), 16u);
  EXPECT_TRUE(perceptions[0]->valid);
  EXPECT_TRUE(perceptions[1]->valid);
  EXPECT_TRUE(easynav::get_no_group<PointPerception>(nav_state).empty());
  EXPECT_EQ(nav_state.get_group<PointPerception>("points").size(), 2u) << "the official way";
}

TEST_F(SensorsLifecycleTestCase, ShutdownFromActive)
{
  SensorsNode node(with_laser().set("laser1.group", "front").arguments());
  auto scans = driver_.connect_out<crom::sensor_msgs::msg::LaserScan>("scan");
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure));
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Activate));
  scans.set(scan_at(driver_.now(), 3));
  cycle_rt(node);
  ASSERT_TRUE(seen(node).get<PointPerception>("laser1").valid);
  easynav::make_transition(node, crom::Transition::Shutdown);
  EXPECT_EQ(node.state(), State::Finalized);
  // What it left is of no sensor any more, and no sensor is left.
  EXPECT_FALSE(seen(node).get<PointPerception>("laser1").valid);
  EXPECT_TRUE(seen(node).get_group_keys("front").empty());
  EXPECT_EQ(node.get_perception("laser1"), nullptr);
}

TEST_F(SensorsLifecycleTestCase, ShutdownFromUnconfigured)
{
  SensorsNode node(with_laser().arguments());
  easynav::make_transition(node, crom::Transition::Shutdown);
  EXPECT_EQ(node.state(), State::Finalized);
  EXPECT_EQ(node.get_perception("laser1"), nullptr);
  EXPECT_FALSE(seen(node).has("laser1"));
  // Over: it is not configured again.
  EXPECT_FALSE(easynav::make_transition(node, crom::Transition::Configure));
  EXPECT_EQ(node.state(), State::Finalized);
}

TEST_F(SensorsLifecycleTestCase, ConfigureWithPointCloud2Sensor)
{
  SensorsNode node(
    Parameters().set("sensors", std::vector<std::string>{"lidar3d"})
    .set("lidar3d.topic", "test_pc2").set("lidar3d.type", "sensor_msgs/msg/PointCloud2")
    .arguments());
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure));
  EXPECT_EQ(node.state(), State::Inactive);
  // Its perception is there, with nothing in it yet.
  const auto perception =
    std::dynamic_pointer_cast<PointPerception>(node.get_perception("lidar3d"));
  ASSERT_NE(perception, nullptr);
  EXPECT_FALSE(perception->valid);
  EXPECT_TRUE(perception->data.empty());
}

TEST_F(SensorsLifecycleTestCase, PointCloud2HasNoGroupWhenNoGroupParam)
{
  SensorsNode node(
    Parameters().set("sensors", std::vector<std::string>{"lidar"})
    .set("lidar.topic", "pc2").set("lidar.type", "sensor_msgs/msg/PointCloud2").arguments());
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure));
  ASSERT_EQ(node.state(), State::Inactive);
  EXPECT_FALSE(seen(node).has_group("points"))
    << "Group 'points' must NOT exist for PointCloud2 without group param";
  EXPECT_EQ(seen(node).get_group_names(), std::vector<std::string>{"diagnostics"})
    << "PointCloud2 without explicit group must not make any group";
}

TEST_F(SensorsLifecycleTestCase, MultiplePointSensorsHaveNoGroupByDefault)
{
  SensorsNode node(
    Parameters().set("sensors", std::vector<std::string>{"scan_front", "lidar_top"})
    .set("scan_front.topic", "scan_front").set("scan_front.type", "sensor_msgs/msg/LaserScan")
    .set("lidar_top.topic", "pc2_top").set("lidar_top.type", "sensor_msgs/msg/PointCloud2")
    .arguments());
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure));
  ASSERT_EQ(node.state(), State::Inactive);
  EXPECT_FALSE(seen(node).has_group("points"))
    << "Neither LaserScan nor PointCloud2 without group must be in 'points' group";
  EXPECT_EQ(seen(node).get_group_names(), std::vector<std::string>{"diagnostics"})
    << "Multiple point sensors without explicit groups must not make any group";
  // With data of both: each in no group.
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Activate));
  auto scans = driver_.connect_out<crom::sensor_msgs::msg::LaserScan>("scan_front");
  auto clouds = clouds_to("pc2_top");
  scans.set(scan_at(driver_.now(), 4));
  clouds.set(cloud_at(driver_.now()));
  cycle_rt(node);
  EXPECT_EQ(easynav::get_no_group<PointPerception>(seen(node)).size(), 2u);
  EXPECT_FALSE(seen(node).has_group("points"));
}

TEST_F(SensorsDataAgeTest, InvalidForgetTimesFailToConfigure)
{
  // Refused by the node, or before it by CROM (a parameter that is not a number), which
  // says so with an exception: not configured either way.
  const auto refused = [](SensorsNode & node) {
      try {
        return !easynav::make_transition(node, crom::Transition::Configure);
      } catch (const std::exception &) {
        return true;
      }
    };
  for (const double forget_time : {0.0, -1.0, -1e-9, std::numeric_limits<double>::quiet_NaN(),
      std::numeric_limits<double>::infinity(), -std::numeric_limits<double>::infinity()})
  {
    // Without sensors and with one: nothing is configured.
    for (const Parameters & parameters : {Parameters(), with_laser()}) {
      Parameters with_time = parameters;
      SensorsNode node(with_time.set("forget_time", forget_time).arguments());
      EXPECT_TRUE(refused(node)) << forget_time;
      EXPECT_EQ(node.state(), State::Unconfigured) << forget_time;
      EXPECT_EQ(node.get_perception("laser1"), nullptr) << forget_time;
    }
  }
  // The smallest that is one is taken.
  SensorsNode node(with_laser().set("forget_time", 1e-6).arguments());
  EXPECT_TRUE(easynav::make_transition(node, crom::Transition::Configure));
}
