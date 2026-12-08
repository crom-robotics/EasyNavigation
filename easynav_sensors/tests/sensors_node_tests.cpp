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
#include <string>
#include <thread>
#include <vector>

#include "gtest/gtest.h"

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "diagnostic_msgs/msg/diagnostic_status.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"

#include "easynav_common/TFInfo.hpp"
#include "easynav_common/Time.hpp"
#include "easynav_common/testing/Domain.hpp"
#include "easynav_common/testing/LogCapture.hpp"
#include "easynav_common/types/NavState.hpp"
#include "easynav_sensors/PointPerceptionsReader.hpp"
#include "easynav_sensors/SensorsNode.hpp"
#include "easynav_sensors/types/OdometryPerception.hpp"
#include "easynav_sensors/types/PointPerception.hpp"

using diagnostic_msgs::msg::DiagnosticArray;
using diagnostic_msgs::msg::DiagnosticStatus;
using easynav::SensorsNode;
using easynav::testing::in_cycles;
using easynav::testing::in_rt_cycles;
using easynav::testing::Parameters;
using State = easynav::NodeBase::State;
using namespace std::chrono_literals;

namespace
{

// A scan of `rays` rays of one metre, taken at `stamp_ns`.
sensor_msgs::msg::LaserScan scan_at(std::int64_t stamp_ns, std::size_t rays = 8)
{
  sensor_msgs::msg::LaserScan scan;
  scan.header.frame_id = "laser";
  scan.header.stamp = easynav::to_stamp(stamp_ns);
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
  std::int64_t cycle_rt(SensorsNode & node)
  {
    std::int64_t now = 0;
    in_rt_cycles(
      node.component(), [&](crom::Cycle & cycle) {
        now = cycle.now_ns();
        node.cycle_rt(cycle, nav_state_);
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

  std::shared_ptr<easynav::PointPerception> laser() const
  {
    return nav_state_.get_ptr<easynav::PointPerception>("laser1");
  }

  easynav::testing::Domain domain_;
  easynav::NavState nav_state_;
  // Whoever drives the sensors, in the test.
  crom::Component driver_ {"driver", "/", Parameters().arguments()};
  crom::In<DiagnosticArray> diagnostics_ {driver_.connect<DiagnosticArray>("/diagnostics")};
  std::optional<DiagnosticStatus> last_diagnostic_;
};

TEST_F(SensorsNodeTest, ItIsTheComponentSensorsNode)
{
  SensorsNode node(Parameters().arguments());
  EXPECT_EQ(node.get_name(), "sensors_node");
  EXPECT_EQ(node.get_state(), State::UNCONFIGURED);
}

TEST_F(SensorsNodeTest, WithoutSensorsItConfiguresAndReportsThatAllIsUpToDate)
{
  SensorsNode node(Parameters().arguments());
  ASSERT_TRUE(node.configure());
  ASSERT_TRUE(node.activate());
  cycle_rt(node);
  ASSERT_TRUE(diagnostic());
  EXPECT_EQ(diagnostic()->level, DiagnosticStatus::OK);
  in_cycles(node.component(), [&](crom::Cycle & cycle) {node.cycle(cycle, nav_state_);}, 2);
}

TEST_F(SensorsNodeTest, AForgetTimeThatIsNoneRefusesTheConfiguration)
{
  for (const double bad : {0.0, -1.0}) {
    SensorsNode node(with_laser().set("forget_time", bad).arguments());
    EXPECT_FALSE(node.configure()) << bad;
    EXPECT_EQ(node.get_state(), State::UNCONFIGURED);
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
    EXPECT_FALSE(node.configure()) << "case " << i;
    EXPECT_EQ(node.get_state(), State::UNCONFIGURED) << "case " << i;
  }
}

TEST_F(SensorsNodeTest, OneSensorThatFailsLeavesNoneConfigured)
{
  SensorsNode node(
    with_laser().set("sensors", std::vector<std::string>{"laser1", "broken"})
    .set("broken.topic", "t").set("broken.type", "no/such/Type").arguments());
  EXPECT_FALSE(node.configure());
  // Nothing of the good one is left: a cycle writes nothing.
  cycle_rt(node);
  EXPECT_FALSE(nav_state_.has("laser1"));
}

TEST_F(SensorsNodeTest, AScanIsReadInTheCycleAfterItArrives)
{
  SensorsNode node(with_laser().arguments());
  ASSERT_TRUE(node.configure());
  ASSERT_TRUE(node.activate());
  auto scans = driver_.connect_out<sensor_msgs::msg::LaserScan>("scan");

  // Nothing arrived: the perception is there, with nothing in it.
  cycle_rt(node);
  ASSERT_TRUE(nav_state_.has("laser1"));
  EXPECT_FALSE(laser()->valid);
  EXPECT_TRUE(laser()->data.empty());
  ASSERT_TRUE(diagnostic());
  EXPECT_EQ(diagnostic()->level, DiagnosticStatus::WARN);
  EXPECT_NE(diagnostic()->message.find("No data yet from: laser1"), std::string::npos);

  const std::int64_t taken = driver_.now_ns();
  scans.set(scan_at(taken, 8));
  cycle_rt(node);
  EXPECT_TRUE(laser()->valid);
  EXPECT_EQ(laser()->data.size(), 8u);
  EXPECT_EQ(laser()->frame_id, "laser");
  EXPECT_EQ(laser()->stamp, taken);
  EXPECT_EQ(diagnostic()->level, DiagnosticStatus::OK);

  // Several between two cycles: the latest one is what there is.
  scans.set(scan_at(taken + 1'000'000, 3));
  scans.set(scan_at(taken + 2'000'000, 5));
  cycle_rt(node);
  EXPECT_EQ(laser()->data.size(), 5u);
  EXPECT_EQ(laser()->stamp, taken + 2'000'000);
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
  ASSERT_TRUE(node.configure());
  ASSERT_TRUE(node.activate());
  auto scans = driver_.connect_out<sensor_msgs::msg::LaserScan>("scan");

  scans.set(scan_at(driver_.now_ns()));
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
  scans.set(scan_at(driver_.now_ns()));
  cycle_rt(node);
  EXPECT_TRUE(laser()->valid);
  EXPECT_EQ(diagnostic()->level, DiagnosticStatus::OK);

  // A message that is already old when it arrives is not fresh data, however new it is.
  std::this_thread::sleep_for(80ms);
  scans.set(scan_at(driver_.now_ns() - 60'000'000, 3));
  cycle_rt(node);
  EXPECT_EQ(laser()->data.size(), 3u) << "it is the latest there is";
  EXPECT_FALSE(laser()->valid);
}

TEST_F(SensorsNodeTest, OdometryGoesToTheNavStateAsItIs)
{
  SensorsNode node(
    Parameters().set("sensors", std::vector<std::string>{"wheels"})
    .set("wheels.topic", "odom").set("wheels.type", "nav_msgs/msg/Odometry")
    .set("wheels.nav_state_key", "robot_odom").arguments());
  ASSERT_TRUE(node.configure());
  ASSERT_TRUE(node.activate());
  auto odometry = driver_.connect_out<nav_msgs::msg::Odometry>("odom");

  cycle_rt(node);
  ASSERT_TRUE(nav_state_.has("robot_odom"));
  EXPECT_FALSE(nav_state_.has("wheels"));
  EXPECT_DOUBLE_EQ(nav_state_.get<nav_msgs::msg::Odometry>("robot_odom").pose.pose.position.x, 0.0);

  nav_msgs::msg::Odometry odom;
  odom.header.frame_id = "odom";
  odom.header.stamp = easynav::to_stamp(driver_.now_ns());
  odom.pose.pose.position.x = 1.25;
  odom.twist.twist.linear.x = 0.3;
  odometry.set(odom);
  cycle_rt(node);
  const auto read = nav_state_.get<nav_msgs::msg::Odometry>("robot_odom");
  EXPECT_DOUBLE_EQ(read.pose.pose.position.x, 1.25);
  EXPECT_DOUBLE_EQ(read.twist.twist.linear.x, 0.3);
  EXPECT_EQ(read.header.frame_id, "odom");
  EXPECT_EQ(diagnostic()->level, DiagnosticStatus::OK);
}

TEST_F(SensorsNodeTest, SensorsOfAGroupAreFoundByIt)
{
  SensorsNode node(
    with_laser().set("sensors", std::vector<std::string>{"laser1", "laser2", "wheels"})
    .set("laser1.group", "points").set("laser2.group", "points")
    .set("laser2.topic", "scan2").set("laser2.type", "sensor_msgs/msg/LaserScan")
    .set("wheels.topic", "odom").set("wheels.type", "nav_msgs/msg/Odometry").arguments());
  ASSERT_TRUE(node.configure());
  ASSERT_TRUE(node.activate());
  cycle_rt(node);
  in_cycles(node.component(), [&](crom::Cycle & cycle) {node.cycle(cycle, nav_state_);});
  const auto points = nav_state_.get_group<easynav::PointPerception>("points");
  EXPECT_EQ(points.size(), 2u);
}

TEST_F(SensorsNodeTest, ThePointsOfEverySensorArePublishedWhileSomebodyLooks)
{
  SensorsNode node(with_laser().arguments());
  ASSERT_TRUE(node.configure());
  ASSERT_TRUE(node.activate());
  auto scans = driver_.connect_out<sensor_msgs::msg::LaserScan>("scan");
  auto told = driver_.tf_broadcaster();
  const std::int64_t taken = driver_.now_ns();
  // The laser is ahead of the robot.
  told.send_static("base_footprint", "laser", crom::Transform::from_translation(0.5, 0.0, 0.2));
  scans.set(scan_at(taken, 4));
  cycle_rt(node);

  // Nobody looks: nothing is computed nor published.
  in_cycles(node.component(), [&](crom::Cycle & cycle) {node.cycle(cycle, nav_state_);}, 2);
  crom::Component viewer("viewer", "/", Parameters().arguments());
  auto perceptions = viewer.connect<sensor_msgs::msg::PointCloud2>(
    "sensors_node/perceptions", crom::Options::with_capacity(8 * 1024 * 1024));
  EXPECT_EQ(perceptions.get(), nullptr);

  in_cycles(node.component(), [&](crom::Cycle & cycle) {node.cycle(cycle, nav_state_);}, 2);
  const auto * cloud = perceptions.get();
  ASSERT_NE(cloud, nullptr);
  EXPECT_EQ(cloud->header.frame_id, "base_footprint");
  EXPECT_EQ(easynav::to_ns(cloud->header.stamp), taken);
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
  auto scans = driver_.connect_out<sensor_msgs::msg::LaserScan>("scan");
  for (int i = 0; i < 3; ++i) {
    ASSERT_TRUE(node.configure()) << "round " << i;
    ASSERT_TRUE(node.activate()) << "round " << i;
    scans.set(scan_at(driver_.now_ns(), 2 + i));
    cycle_rt(node);
    EXPECT_EQ(laser()->data.size(), 2u + i) << "round " << i;
    ASSERT_TRUE(node.deactivate()) << "round " << i;
    ASSERT_TRUE(node.cleanup()) << "round " << i;
  }
  ASSERT_TRUE(node.configure());
  node.shutdown();
  EXPECT_EQ(node.get_state(), State::FINALIZED);
  // Over: a cycle reads nothing.
  easynav::NavState fresh;
  in_rt_cycles(node.component(), [&](crom::Cycle & cycle) {node.cycle_rt(cycle, fresh);});
  EXPECT_FALSE(fresh.has("laser1"));
}

// ─── The perceptions on /perceptions/points ──────────────────────────────────────────────────

TEST_F(SensorsNodeTest, EachSensorPublishesItsPerceptionAndReadersKeepTheLatestOfEach)
{
  SensorsNode node(
    with_laser().set("sensors", std::vector<std::string>{"laser1", "laser2"})
    .set("laser2.topic", "scan2").set("laser2.type", "sensor_msgs/msg/LaserScan").arguments());
  ASSERT_TRUE(node.configure());
  ASSERT_TRUE(node.activate());
  crom::Component consumer("consumer", "/", Parameters().arguments());
  easynav::PointPerceptionsReader reader(consumer);
  auto scans = driver_.connect_out<sensor_msgs::msg::LaserScan>("scan");
  auto scans2 = driver_.connect_out<sensor_msgs::msg::LaserScan>("scan2");

  // Nothing yet: nothing published.
  cycle_rt(node);
  EXPECT_TRUE(reader.read().empty());

  const std::int64_t taken = driver_.now_ns();
  scans.set(scan_at(taken, 8));
  cycle_rt(node);
  ASSERT_EQ(reader.read().size(), 1u);
  EXPECT_EQ(reader.read()[0]->data.size(), 8u);
  EXPECT_EQ(reader.read()[0]->frame_id, "laser");
  EXPECT_EQ(reader.read()[0]->stamp, taken);
  EXPECT_TRUE(reader.read()[0]->valid);

  // The other one, each in its own: two perceptions, not one fused.
  auto scan2 = scan_at(taken + 1'000'000, 3);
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
  scans.set(scan_at(taken + 2'000'000, 5));
  cycle_rt(node);
  ASSERT_EQ(reader.read().size(), 2u);
  std::size_t points = 0;
  for (const auto & perception : reader.read()) {
    points += perception->data.size();
  }
  EXPECT_EQ(points, 5u + 3u);
}

TEST_F(SensorsNodeTest, APerceptionThatGrowsOldGoesOutEmptyOnceAndBackWithNewData)
{
  SensorsNode node(with_laser().set("forget_time", 0.05).arguments());
  ASSERT_TRUE(node.configure());
  ASSERT_TRUE(node.activate());
  crom::Component consumer("consumer", "/", Parameters().arguments());
  auto raw = consumer.connect<sensor_msgs::msg::PointCloud2>("/perceptions/points");
  easynav::PointPerceptionsReader reader(consumer);
  auto scans = driver_.connect_out<sensor_msgs::msg::LaserScan>("scan");

  scans.set(scan_at(driver_.now_ns()));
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
  scans.set(scan_at(driver_.now_ns(), 4));
  cycle_rt(node);
  ASSERT_TRUE(raw.updated());
  EXPECT_EQ(raw.get()->width, 4u);
  EXPECT_EQ(reader.read()[0]->data.size(), 4u);
}

TEST_F(SensorsNodeTest, ASensorOfAGroupPublishesOnTheTopicOfItsGroup)
{
  SensorsNode node(with_laser().set("laser1.group", "low").arguments());
  ASSERT_TRUE(node.configure());
  ASSERT_TRUE(node.activate());
  crom::Component consumer("consumer", "/", Parameters().arguments());
  easynav::PointPerceptionsReader ungrouped(consumer);
  easynav::PointPerceptionsReader low(consumer, "/perceptions/low");
  auto scans = driver_.connect_out<sensor_msgs::msg::LaserScan>("scan");
  scans.set(scan_at(driver_.now_ns()));
  cycle_rt(node);
  EXPECT_TRUE(ungrouped.read().empty());
  ASSERT_EQ(low.read().size(), 1u);
  EXPECT_EQ(low.read()[0]->data.size(), 8u);
}

TEST_F(SensorsNodeTest, AReaderMadeLaterGetsWhatTheSensorsLastSaid)
{
  SensorsNode node(with_laser().arguments());
  ASSERT_TRUE(node.configure());
  ASSERT_TRUE(node.activate());
  auto scans = driver_.connect_out<sensor_msgs::msg::LaserScan>("scan");
  scans.set(scan_at(driver_.now_ns()));
  cycle_rt(node);

  crom::Component consumer("consumer", "/", Parameters().arguments());
  easynav::PointPerceptionsReader reader(consumer);
  ASSERT_EQ(reader.read().size(), 1u);
  EXPECT_EQ(reader.read()[0]->data.size(), 8u);
}
