// Copyright 2026 Intelligent Robotics Lab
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

/// \file
/// \brief The navigation state of EasyNav as a whole: every node works on the same one, it
/// is told as text on "easynav_navstate", and what the loops do with what changes in it.

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "gtest/gtest.h"

#include "crom/nav_msgs/msg/goals.hpp"
#include "crom/nav_msgs/msg/odometry.hpp"
#include "crom/nav_msgs/msg/path.hpp"
#include "crom/sensor_msgs/msg/laser_scan.hpp"
#include "crom/std_msgs/msg/string.hpp"

#include "easynav_common/Time.hpp"
#include "easynav_core/VelocityCommand.hpp"
#include "easynav_system/SystemNode.hpp"

#include "SystemHarness.hpp"

using namespace std::chrono_literals;
using namespace easynav_system_tests;  // NOLINT(build/namespaces)
using State = crom::State;
using Goals = crom::nav_msgs::msg::Goals;
using Path = crom::nav_msgs::msg::Path;
using Text = crom::std_msgs::msg::String;

namespace
{

// A laser for the sensors node, on the topic "scan".
const std::vector<std::string> kLaser {
  "sensors_node:sensors:=[\"laser\"]", "sensors_node:laser.topic:=scan",
  "sensors_node:laser.type:=sensor_msgs/msg/LaserScan"};

// An odometry for the sensors node, on the topic "robot_odom", left under `key`.
std::vector<std::string> odometry(const std::string & key = "")
{
  std::vector<std::string> sensor {
    "sensors_node:sensors:=[\"odom\"]", "sensors_node:odom.topic:=robot_odom",
    "sensors_node:odom.type:=nav_msgs/msg/Odometry"};
  if (!key.empty()) {
    sensor.push_back("sensors_node:odom.nav_state_key:=" + key);
  }
  return sensor;
}

std::vector<std::string> operator+(std::vector<std::string> a, const std::vector<std::string> & b)
{
  a.insert(a.end(), b.begin(), b.end());
  return a;
}

// The keys of a text of the navigation state ("key = value" lines), and those of them whose
// value has no printer ("key = <type>").
struct Told
{
  std::set<std::string> keys;
  std::set<std::string> unprinted;
};

Told told(const std::string & text)
{
  Told all;
  std::istringstream lines(text);
  std::string line;
  while (std::getline(lines, line)) {
    const auto equals = line.find(" = ");
    // The lines of a value that takes several start with no key.
    if (equals == std::string::npos || line.find_first_of(" \t{(") < equals) {
      continue;
    }
    all.keys.insert(line.substr(0, equals));
    if (line.compare(equals + 3, 1, "<") == 0) {
      all.unprinted.insert(line.substr(0, equals));
    }
  }
  return all;
}

// A robot that publishes what its sensors give while a test wants: a laser scan stamped
// `scan_age` ago, and its odometry at `x`.
class Robot
{
public:
  Robot()
  : node_("robot", "/", Parameters().arguments()),
    scan_out_(node_.connect_out<crom::sensor_msgs::msg::LaserScan>("/scan")),
    odom_out_(node_.connect_out<Odometry>("/robot_odom")),
    thread_([this] {publish();})
  {
  }

  ~Robot()
  {
    done_ = true;
    thread_.join();
  }

  std::atomic<bool> scans {false};
  std::atomic<double> scan_age {0.0};
  std::atomic<bool> odometry {false};
  std::atomic<double> x {0.0};

private:
  void publish()
  {
    crom::sensor_msgs::msg::LaserScan scan;
    scan.header.frame_id = "base_link";
    scan.angle_increment = 0.1F;
    scan.range_max = 10.0F;
    scan.ranges = {1.0F, 1.0F, 1.0F};
    while (!done_) {
      if (scans) {
        scan.header.stamp = easynav::to_stamp(
          node_.now() - crom::Duration::from_seconds(scan_age.load()));
        scan.ranges[0] += 0.001F;  // Another scan: another perception.
        scan_out_.set(scan);
      }
      if (odometry) {
        Odometry odom = robot_at(x);
        odom.header.stamp = easynav::to_stamp(node_.now());
        odom_out_.set(odom);
      }
      std::this_thread::sleep_for(10ms);
    }
  }

  crom::Component node_;
  crom::Out<crom::sensor_msgs::msg::LaserScan> scan_out_;
  crom::Out<Odometry> odom_out_;
  std::atomic<bool> done_ {false};
  std::thread thread_;
};

class SystemNavStateTest : public SystemTest
{
protected:
  // Whether `key` is `wanted` now.
  template<typename T>
  static bool is(TestView & seen, const std::string & key, const T & wanted)
  {
    return look(seen).has(key) && seen.get<T>(key) == wanted;
  }

  // Waits until the count `key` (an int) reaches `wanted`.
  static bool reaches(TestView & seen, const std::string & key, int wanted)
  {
    return until([&] {return value_of<int>(seen, key) >= wanted;});
  }

  // Whether the count `key` stays as it is for `time`.
  static bool stays(TestView & seen, const std::string & key, std::chrono::milliseconds time)
  {
    const int before = value_of<int>(seen, key);
    std::this_thread::sleep_for(time);
    return value_of<int>(seen, key) == before;
  }
};

}  // namespace

// ---- One state for every node.

TEST_F(SystemNavStateTest, WhatOneNodeLeavesTheOthersFindInTheSameRun)
{
  SystemNode system(arguments(no_ramps(kLaser), Plugins::TEST));
  TestView mine(system, "test");
  TestView seen(system, "reader");
  mine.set("test.robot_pose", robot_at(1.0, 0.5));
  Robot robot;
  robot.scans = true;
  Running run(system);
  Navigator navigator;
  ASSERT_TRUE(run.wait_for(State::Active));
  ASSERT_TRUE(navigator.navigate_to(4.0));

  // The localizer -> the maps manager, the planner, the goal manager.
  EXPECT_TRUE(until([&] {return is(seen, "test.maps.robot_x", 1.0);}));
  // The maps manager -> the planner.
  EXPECT_TRUE(reaches(seen, "test.planner.maps_updates", 1));
  // The goal manager and the localizer -> the planner: from the robot to the goal.
  ASSERT_TRUE(until([&] {return value_of<Path>(seen, "path").poses.size() == 2;}));
  const Path path = seen.get<Path>("path");
  EXPECT_DOUBLE_EQ(path.poses[0].pose.position.x, 1.0);
  EXPECT_DOUBLE_EQ(path.poses[0].pose.position.y, 0.5);
  EXPECT_DOUBLE_EQ(path.poses[1].pose.position.x, 4.0);
  // The planner and the sensors -> the controller.
  EXPECT_TRUE(until([&] {return is(seen, "test.controller.path_end_x", 4.0);}));
  EXPECT_TRUE(until([&] {return is(seen, "test.controller.perceptions", 1);}));
  // The controller -> its node, which proposes its command, and the recovery system.
  mine.set("test.command", command(0.3, 0.1));
  EXPECT_TRUE(until([&] {return is(seen, "test.recovery.command_x", 0.3);}));
  EXPECT_TRUE(until([&] {return is(seen, "test.recovery.path_poses", 2);}));
  EXPECT_TRUE(until([&] {return is(seen, "test.recovery.navigating", true);}));
  ASSERT_TRUE(
    until(
      [&] {
        return look(seen).has("cmd_vel.proposal.controller") &&
               seen.get<easynav::VelocityProposal>("cmd_vel.proposal.controller").cmd.twist.
               linear.x == 0.3;
      }));
  EXPECT_GT(seen.get<easynav::VelocityProposal>("cmd_vel.proposal.controller").number, 0u);

  // The robot arrives: the goal manager ends the mission, and everybody finds out.
  mine.set("test.robot_pose", robot_at(4.0));
  EXPECT_TRUE(navigator.wait_for(Client::State::NAVIGATION_FINISHED));
  EXPECT_TRUE(until([&] {return is(seen, "navigation_state", Mission::IDLE);}));
  EXPECT_TRUE(until([&] {return is(seen, "test.recovery.navigating", false);}));
  EXPECT_TRUE(until([&] {return look(seen).get<Path>("path").poses.empty();}));
  EXPECT_TRUE(look(seen).get<Goals>("goals").goals.empty());
  const auto result = run.end();
  EXPECT_TRUE(result.ok) << result.reason;
}

TEST_F(SystemNavStateTest, EachKeyHasTheNodeThatWritesItAndNobodyElseMay)
{
  SystemNode system(arguments(kLaser, Plugins::TEST));
  TestView seen(system, "reader");
  Robot robot;
  robot.scans = true;
  Running run(system);
  Navigator navigator;
  ASSERT_TRUE(run.wait_for(State::Active));
  ASSERT_TRUE(navigator.navigate_to(4.0));
  ASSERT_TRUE(until([&] {return look(seen).has("cmd_vel.proposal.controller");}));
  ASSERT_TRUE(until([&] {return look(seen).has("path") && seen.has("laser");}));
  const auto result = run.end();
  ASSERT_TRUE(result.ok) << result.reason;

  // A view of somebody else may not set what a node of EasyNav writes: who does is said.
  TestView intruder(system, "intruder");
  const auto writer_of = [&](const std::string & key, const auto & value) -> std::string {
      try {
        intruder.set(key, value);
      } catch (const std::runtime_error & e) {
        const std::string what = e.what();
        const auto from = what.find("written by '");
        const auto to = what.find("', not by 'intruder'");
        if (what.rfind("Another writer", 0) != 0 || from == std::string::npos ||
          to == std::string::npos)
        {
          return "? " + what;
        }
        return what.substr(from + 12, to - from - 12);
      }
      return "anybody";
    };
  EXPECT_EQ(writer_of("goals", Goals()), "system_node");
  EXPECT_EQ(writer_of("navigation_state", Mission::IDLE), "system_node");
  EXPECT_EQ(writer_of("navigation_paused", true), "system_node");
  EXPECT_EQ(writer_of("goal_tolerance.position", 1.0), "system_node");
  EXPECT_EQ(writer_of("goal_tolerance.height", 1.0), "system_node");
  EXPECT_EQ(writer_of("goal_tolerance.yaw", 1.0), "system_node");
  EXPECT_EQ(writer_of("robot_pose", Odometry()), "localizer_node");
  EXPECT_EQ(writer_of("path", Path()), "planner_node");
  EXPECT_EQ(writer_of("cmd_vel", TwistStamped()), "controller_node");
  EXPECT_EQ(
    writer_of("cmd_vel.proposal.controller", easynav::VelocityProposal()), "controller_node");
  EXPECT_EQ(writer_of("test.maps.updates", 0), "maps_manager_node");
  EXPECT_EQ(writer_of("test.recovery.updates", 0), "recovery_node");
  // And what it tried changed nothing.
  EXPECT_EQ(look(seen).get<Goals>("goals").goals.size(), 1u);
  EXPECT_EQ(seen.get<Mission>("navigation_state"), Mission::ACTIVE);
}

TEST_F(SystemNavStateTest, OneWriterPerKeyInAWholeRunWithTheDummyPlugins)
{
  // Everything the system has, used in one run: both kinds of sensors (the odometry as the
  // robot pose), a mission paused, resumed, aborted and cancelled, and a reconfiguration.
  SystemNode system(
    arguments(
      {"sensors_node:sensors:=[\"laser\", \"odom\"]", "sensors_node:laser.topic:=scan",
        "sensors_node:laser.type:=sensor_msgs/msg/LaserScan",
        "sensors_node:odom.topic:=robot_odom", "sensors_node:odom.type:=nav_msgs/msg/Odometry",
        "sensors_node:odom.nav_state_key:=robot_pose"}));
  TestView seen(system, "reader");
  easynav::testing::LogCapture log;
  Robot robot;
  robot.scans = true;
  robot.odometry = true;
  Running run(system);
  Navigator navigator;
  ASSERT_TRUE(run.wait_for(State::Active));
  ASSERT_TRUE(until([&] {return look(seen).has("robot_pose") && seen.has("laser");}));
  ASSERT_TRUE(navigator.navigate_to(4.0));
  navigator.client().pause();
  EXPECT_TRUE(until([&] {return is(seen, "navigation_paused", true);}));
  navigator.client().resume();
  EXPECT_TRUE(until([&] {return is(seen, "navigation_paused", false);}));
  ASSERT_TRUE(run.reconfigure()) << run.why();
  EXPECT_TRUE(is(seen, "navigation_state", Mission::ACTIVE));
  system.abort_mission("the test says so");
  EXPECT_TRUE(until([&] {return is(seen, "navigation_state", Mission::IDLE);}));
  ASSERT_TRUE(navigator.navigate_to(6.0));
  navigator.client().cancel();
  EXPECT_TRUE(navigator.wait_for(Client::State::NAVIGATION_CANCELLED));
  ASSERT_TRUE(navigator.navigate_to(8.0));
  robot.x = 8.0;
  EXPECT_TRUE(navigator.wait_for(Client::State::NAVIGATION_FINISHED));
  const auto result = run.end();
  EXPECT_TRUE(result.ok) << result.reason;
  EXPECT_EQ(log.count({"Another writer"}, ""), 0u);
  EXPECT_EQ(log.count({"Type mismatch"}, ""), 0u);
}

TEST_F(SystemNavStateTest, OneWriterPerKeyInAWholeRunWithPluginsThatWrite)
{
  SystemNode system(arguments(no_ramps(kLaser), Plugins::TEST));
  TestView mine(system, "test");
  TestView seen(system, "reader");
  easynav::testing::LogCapture log;
  Robot robot;
  robot.scans = true;
  Running run(system);
  Navigator navigator;
  ASSERT_TRUE(run.wait_for(State::Active));
  mine.set("test.command", command(0.4));
  ASSERT_TRUE(navigator.navigate_to(4.0));
  ASSERT_TRUE(reaches(seen, "test.controller.updates", 20));
  mine.set("test.speed", 0.5);  // A reconfiguration asked by the recovery system.
  ASSERT_TRUE(until([&] {return is(seen, "test.controller.max_linear_vel", 0.5);}));
  ASSERT_TRUE(until([&] {return is(seen, "test.recovery.instance", 2);}));
  ASSERT_TRUE(run.reconfigure()) << run.why();  // And one walked from outside.
  ASSERT_TRUE(until([&] {return is(seen, "test.recovery.instance", 3);}));
  mine.set("test.robot_pose", robot_at(4.0));
  EXPECT_TRUE(navigator.wait_for(Client::State::NAVIGATION_FINISHED));
  const auto result = run.end();
  EXPECT_TRUE(result.ok) << result.reason;
  EXPECT_EQ(log.count({"Another writer"}, ""), 0u);
  EXPECT_EQ(log.count({"Type mismatch"}, ""), 0u);
  EXPECT_EQ(log.count({}, "ERROR"), 0u) << "nothing failed in the whole run";
}

TEST_F(SystemNavStateTest, NoTopicStandsForWhatIsInTheNavigationState)
{
  // The pose, the path, the goals, the mission and the commands proposed go from node to
  // node in the navigation state: nobody of EasyNav writes or reads a topic for them.
  SystemNode system(
    arguments(
      kLaser + std::vector<std::string>{"controller_node:dummy.linear:=0.1"}, Plugins::TEST));
  TestView seen(system, "reader");
  crom::Component outside("outside", "/", Parameters().arguments());
  auto plan = outside.connect_in<Path>("/plan");
  auto goals = outside.connect_in<Goals>("/goals");
  auto controller = outside.connect_in<TwistStamped>("/cmd_vel_controller");
  auto pose_out = outside.connect_out<Odometry>("/odometry/filtered");
  auto takeover_out = outside.connect_out<TwistStamped>("/cmd_vel_takeover");
  auto override_out = outside.connect_out<TwistStamped>("/cmd_vel_override");
  auto cmd_vel = outside.connect_in<Twist>("/cmd_vel");
  Running run(system);
  Navigator navigator;
  ASSERT_TRUE(run.wait_for(State::Active));
  ASSERT_TRUE(navigator.navigate_to(4.0));
  ASSERT_TRUE(until([&] {return value_of<Path>(seen, "path").poses.size() == 2;}));
  ASSERT_TRUE(until([&] {return look(seen).has("cmd_vel.proposal.controller");}));
  EXPECT_EQ(plan.get(), nullptr);
  EXPECT_EQ(goals.get(), nullptr);
  EXPECT_EQ(controller.get(), nullptr);
  EXPECT_EQ(pose_out.readers(), 0u);
  EXPECT_EQ(takeover_out.readers(), 0u);
  EXPECT_EQ(override_out.readers(), 0u);
  // What goes outside still does: the command for the robot.
  EXPECT_TRUE(until([&] {return cmd_vel.get() != nullptr;}));

  // A pose somebody publishes on the topic that was is nobody's business now.
  pose_out.set(robot_at(4.0));
  std::this_thread::sleep_for(100ms);
  EXPECT_EQ(navigator.state(), Client::State::ACCEPTED_AND_NAVIGATING);
  EXPECT_DOUBLE_EQ(look(seen).get<Odometry>("robot_pose").pose.pose.position.x, 0.0);
  const auto result = run.end();
  EXPECT_TRUE(result.ok) << result.reason;
}

// ---- The robot pose: the localizer, or a sensor in its place.

TEST_F(SystemNavStateTest, TheLocalizerLeavesTheRobotPose)
{
  for (const bool slow : {false, true}) {
    // From its real-time update, or from the other one: the same key, the same writer.
    SystemNode system(
      arguments(
        {"localizer_node:dummy.x:=3.0", "localizer_node:dummy.y:=-1.0",
          std::string("localizer_node:dummy.slow:=") + (slow ? "true" : "false")},
        Plugins::TEST));
    TestView seen(system, "reader");
    crom::Component clock("clock", "/", Parameters().arguments());
    const crom::Time before = clock.now();
    const auto result = system.run(30);
    ASSERT_TRUE(result.ok) << result.reason;
    ASSERT_TRUE(seen.has("robot_pose")) << slow;
    const Odometry & pose = seen.get<Odometry>("robot_pose");
    EXPECT_DOUBLE_EQ(pose.pose.pose.position.x, 3.0);
    EXPECT_DOUBLE_EQ(pose.pose.pose.position.y, -1.0);
    EXPECT_EQ(pose.header.frame_id, "map");
    EXPECT_GE(easynav::to_time(pose.header.stamp), before) << "stamped in the run";
    EXPECT_LE(easynav::to_time(pose.header.stamp), clock.now());
    // In every cycle of the localizer, at its rate.
    const auto & stage = slow ? result.slow.stages.at(0) : result.rt.stages.at(2);
    EXPECT_EQ(seen.changes("robot_pose"), stage.steps) << slow;
    EXPECT_GT(stage.steps, 2u);
  }
}

TEST_F(SystemNavStateTest, WithALocalizerThatLeavesNothingThereIsNoRobotPose)
{
  SystemNode system(arguments(odometry()));
  TestView seen(system, "reader");
  Robot robot;
  robot.odometry = true;
  robot.x = 7.0;
  Running run(system);
  ASSERT_TRUE(run.wait_for(State::Active));
  // The odometry is left under the name of its sensor, as it arrives: not as the pose.
  ASSERT_TRUE(until([&] {return look(seen).has("odom");}));
  EXPECT_DOUBLE_EQ(seen.get<Odometry>("odom").pose.pose.position.x, 7.0);
  const auto result = run.end();
  EXPECT_TRUE(result.ok) << result.reason;
  EXPECT_FALSE(look(seen).has("robot_pose"));
  EXPECT_EQ(seen.changes("robot_pose"), 0u);
}

TEST_F(SystemNavStateTest, AnOdometrySensorLeavesTheRobotPoseWhenConfiguredSo)
{
  SystemNode system(arguments(odometry("robot_pose")));
  TestView seen(system, "reader");
  easynav::testing::LogCapture log;
  Robot robot;
  Running run(system);
  Navigator navigator;
  ASSERT_TRUE(run.wait_for(State::Active));
  std::this_thread::sleep_for(100ms);
  EXPECT_FALSE(look(seen).has("robot_pose")) << "nothing until its odometry arrives";
  robot.x = 7.0;
  robot.odometry = true;
  ASSERT_TRUE(until([&] {return look(seen).has("robot_pose");}));
  EXPECT_DOUBLE_EQ(seen.get<Odometry>("robot_pose").pose.pose.position.x, 7.0);
  EXPECT_FALSE(seen.has("odom")) << "under the key it was told, and no other";

  // It is the pose of the robot for everybody: the mission ends where it says.
  ASSERT_TRUE(navigator.navigate_to(9.0));
  std::this_thread::sleep_for(100ms);
  EXPECT_EQ(navigator.state(), Client::State::ACCEPTED_AND_NAVIGATING);
  robot.x = 9.0;
  EXPECT_TRUE(navigator.wait_for(Client::State::NAVIGATION_FINISHED));
  EXPECT_DOUBLE_EQ(look(seen).get<Odometry>("robot_pose").pose.pose.position.x, 9.0);
  const auto result = run.end();
  EXPECT_TRUE(result.ok) << result.reason;
  EXPECT_EQ(log.count({"Another writer"}, ""), 0u);
}

TEST_F(SystemNavStateTest, TheLocalizerAndAnOdometrySensorMayBothLeaveTheRobotPose)
{
  // The sensors package opens the key: whichever of the two writes first, the other may.
  for (const bool sensor_first : {false, true}) {
    SystemNode system(
      arguments(
        odometry("robot_pose") + std::vector<std::string>{"localizer_node:dummy.x:=1.0",
          std::string("localizer_node:dummy.write:=") + (sensor_first ? "false" : "true")},
        Plugins::TEST));
    TestView seen(system, "reader");
    easynav::testing::LogCapture log;
    Robot robot;
    robot.x = 7.0;
    Running run(system);
    ASSERT_TRUE(run.wait_for(State::Active));
    if (sensor_first) {
      // Only the sensor at first; then a localizer that writes is configured.
      robot.odometry = true;
      ASSERT_TRUE(until([&] {return look(seen).has("robot_pose");}));
      EXPECT_DOUBLE_EQ(look(seen).get<Odometry>("robot_pose").pose.pose.position.x, 7.0);
      ASSERT_TRUE(run.ask(crom::Transition::Deactivate)) << run.why();
      ASSERT_TRUE(run.ask(crom::Transition::Cleanup)) << run.why();
      ASSERT_TRUE(run.set_parameter("/localizer_node", {"dummy.write", true})) << run.why();
      ASSERT_TRUE(run.ask(crom::Transition::Configure)) << run.why();
      ASSERT_TRUE(run.ask(crom::Transition::Activate)) << run.why();
    } else {
      ASSERT_TRUE(until([&] {return look(seen).has("robot_pose");}));
      EXPECT_DOUBLE_EQ(seen.get<Odometry>("robot_pose").pose.pose.position.x, 1.0);
      robot.odometry = true;
    }
    // Both write it from now on: the pose is the one of whoever wrote last. The localizer
    // writes right after the sensor, in the same cycle: it is silent for a while, so that
    // seeing the one of the sensor is not a matter of luck.
    const auto pose_is = [&](double x) {
        return until(
          [&] {return look(seen).get<Odometry>("robot_pose").pose.pose.position.x == x;});
      };
    TestView asks(system, "test");
    EXPECT_TRUE(pose_is(1.0)) << sensor_first;
    asks.set("test.localizer.silent", true);
    EXPECT_TRUE(pose_is(7.0)) << sensor_first;
    asks.set("test.localizer.silent", false);
    EXPECT_TRUE(pose_is(1.0)) << sensor_first;
    const auto result = run.end();
    EXPECT_TRUE(result.ok) << result.reason;
    EXPECT_EQ(log.count({"Another writer"}, ""), 0u) << sensor_first;
    EXPECT_EQ(log.count({}, "ERROR"), 0u) << sensor_first;
  }
}

// ---- The controller and the age of the perceptions.

TEST_F(SystemNavStateTest, TheControllerComputesOnlyWithRecentPerceptionsWhenAskedTo)
{
  SystemNode system(
    arguments(
      kLaser + std::vector<std::string>{"controller_node:perceptions_max_age:=0.2",
        "controller_node:dummy.rt_freq:=100.0"}, Plugins::TEST));
  TestView seen(system, "reader");
  const std::string updates = "test.controller.updates";
  const auto held = [](const char * why) {
      return std::vector<std::string>{std::string("The controller does not compute: ") + why};
    };
  easynav::testing::LogCapture log;
  Robot robot;
  Running run(system);
  ASSERT_TRUE(run.wait_for(State::Active));

  // No perception yet: it has a pose, and still it does not compute.
  ASSERT_TRUE(until([&] {return log.count(held("it has no perceptions")) == 1u;}));
  ASSERT_TRUE(until([&] {return look(seen).has("robot_pose");}));
  EXPECT_TRUE(stays(seen, updates, 150ms));
  EXPECT_FALSE(look(seen).has(updates)) << "never, so far";
  EXPECT_FALSE(seen.has("cmd_vel.proposal.controller"));

  // The laser gives scans, through the sensors node: it computes with them.
  robot.scans = true;
  ASSERT_TRUE(reaches(seen, updates, 20));
  EXPECT_EQ(log.count({"The controller computes again"}, "INFO"), 1u);
  EXPECT_TRUE(is(seen, "test.controller.perceptions", 1));
  EXPECT_TRUE(look(seen).has("cmd_vel.proposal.controller"));

  // The laser stops: the perception it left gets old, and the controller stops with it.
  robot.scans = false;
  ASSERT_TRUE(until([&] {return log.count(held("its perceptions are too old")) == 1u;}));
  EXPECT_TRUE(stays(seen, updates, 150ms));

  // Scans that arrive now but are of half a second ago are not recent either.
  robot.scan_age = 0.5;
  robot.scans = true;
  EXPECT_TRUE(stays(seen, updates, 200ms));
  EXPECT_EQ(log.count({"The controller computes again"}, "INFO"), 1u);

  // And with scans of now it computes again.
  const int before = value_of<int>(seen, updates);
  robot.scan_age = 0.0;
  ASSERT_TRUE(reaches(seen, updates, before + 20));
  EXPECT_EQ(log.count({"The controller computes again"}, "INFO"), 2u);
  const auto result = run.end();
  EXPECT_TRUE(result.ok) << result.reason;
  EXPECT_EQ(log.count(held("its perceptions are too old")), 1u) << "told once, not every cycle";
}

TEST_F(SystemNavStateTest, WithoutAMaximumAgeTheControllerComputesWithNoPerceptions)
{
  // By default ("perceptions_max_age" 0), and with a laser that never says anything.
  SystemNode system(
    arguments(kLaser + std::vector<std::string>{"controller_node:dummy.rt_freq:=100.0"},
      Plugins::TEST));
  TestView seen(system, "reader");
  easynav::testing::LogCapture log;
  const auto result = system.run(50);
  ASSERT_TRUE(result.ok) << result.reason;
  EXPECT_GE(value_of<int>(seen, "test.controller.updates"), 20);
  EXPECT_EQ(value_of<int>(seen, "test.controller.perceptions", -1), 0);
  EXPECT_EQ(log.count({"The controller does not compute"}), 0u);
}

TEST_F(SystemNavStateTest, AMaximumAgeOfThePerceptionsThatMakesNoSenseIsRefused)
{
  // (Not a number is refused by CROM as the value of a parameter, before any node sees it.)
  for (const double wrong : {-0.1, -std::numeric_limits<double>::infinity(),
      std::numeric_limits<double>::infinity()})
  {
    SystemNode system(
      arguments(
        {"controller_node:perceptions_max_age:=" + easynav::testing::parameter_text(wrong)}));
    easynav::testing::LogCapture log;
    const auto result = system.run(5);
    EXPECT_FALSE(result.ok) << wrong;
    EXPECT_EQ(result.reason, "Unable to configure EasyNav") << wrong;
    EXPECT_EQ(log.count({"Invalid parameter: perceptions_max_age"}, "ERROR"), 1u) << wrong;
    EXPECT_EQ(result.rt.whole.steps, 0u) << wrong;
  }
}

// ---- The planner and the goals.

TEST_F(SystemNavStateTest, OnlyNewGoalsMakeThePlannerPlanAtOnce)
{
  // The planner once every five seconds: all it plans in this test besides the first time
  // is for the goals. The watch of the goals is a stage of the slow loop, at 100 Hz.
  SystemNode system(arguments({"planner_node:dummy.freq:=0.2"}, Plugins::TEST));
  TestView mine(system, "test");
  TestView seen(system, "reader");
  const std::string updates = "test.planner.updates";
  Running run(system);
  Navigator navigator;
  ASSERT_TRUE(run.wait_for(State::Active));
  ASSERT_TRUE(reaches(seen, updates, 1));
  const auto planned_at = std::chrono::steady_clock::now();
  // What it planned when it started, with the goals there were (none).
  std::this_thread::sleep_for(100ms);
  const int base = value_of<int>(seen, updates);
  const std::uint64_t goals_before = seen.changes("goals");
  EXPECT_LE(base, 2);

  // Nothing new: it does not plan. Neither for a robot that moves or a command that changes.
  EXPECT_TRUE(stays(seen, updates, 200ms));
  for (int i = 1; i <= 20; ++i) {
    mine.set("test.robot_pose", robot_at(0.01 * i));
    mine.set("test.command", command(0.01 * i));
    std::this_thread::sleep_for(5ms);
  }
  EXPECT_EQ(value_of<int>(seen, updates), base);
  EXPECT_EQ(look(seen).get<Path>("path").poses.size(), 0u);
  EXPECT_EQ(seen.changes("goals"), goals_before);

  // A goal: planned at once, with it. Each change of the goals, one plan.
  ASSERT_TRUE(navigator.navigate_to(4.0));
  ASSERT_TRUE(until([&] {return value_of<Path>(seen, "path").poses.size() == 2;}, 1s));
  EXPECT_DOUBLE_EQ(seen.get<Path>("path").poses[1].pose.position.x, 4.0);
  EXPECT_TRUE(stays(seen, updates, 50ms));
  const auto planned_for_goals = [&] {
      return value_of<int>(seen, updates) - base ==
             static_cast<int>(seen.changes("goals") - goals_before);
    };
  EXPECT_TRUE(planned_for_goals());

  // Paused and resumed: the goals are the same, nothing to plan.
  navigator.client().pause();
  ASSERT_TRUE(until([&] {return is(seen, "navigation_paused", true);}));
  navigator.client().resume();
  ASSERT_TRUE(until([&] {return is(seen, "navigation_paused", false);}));
  EXPECT_TRUE(stays(seen, updates, 100ms));
  EXPECT_TRUE(planned_for_goals());

  // Another goal in its place: planned at once again.
  navigator.client().send_goal(goal_at(6.0));
  ASSERT_TRUE(navigator.wait_for(Client::State::ACCEPTED_AND_NAVIGATING));
  ASSERT_TRUE(
    until(
      [&] {
        const Path path = value_of<Path>(seen, "path");
        return path.poses.size() == 2 && path.poses[1].pose.position.x == 6.0;
      }, 1s));

  // Cancelled: no goals is a change too, and the path of the mission that was is gone at once.
  navigator.client().cancel();
  ASSERT_TRUE(navigator.wait_for(Client::State::NAVIGATION_CANCELLED));
  ASSERT_TRUE(until([&] {return value_of<Path>(seen, "path").poses.empty();}, 1s));

  ASSERT_LT(std::chrono::steady_clock::now() - planned_at, 4s) << "its rate played no part";
  EXPECT_TRUE(stays(seen, updates, 100ms));
  const int planned = value_of<int>(seen, updates);
  const int changes = static_cast<int>(seen.changes("goals") - goals_before);
  EXPECT_EQ(planned, base + changes) << "one plan for each change of the goals, and no other";
  EXPECT_GE(changes, 3);
  EXPECT_LE(changes, 5);
  const auto result = run.end();
  EXPECT_TRUE(result.ok) << result.reason;
  // Localizer, maps, the watch of the goals, planner, recovery, the state as text.
  ASSERT_EQ(result.slow.stages.size(), 6u);
  // (In the cycles of the end, while the robot is braked, no stage runs.)
  EXPECT_LE(result.slow.stages[2].steps, result.slow.whole.steps);
  EXPECT_GT(result.slow.stages[2].steps, 50u) << "it watches in every cycle";
  EXPECT_EQ(result.slow.stages[3].steps, static_cast<std::uint64_t>(planned));
}

TEST_F(SystemNavStateTest, ThePlannerAtTheRateOfItsLoopPlansNoMoreForNewGoals)
{
  // Already in every cycle: a change of the goals adds nothing.
  SystemNode system(arguments({"planner_node:dummy.freq:=100.0"}, Plugins::TEST));
  crom::Component outside("outside", "/", Parameters().arguments());
  auto goal = outside.connect_out<PoseStamped>("/goal_pose");
  std::thread client([&] {
      (void)until([&] {return system.state() == State::Active;});
      for (int i = 0; i < 5; ++i) {
        std::this_thread::sleep_for(50ms);
        goal.set(goal_at(1.0 + i));
      }
    });
  const auto result = system.run(60);
  client.join();
  ASSERT_TRUE(result.ok) << result.reason;
  ASSERT_EQ(result.slow.stages.size(), 6u);
  EXPECT_LE(result.slow.stages[3].steps, result.slow.whole.steps);
  EXPECT_GE(result.slow.stages[3].steps + 2, result.slow.whole.steps);
}

// ---- The navigation state as text.

class NavStateTextTest : public SystemNavStateTest
{
protected:
  // Somebody who reads the text from outside, keeping every message.
  struct Reader
  {
    Reader()
    : node("reader", "/", Parameters().arguments()),
      in(node.connect_in<Text>(std::string("/") + SystemNode::kNavStateTopic, events()))
    {
    }

    // What arrived since the last look: how many.
    std::size_t listen()
    {
      return in.drain(
        [this](const Text & text, const crom::SampleInfo & info) {
          texts.push_back(text.data);
          seqs.push_back(info.seq);
        });
    }

    crom::Component node;
    crom::In<Text> in;
    std::vector<std::string> texts;
    std::vector<std::uint64_t> seqs;
  };
};

TEST_F(NavStateTextTest, NothingIsWrittenWhileNobodyReadsIt)
{
  // As often as the slow loop, so that every cycle without a reader would show.
  SystemNode system(
    arguments(
      {"system_node:nav_state_freq:=100.0", "planner_node:dummy.freq:=100.0"}, Plugins::TEST));
  TestView seen(system, "reader");
  const std::string cycles = "test.planner.updates";  // One per cycle of the slow loop.
  Running run(system);
  ASSERT_TRUE(run.wait_for(State::Active));
  ASSERT_TRUE(reaches(seen, cycles, 40));

  // A reader gets only texts written since it came, and its number says how many: the writer
  // keeps the latest only, so what holds on any load is told by counters (CROM 16.18), the
  // cycles of the slow loop that went by meanwhile, not by how often the test looked.
  std::uint64_t last = 0;
  {
    const int joined = value_of<int>(seen, cycles);
    Reader reader;
    ASSERT_TRUE(until([&] {return reader.listen() > 0;}));
    const int first_seen = value_of<int>(seen, cycles);
    EXPECT_LE(reader.seqs.front(), static_cast<std::uint64_t>(first_seen - joined + 1)) <<
      "forty cycles went by, and nothing was written";
    ASSERT_TRUE(until([&] {reader.listen(); return reader.texts.size() >= 20;}));
    const int read_until = value_of<int>(seen, cycles);
    for (std::size_t i = 1; i < reader.seqs.size(); ++i) {
      EXPECT_GT(reader.seqs[i], reader.seqs[i - 1]) << "in order";
    }
    EXPECT_LE(
      reader.seqs.back() - reader.seqs.front(), static_cast<std::uint64_t>(read_until - joined))
      << "one per cycle at most while it reads";
    last = reader.seqs.back();
  }

  // It left: nothing is written again, until somebody else comes.
  const int left_at = value_of<int>(seen, cycles);
  ASSERT_TRUE(reaches(seen, cycles, left_at + 40));
  const int joined_again = value_of<int>(seen, cycles);
  Reader another;
  ASSERT_TRUE(until([&] {return another.listen() > 0;}));
  const int seen_again = value_of<int>(seen, cycles);
  EXPECT_LE(another.seqs.front(), last + 5 + static_cast<std::uint64_t>(seen_again - joined_again))
    << "forty more cycles, and nearly nothing written but since it came";
  const auto result = run.end();
  EXPECT_TRUE(result.ok) << result.reason;
}

TEST_F(NavStateTextTest, TheTextHasEveryKeyWithItsPrinter)
{
  SystemNode system(
    arguments(
      no_ramps(
        {"sensors_node:sensors:=[\"laser\", \"odom\"]", "sensors_node:laser.topic:=scan",
          "sensors_node:laser.type:=sensor_msgs/msg/LaserScan",
          "sensors_node:odom.topic:=robot_odom",
          "sensors_node:odom.type:=nav_msgs/msg/Odometry",
          "system_node:nav_state_freq:=50.0"}), Plugins::TEST));
  TestView mine(system, "test");
  TestView seen(system, "reader");
  mine.set("test.robot_pose", robot_at(1.5, -2.0));
  mine.set("test.command", command(0.25, 0.5));
  Robot robot;
  robot.scans = true;
  robot.odometry = true;
  robot.x = 7.0;
  Reader reader;
  Running run(system);
  Navigator navigator;
  ASSERT_TRUE(run.wait_for(State::Active));
  ASSERT_TRUE(navigator.navigate_to(4.0));
  ASSERT_TRUE(until([&] {return look(seen).has("test.recovery.command_x");}));

  const std::vector<std::string> expected = {"cmd_vel", "cmd_vel.proposal.controller",
    "goal_tolerance.height", "goal_tolerance.position", "goal_tolerance.yaw", "goals", "laser",
    "navigation_paused", "navigation_state", "odom", "path", "robot_pose", "test.command",
    "test.robot_pose", "test.controller.updates", "test.maps.robot_x", "test.planner.updates",
    "test.recovery.navigating"};
  // Every stage has written its key: under load the slowest ones come late.
  const auto complete = [&](const Told & t) {
      for (const auto & key : expected) {
        if (t.keys.count(key) != 1u) {return false;}
      }
      return true;
    };

  // Told with every key the state has: as a view of it says them.
  ASSERT_TRUE(
    until(
      [&] {
        reader.listen();
        // (And with what the slowest stage says of the mission, which it finds out last.)
        return !reader.texts.empty() &&
               told(reader.texts.back()).keys == told(look(seen).debug_string()).keys &&
               complete(told(reader.texts.back())) &&
               reader.texts.back().find("test.recovery.navigating = true\n") != std::string::npos;
      })) << (reader.texts.empty() ? "nothing told" : reader.texts.back()) << "\n--- but:\n" <<
    look(seen).debug_string();
  const std::string text = reader.texts.back();
  const Told all = told(text);
  for (const auto & key : expected) {
    EXPECT_EQ(all.keys.count(key), 1u) << key << " in:\n" << text;
  }

  // Each value as the printer of its type shows it.
  const auto has = [&](const std::string & part) {return text.find(part) != std::string::npos;};
  EXPECT_TRUE(has("navigation_state = State ACTIVE\n")) << text;
  EXPECT_TRUE(has("navigation_paused = false\n")) << text;
  EXPECT_TRUE(has("goal_tolerance.position = 0.030000\n")) << text;
  EXPECT_TRUE(has("} Goals 1 with :\n\t--> (4, 0)\n")) << text;
  EXPECT_TRUE(has("} Odometry with pose: (x: 1.500, y: -2.000, z: 0.000, yaw: 0.000)\n")) << text;
  EXPECT_TRUE(has("} Odometry with pose: (x: 7.000, y: 0.000, z: 0.000, yaw: 0.000)\n")) << text;
  EXPECT_TRUE(has("} Twist with (0.25, 0, 0) (0, 0, 0.5)\n")) << text;
  EXPECT_TRUE(has("test.recovery.navigating = true\n")) << text;
  EXPECT_TRUE(has("test.maps.robot_x = 1.500000\n")) << text;
  EXPECT_TRUE(has("cmd_vel.proposal.controller = { ")) << text;
  EXPECT_TRUE(has("} #")) << "the number of the proposal: " << text;
  // Sorted by key, as debug_string() gives them.
  EXPECT_EQ(text.rfind("cmd_vel = ", 0), 0u) << "the first key";
  EXPECT_LT(text.find("\ncmd_vel.proposal.controller = "), text.find("\ngoals = "));
  EXPECT_LT(text.find("\ngoals = "), text.find("\nrobot_pose = "));

  // What has no printer is told by its type, as the path (official EasyNav has none for it).
  EXPECT_EQ(all.unprinted.count("path"), 1u) << text;
  EXPECT_TRUE(has("path = <")) << text;
  for (const auto & key : all.unprinted) {
    EXPECT_TRUE(key == "path" || key.rfind("diagnostics", 0) == 0) << key << " has no printer";
  }
  const auto result = run.end();
  EXPECT_TRUE(result.ok) << result.reason;
}

TEST_F(NavStateTextTest, TheTextFollowsTheState)
{
  SystemNode system(arguments({"system_node:nav_state_freq:=100.0"}));
  Reader reader;
  Running run(system);
  Navigator navigator;
  const auto tells = [&](const std::string & part) {
      return until(
        [&] {
          reader.listen();
          return !reader.texts.empty() && reader.texts.back().find(part) != std::string::npos;
        });
    };
  ASSERT_TRUE(run.wait_for(State::Active));
  EXPECT_TRUE(tells("navigation_state = State IDLE\n"));
  EXPECT_TRUE(tells("} Goals 0 with :\n"));
  ASSERT_TRUE(navigator.navigate_to(4.0));
  EXPECT_TRUE(tells("navigation_state = State ACTIVE\n"));
  EXPECT_TRUE(tells("} Goals 1 with :\n\t--> (4, 0)\n"));
  navigator.client().pause();
  EXPECT_TRUE(tells("navigation_paused = true\n"));
  navigator.client().cancel();
  EXPECT_TRUE(tells("navigation_state = State IDLE\n"));
  EXPECT_TRUE(tells("navigation_paused = false\n"));
  // With the Dummy plugins nobody leaves a pose, a path or a command while it runs.
  const Told all = told(reader.texts.back());
  EXPECT_EQ(all.keys.count("robot_pose"), 0u);
  EXPECT_EQ(all.keys.count("path"), 0u);
  EXPECT_EQ(all.keys.count("cmd_vel"), 0u);
  const auto result = run.end();
  EXPECT_TRUE(result.ok) << result.reason;
}

TEST_F(NavStateTextTest, ItIsToldAtItsRate)
{
  for (const double rate : {5.0, 20.0, 100.0}) {
    SystemNode system(
      arguments({"system_node:nav_state_freq:=" + easynav::testing::parameter_text(rate)}));
    Reader reader;
    std::atomic<bool> done {false};
    std::thread listening([&] {
        while (!done) {
          reader.listen();
          std::this_thread::sleep_for(5ms);
        }
      });
    const auto result = system.run(100);
    done = true;
    listening.join();
    reader.listen();
    ASSERT_TRUE(result.ok) << result.reason;
    // Localizer, maps, the watch of the goals, planner, recovery, the state as text.
    ASSERT_EQ(result.slow.stages.size(), 6u);
    const double seconds = static_cast<double>(result.slow.whole.steps) / 100.0;
    const double steps = static_cast<double>(result.slow.stages[5].steps);
    EXPECT_NEAR(steps, rate * seconds, 2.0 + 0.05 * rate * seconds) << rate;
    // Somebody read all along: one text for each cycle of the stage.
    EXPECT_NEAR(static_cast<double>(reader.texts.size()), steps, 2.0) << rate;
    ASSERT_FALSE(reader.seqs.empty());
    EXPECT_EQ(reader.seqs.back(), reader.seqs.front() + reader.seqs.size() - 1) << "none lost";
  }
}

TEST_F(NavStateTextTest, WithARateOfZeroItIsNeverTold)
{
  SystemNode system(arguments({"system_node:nav_state_freq:=0.0"}));
  TestView seen(system, "reader");
  Reader reader;
  const auto result = system.run(30);
  ASSERT_TRUE(result.ok) << result.reason;
  EXPECT_EQ(reader.listen(), 0u);
  EXPECT_FALSE(reader.in.has_writer()) << "not even the topic";
  // The state is there all the same, for the nodes.
  EXPECT_TRUE(seen.has("navigation_state"));
  EXPECT_FALSE(look(seen).debug_string().empty());
}

TEST_F(NavStateTextTest, ARateItCannotHaveIsRefusedBeforeAnythingRuns)
{
  // Faster than the slow loop, which runs its stage, or no rate at all.
  // (Not a number is refused by CROM as the value of a parameter, before any node sees it.)
  for (const double wrong : {100.5, 500.0, -1.0, std::numeric_limits<double>::infinity(),
      -std::numeric_limits<double>::infinity()})
  {
    SystemNode system(
      arguments({"system_node:nav_state_freq:=" + easynav::testing::parameter_text(wrong)}));
    easynav::testing::LogCapture log;
    const auto result = system.run(5);
    EXPECT_FALSE(result.ok) << wrong;
    EXPECT_EQ(result.reason, "Invalid parameters") << wrong;
    EXPECT_EQ(result.supervise.steps, 0u) << wrong;
    EXPECT_EQ(log.count({"Invalid parameter", "nav_state_freq"}, "ERROR"), 1u) << wrong;
    EXPECT_EQ(system.state(), State::Unconfigured) << "nothing was even configured";
  }
  // The rate of its loop is the most it can be.
  SystemNode system(arguments({"system_node:nav_state_freq:=100.0"}));
  EXPECT_TRUE(system.run(5).ok);
}

TEST_F(NavStateTextTest, TheNameItHadWhenItWasViewsOfTopicsMeansNothingNow)
{
  SystemNode system(arguments({"system_node:stringview_freq:=0.0"}));
  const auto result = system.run(10);
  ASSERT_TRUE(result.ok) << result.reason;
  EXPECT_EQ(result.slow.stages.size(), 6u) << "told at its own rate, 5 Hz by default";
  EXPECT_DOUBLE_EQ(system.param("nav_state_freq", 5.0).get(), 5.0);
}

TEST_F(NavStateTextTest, ItsRateFollowsAReconfiguration)
{
  // Never at first; then a recovery system asks for it, and later for none again.
  SystemNode system(
    arguments(
      {"system_node:nav_state_freq:=0.0", "recovery_node:recovery_manager.freq:=100.0"}));
  ASSERT_TRUE(system.request_reconfigure({{"system_node", {"nav_state_freq", 50.0}}}, "tell it"));
  Reader reader;
  std::atomic<bool> done {false};
  std::thread listening([&] {
      while (!done) {
        reader.listen();
        std::this_thread::sleep_for(5ms);
      }
    });
  const auto result = system.run(60);
  done = true;
  listening.join();
  ASSERT_TRUE(result.ok) << result.reason;
  EXPECT_EQ(result.slow.stages.size(), 6u) << "the loops that ran last had its stage";
  ASSERT_GE(reader.texts.size(), 5u);
  // The parameters changed are in the state, and so in its text.
  EXPECT_NE(
    reader.texts.back().find("reconfigured_parameters = 1 [system_node/nav_state_freq]\n"),
    std::string::npos) << reader.texts.back();

  // A rate it cannot have is undone, as that of any other stage.
  SystemNode another(arguments({"recovery_node:recovery_manager.freq:=100.0"}));
  ASSERT_TRUE(
    another.request_reconfigure({{"system_node", {"nav_state_freq", 500.0}}}, "too fast"));
  easynav::testing::LogCapture log;
  const auto again = another.run(30);
  EXPECT_TRUE(again.ok) << again.reason;
  EXPECT_DOUBLE_EQ(another.param("nav_state_freq", 5.0).get(), 5.0);
  EXPECT_EQ(log.count({"Reconfiguration failed, restoring the previous values"}, "ERROR"), 1u);
  EXPECT_TRUE(another.get_reconfigured_parameters().empty());
}
