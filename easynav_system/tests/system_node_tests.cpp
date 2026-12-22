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

#include <atomic>
#include <chrono>
#include <memory>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "gtest/gtest.h"

#include "crom/easynav_interfaces/msg/navigation_state.hpp"
#include "crom/std_msgs/msg/string.hpp"

#include "crom/geometry_msgs/msg/pose_stamped.hpp"
#include "crom/geometry_msgs/msg/twist.hpp"
#include "crom/nav_msgs/msg/odometry.hpp"
#include "crom/sensor_msgs/msg/laser_scan.hpp"

#include "easynav_common/RobotGeometry.hpp"
#include "easynav_common/TFInfo.hpp"
#include "easynav_common/Time.hpp"
#include "easynav_common/testing/Domain.hpp"
#include "easynav_common/testing/LogCapture.hpp"
#include "easynav_core/VelocityCommand.hpp"
#include "easynav_recovery/DummyRecoveryManager.hpp"
#include "easynav_system/SystemNode.hpp"

using easynav::SystemNode;
using easynav::testing::Parameters;
using State = crom::State;
using namespace std::chrono_literals;

class SystemNodeTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    easynav::set_tf_info(easynav::TFInfo());
    easynav::RobotGeometryRegistry::getInstance()->set_geometry(easynav::RobotGeometry{});
  }

  // EasyNav with the dummy plugin of every kind, and loops slow enough to count their
  // cycles: the three at 100 per second, without asking for real time.
  static Parameters dummies()
  {
    const std::vector<std::string> one {"dummy"};
    return Parameters().set("rt_freq", 100.0).set("freq", 100.0).set("slow_freq", 100.0)
           .set("use_real_time", false)
           .set("controller_types", one).set("dummy.plugin", "easynav_controller/DummyController")
           .set("localizer_types", one).set("planner_types", one).set("map_types", one);
  }

  // The same, with the class of each plugin said to the node it is for.
  static std::vector<std::string> arguments(Parameters parameters = dummies())
  {
    auto all = parameters.arguments();
    for (const auto & [node, plugin] : std::vector<std::pair<std::string, std::string>>{
      {"controller_node", "easynav_controller/DummyController"},
      {"localizer_node", "easynav_localizer/DummyLocalizer"},
      {"planner_node", "easynav_planner/DummyPlanner"},
      {"maps_manager_node", "easynav_maps_manager/DummyMapsManager"}})
    {
      all.push_back("-p");
      all.push_back(node + ":dummy.plugin:=" + plugin);
    }
    return all;
  }

  easynav::testing::Domain domain_;
};

TEST_F(SystemNodeTest, ItIsSevenComponentsWithOneLifeCycle)
{
  SystemNode system(arguments());
  EXPECT_EQ(system.name(), "system_node");
  EXPECT_EQ(system.controller_node().name(), "controller_node");
  EXPECT_EQ(system.recovery_node().name(), "recovery_node");
  // Each one already follows the system.
  EXPECT_THROW(system.sensors_node().follow(system), crom::Error);
  EXPECT_EQ(system.planner_node().state(), crom::State::Unconfigured);
}

TEST_F(SystemNodeTest, TheViewsForPeopleGoAtTheirRateOrNotAtAll)
{
  // None: one stage less, and nobody writes a view.
  auto without = arguments();
  without.insert(without.end(), {"-p", "system_node:stringview_freq:=0.0"});
  {
    SystemNode system(without);
    crom::Component outside("outside", "/", Parameters().arguments());
    auto view = outside.connect_in<crom::std_msgs::msg::String>("/navigation_state/stringview");
    const auto result = system.run(10);
    ASSERT_TRUE(result.ok) << result.reason;
    // Localizer, maps, the watch of the goals, planner and recovery.
    EXPECT_EQ(result.slow.stages.size(), 5u);
    EXPECT_EQ(view.get(), nullptr);
  }
  // By default: the state of the navigation, as text, for whoever reads it (and looks at it
  // while EasyNav runs, as the TUI does).
  {
    SystemNode system(arguments());
    crom::Component outside("outside", "/", Parameters().arguments());
    auto view = outside.connect_in<crom::std_msgs::msg::String>("/navigation_state/stringview");
    std::atomic<bool> running{true};
    std::string seen;
    std::thread reader([&] {
        while (running) {
          if (const auto * text = view.get()) {
            seen = text->data;
          }
          std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
      });
    const auto result = system.run(50);
    running = false;
    reader.join();
    ASSERT_TRUE(result.ok) << result.reason;
    EXPECT_NE(seen.find("State IDLE"), std::string::npos) << seen;
  }
  // Faster than its loop, or a rate that is none: refused before anything runs.
  for (const std::string rate : {"500.0", "-1.0"}) {
    auto wrong = arguments();
    wrong.insert(wrong.end(), {"-p", "system_node:stringview_freq:=" + rate});
    SystemNode system(wrong);
    easynav::testing::LogCapture log;
    const auto result = system.run(5);
    EXPECT_FALSE(result.ok) << rate;
    EXPECT_EQ(log.count({"stringview_freq"}, "ERROR"), 1u) << rate;
  }
}

TEST_F(SystemNodeTest, LaunchedInANamespaceAllOfItGoesThere)
{
  // As a launch file with a namespace does: every component, and every topic it uses.
  auto in_robot1 = arguments();
  in_robot1.insert(in_robot1.end(), {"-r", "__ns:=/robot1"});
  SystemNode system(in_robot1);
  for (crom::Component * node : std::initializer_list<crom::Component *>{&system,
      &system.controller_node(), &system.localizer_node(), &system.maps_manager_node(),
      &system.planner_node(), &system.recovery_node(), &system.sensors_node()})
  {
    EXPECT_EQ(node->node_namespace(), "/robot1") << node->name();
  }
  crom::Component outside("outside", "/", Parameters().arguments());
  auto mine =
    outside.connect_in<crom::easynav_interfaces::msg::NavigationState>("/robot1/navigation_state");
  auto root =
    outside.connect_in<crom::easynav_interfaces::msg::NavigationState>("/navigation_state");
  const auto result = system.run(5);
  ASSERT_TRUE(result.ok) << result.reason;
  EXPECT_NE(mine.get(), nullptr) << "its state, in its namespace";
  EXPECT_EQ(root.get(), nullptr) << "nothing in the root namespace";
}

TEST_F(SystemNodeTest, EveryNodeIsTakenThroughEachTransitionAndBack)
{
  SystemNode system(arguments());
  const auto states = [&] {
      return std::vector<State>{system.state(), system.controller_node().state(),
      system.localizer_node().state(), system.maps_manager_node().state(),
      system.planner_node().state(), system.recovery_node().state(),
      system.sensors_node().state()};
    };
  const auto all = [](State state) {return std::vector<State>(7, state);};
  for (int round = 0; round < 2; ++round) {
    EXPECT_TRUE(easynav::make_transition(system, crom::Transition::Configure));
    EXPECT_EQ(states(), all(State::Inactive));
    EXPECT_NE(system.recovery_node().get_recovery_manager(), nullptr);
    EXPECT_EQ(system.controller_node().get_loaded_controller(), "dummy");
    EXPECT_TRUE(easynav::make_transition(system, crom::Transition::Activate));
    EXPECT_EQ(states(), all(State::Active));
    // Out of order: nothing moves.
    EXPECT_FALSE(easynav::make_transition(system, crom::Transition::Configure));
    EXPECT_FALSE(easynav::make_transition(system, crom::Transition::Cleanup));
    EXPECT_EQ(states(), all(State::Active));
    EXPECT_TRUE(easynav::make_transition(system, crom::Transition::Deactivate));
    EXPECT_EQ(states(), all(State::Inactive));
    EXPECT_TRUE(easynav::make_transition(system, crom::Transition::Cleanup));
    EXPECT_EQ(states(), all(State::Unconfigured));
    EXPECT_EQ(system.controller_node().get_loaded_controller(), "");
  }
  EXPECT_TRUE(easynav::make_transition(system, crom::Transition::Shutdown));
  EXPECT_EQ(states(), all(State::Finalized));
}

TEST_F(SystemNodeTest, OneNodeThatCannotBeConfiguredLeavesNobodyHalfWay)
{
  // The planner is the fourth to be configured (sensors, maps manager and localizer were
  // already); the controller, after it, is never asked.
  auto with_broken_planner = arguments();
  with_broken_planner.push_back("-p");
  with_broken_planner.push_back("planner_node:dummy.plugin:=easynav_planner/NoSuchPlanner");
  SystemNode system(with_broken_planner);
  easynav::testing::LogCapture log;
  EXPECT_FALSE(easynav::make_transition(system, crom::Transition::Configure));
  EXPECT_EQ(system.state(), State::Unconfigured);
  EXPECT_EQ(system.controller_node().state(), State::Unconfigured);
  EXPECT_EQ(system.localizer_node().state(), State::Unconfigured);
  EXPECT_EQ(system.maps_manager_node().state(), State::Unconfigured);
  EXPECT_EQ(system.sensors_node().state(), State::Unconfigured);
  EXPECT_EQ(system.controller_node().get_loaded_controller(), "");
  EXPECT_EQ(log.count({"/planner_node refused to configure", "nobody made it"}, "ERROR"), 1u);
  EXPECT_FALSE(easynav::make_transition(system, crom::Transition::Activate));
}

TEST_F(SystemNodeTest, TheFramesAndTheGeometryOfTheRobotAreSetWhenItIsConfigured)
{
  SystemNode system(
    arguments(
      dummies().set("tf_prefix", "r1").set("robot_frame", "base").set("map_frame", "world_map")
      .set("robot_geometry.radius", 0.4).set("robot_geometry.height", 1.1)));
  ASSERT_TRUE(easynav::make_transition(system, crom::Transition::Configure));
  const auto frames = easynav::get_tf_info();
  EXPECT_EQ(frames.robot_frame, "r1/base");
  EXPECT_EQ(frames.map_frame, "r1/world_map");
  EXPECT_EQ(frames.odom_frame, "r1/odom");
  const auto geometry = easynav::RobotGeometryRegistry::getInstance()->get_geometry();
  EXPECT_DOUBLE_EQ(geometry.radius, 0.4);
  EXPECT_DOUBLE_EQ(geometry.inscribed_radius, 0.4) << "a round robot, unless told otherwise";
  EXPECT_DOUBLE_EQ(geometry.height, 1.1);
  EXPECT_TRUE(easynav::RobotGeometryRegistry::getInstance()->is_configured("radius"));
  EXPECT_FALSE(easynav::RobotGeometryRegistry::getInstance()->is_configured("inscribed_radius"));
}

TEST_F(SystemNodeTest, AFootprintGivesTheRadiiUnlessTheyAreGiven)
{
  const std::vector<double> rectangle {0.4, 0.2, -0.4, 0.2, -0.4, -0.2, 0.4, -0.2};
  SystemNode system(arguments(dummies().set("robot_geometry.footprint", rectangle)));
  ASSERT_TRUE(easynav::make_transition(system, crom::Transition::Configure));
  const auto geometry = easynav::RobotGeometryRegistry::getInstance()->get_geometry();
  ASSERT_EQ(geometry.footprint.size(), 4u);
  EXPECT_NEAR(geometry.radius, std::hypot(0.4, 0.2), 1e-12);
  EXPECT_NEAR(geometry.inscribed_radius, 0.2, 1e-12);
}

TEST_F(SystemNodeTest, ParametersThatMakeNoSenseAreAllToldAndNothingRuns)
{
  const std::vector<double> two_points {0.1, 0.1, 0.2, 0.2};
  const std::vector<double> odd {0.1, 0.1, 0.2, 0.2, 0.3, 0.3, 0.4};
  struct Case {Parameters parameters; std::string told;};
  const std::vector<Case> cases {
    {dummies().set("freq", 0.0), "Invalid parameter: freq"},
    {dummies().set("slow_freq", 0.0), "Invalid parameter: slow_freq"},
    {dummies().set("rt_freq", -5.0), "Invalid parameter: rt_freq"},
    {dummies().set("robot_geometry.radius", -0.1), "Invalid parameter: robot_geometry.radius"},
    {dummies().set("robot_geometry.footprint", two_points), "robot_geometry.footprint (4 values"},
    {dummies().set("robot_geometry.footprint", odd), "robot_geometry.footprint (7 values"},
    {dummies().set("use_cmd_vel_stamped", true),
      "it is controller_node.use_cmd_vel_stamped now"},
  };
  for (const auto & item : cases) {
    SystemNode system(arguments(item.parameters));
    easynav::testing::LogCapture log;
    const auto result = system.run(5);
    EXPECT_FALSE(result.ok) << item.told;
    EXPECT_EQ(result.reason, "Invalid parameters") << item.told;
    EXPECT_EQ(result.nort.whole.steps, 0u) << item.told;
    EXPECT_GE(log.count({item.told}, "ERROR"), 1u) << item.told;
  }
}

TEST_F(SystemNodeTest, AStageCannotRunMoreOftenThanItsLoop)
{
  auto fast = arguments();
  for (const std::string override : {"planner_node:dummy.freq:=500.0",
      "controller_node:dummy.rt_freq:=150.0"})
  {
    fast.push_back("-p");
    fast.push_back(override);
  }
  SystemNode system(fast);
  easynav::testing::LogCapture log;
  const auto result = system.run(5);
  EXPECT_FALSE(result.ok);
  EXPECT_EQ(result.reason, "Invalid parameters");
  // Both are told, not just the first one found.
  EXPECT_EQ(
    log.count({"planner_node", "freq = 500.0 Hz: above slow_freq = 100.0 Hz"}, "ERROR"), 1u);
  EXPECT_EQ(
    log.count({"controller_node", "rt_freq = 150.0 Hz: above rt_freq = 100.0 Hz"}, "ERROR"), 1u);
}

TEST_F(SystemNodeTest, ItRunsItsThreeLoopsWithEveryStageAtItsRate)
{
  auto with_rates = arguments();
  for (const std::string override : {"planner_node:dummy.freq:=10.0",
      "maps_manager_node:dummy.freq:=20.0", "localizer_node:dummy.freq:=50.0",
      "localizer_node:dummy.rt_freq:=50.0", "controller_node:dummy.rt_freq:=25.0",
      "recovery_node:recovery_manager.freq:=10.0"})
  {
    with_rates.push_back("-p");
    with_rates.push_back(override);
  }
  SystemNode system(with_rates);
  // 100 cycles of the loop that is not real-time: one second.
  const auto result = system.run(100);
  EXPECT_TRUE(result.ok) << result.reason;
  EXPECT_EQ(result.reason, "");

  // The fast loop: system, sensors and goals.
  ASSERT_EQ(result.nort.stages.size(), 3u);
  EXPECT_EQ(result.nort.whole.steps, 100u);
  const auto & nort = result.nort.stages;
  // The first cycle is the one that configures and activates: the system runs in all of
  // them, and those that follow it from the next one.
  EXPECT_EQ(nort[0].steps, 100u);
  EXPECT_NEAR(static_cast<double>(nort[1].steps), 100.0, 2.0);
  EXPECT_NEAR(static_cast<double>(nort[2].steps), 100.0, 2.0);

  // The slow loop ran next to it for the same second: localizer, maps, planner, recovery,
  // and the text of each topic for people (views, 5 Hz by default).
  // (and the one that tells the planner the goals changed, in every cycle of the loop)
  ASSERT_EQ(result.slow.stages.size(), 6u);
  const auto & slow = result.slow.stages;
  const double slow_seconds = static_cast<double>(result.slow.whole.steps) / 100.0;
  EXPECT_GT(slow_seconds, 0.6);
  EXPECT_LT(slow_seconds, 1.4);
  EXPECT_NEAR(static_cast<double>(slow[0].steps), 50.0 * slow_seconds, 4.0);
  EXPECT_NEAR(static_cast<double>(slow[1].steps), 20.0 * slow_seconds, 3.0);
  EXPECT_EQ(slow[2].steps, result.slow.whole.steps) << "the watch of the goals";
  EXPECT_NEAR(static_cast<double>(slow[3].steps), 10.0 * slow_seconds, 3.0);
  EXPECT_NEAR(static_cast<double>(slow[4].steps), 10.0 * slow_seconds, 3.0);
  EXPECT_NEAR(static_cast<double>(slow[5].steps), 5.0 * slow_seconds, 2.0);

  // The real-time loop ran next to it for the same second: sensors, localizer, controller,
  // recovery, command.
  ASSERT_EQ(result.rt.stages.size(), 5u);
  const auto & rt = result.rt.stages;
  EXPECT_GT(rt[0].steps, 60u);
  EXPECT_LT(rt[0].steps, 140u);
  const double seconds = static_cast<double>(rt[0].steps) / 100.0;
  EXPECT_NEAR(static_cast<double>(rt[1].steps), 50.0 * seconds, 5.0);
  // The dummy localizer gives no pose: the controller never computes (its freshness
  // contract), and every one of its cycles is held. It runs behind the localizer, whose
  // cycles make it run besides its 25 Hz.
  EXPECT_EQ(rt[2].steps, 0u);
  EXPECT_NEAR(static_cast<double>(rt[2].held), 50.0 * seconds, 5.0);
  // The recovery system and the command, in every cycle of the loop: nothing to configure.
  EXPECT_NEAR(static_cast<double>(rt[3].steps), static_cast<double>(rt[0].steps), 2.0);
  EXPECT_NEAR(static_cast<double>(rt[4].steps), static_cast<double>(rt[0].steps), 2.0);
  EXPECT_FALSE(result.rt.whole.realtime.has_value()) << "it was not asked for";

  // And when it ends, EasyNav is over.
  EXPECT_EQ(system.state(), State::Finalized);
  EXPECT_EQ(system.controller_node().state(), State::Finalized);
  EXPECT_TRUE(crom::ok()) << "what it asked of its loops is not left behind";
}

// The steps of the real-time stages of the localizer and the controller, at 5 Hz each in a
// loop at 100 Hz, in a run of about a second in which a laser publishes every 20 ms (or
// never, with `scans` false), with these parameters of single nodes besides.
static std::pair<std::uint64_t, std::uint64_t> triggered_steps(
  const std::vector<std::string> & of_nodes, bool scans = true)
{
  const std::vector<std::string> one {"dummy"};
  auto all = Parameters().set("rt_freq", 100.0).set("freq", 100.0).set("slow_freq", 100.0)
    .set("use_real_time", false).set("controller_types", one).set("localizer_types", one)
    .set("planner_types", one).set("map_types", one)
    .set("sensors", std::vector<std::string>{"laser"}).arguments();
  std::vector<std::string> each {
    "controller_node:dummy.plugin:=easynav_controller/DummyController",
    "localizer_node:dummy.plugin:=easynav_localizer/DummyLocalizer",
    "planner_node:dummy.plugin:=easynav_planner/DummyPlanner",
    "maps_manager_node:dummy.plugin:=easynav_maps_manager/DummyMapsManager",
    "localizer_node:dummy.rt_freq:=5.0", "controller_node:dummy.rt_freq:=5.0",
    "sensors_node:laser.topic:=scan", "sensors_node:laser.type:=sensor_msgs/msg/LaserScan"};
  each.insert(each.end(), of_nodes.begin(), of_nodes.end());
  for (const auto & parameter : each) {
    all.push_back("-p");
    all.push_back(parameter);
  }
  SystemNode system(all);
  crom::Component driver("driver", "/", Parameters().arguments());
  auto scan_out = driver.connect_out<crom::sensor_msgs::msg::LaserScan>("/scan");
  std::atomic<bool> done{false};
  std::thread laser([&] {
      crom::sensor_msgs::msg::LaserScan scan;
      scan.header.frame_id = "base_link";
      scan.angle_increment = 0.1F;
      scan.range_max = 10.0F;
      scan.ranges = {1.0F, 1.0F, 1.0F};
      while (!done) {
        if (scans) {
          scan.header.stamp = easynav::to_stamp(driver.now());
          scan.ranges[0] += 0.001F;  // Another scan: another perception.
          scan_out.set(scan);
        }
        std::this_thread::sleep_for(20ms);
      }
    });
  const auto result = system.run(100);
  done = true;
  laser.join();
  EXPECT_TRUE(result.ok) << result.reason;
  // sensors, localizer, controller, recovery, command. The controller has no pose to work
  // with (the dummy localizer gives none): its cycles are held, and counted as such.
  EXPECT_EQ(result.rt.stages.size(), 5u);
  return {result.rt.stages[1].steps, result.rt.stages[2].steps + result.rt.stages[2].held};
}

TEST_F(SystemNodeTest, TheLocalizerAndTheControllerRunAtOnceWhenASensorHasNewData)
{
  // By their rates alone: about five cycles each in a second.
  const auto [quiet_localizer, quiet_controller] = triggered_steps({}, false);
  EXPECT_LE(quiet_localizer, 8u);
  EXPECT_LE(quiet_controller, 8u);
  // With a laser every 20 ms: about fifty, one per scan.
  const auto [localizer, controller] = triggered_steps({});
  EXPECT_GE(localizer, 25u) << "it ran for the scans, not only at 5 Hz";
  EXPECT_LE(localizer, 70u);
  // The controller, for the scans and whenever the localizer ran.
  EXPECT_GE(controller, 25u);
}

TEST_F(SystemNodeTest, ThePlannerPlansAtOnceWhenTheGoalsChange)
{
  // The planner once per second, in a slow loop at 100 Hz: in a run of a second it plans
  // once or twice by its rate, and once more for each mission that starts.
  const auto planner_steps = [](int goals) {
      auto slow_planner = arguments();
      slow_planner.insert(slow_planner.end(), {"-p", "planner_node:dummy.freq:=1.0"});
      SystemNode system(slow_planner);
      crom::Component outside("outside", "/", Parameters().arguments());
      auto goal = outside.connect_out<crom::geometry_msgs::msg::PoseStamped>("/goal_pose");
      std::thread client([&] {
          const auto deadline = std::chrono::steady_clock::now() + 10s;
          while (system.state() != State::Active && std::chrono::steady_clock::now() < deadline) {
            std::this_thread::sleep_for(2ms);
          }
          for (int i = 0; i < goals; ++i) {
            std::this_thread::sleep_for(150ms);
            crom::geometry_msgs::msg::PoseStamped pose;
            pose.header.frame_id = "map";
            pose.pose.position.x = 1.0 + i;
            pose.pose.orientation.w = 1.0;
            goal.set(pose);
          }
        });
      const auto result = system.run(100);
      client.join();
      EXPECT_TRUE(result.ok) << result.reason;
      // Localizer, maps, the watch of the goals, planner, recovery, views.
      EXPECT_EQ(result.slow.stages.size(), 6u);
      return result.slow.stages[3].steps;
    };
  const auto quiet = planner_steps(0);
  EXPECT_LE(quiet, 2u);
  const auto busy = planner_steps(3);
  EXPECT_GE(busy, quiet + 2) << "it planned for the new goals without waiting for its second";
}

TEST_F(SystemNodeTest, ASensorThatDoesNotTriggerLeavesThemAtTheirRates)
{
  const auto [localizer, controller] = triggered_steps({"sensors_node:laser.trigger:=false"});
  EXPECT_LE(localizer, 8u);
  EXPECT_LE(controller, 8u);
}

TEST_F(SystemNodeTest, APluginRunsForNewDataAtMostAsOftenAsItSays)
{
  // Fifty scans per second, the localizer at most ten times: it never follows the sensor
  // to its rate. The controller, with no limit of its own, runs when the localizer does.
  const auto [localizer, controller] = triggered_steps({"localizer_node:dummy.rt_max_freq:=10.0"});
  EXPECT_GE(localizer, 7u);
  EXPECT_LE(localizer, 14u);
  EXPECT_GE(controller, 25u) << "the scans still make it run";
  const auto [limited_localizer, limited_controller] = triggered_steps(
    {"localizer_node:dummy.rt_max_freq:=10.0", "controller_node:dummy.rt_max_freq:=10.0"});
  EXPECT_LE(limited_localizer, 14u);
  EXPECT_GE(limited_controller, 7u);
  EXPECT_LE(limited_controller, 14u);
}

TEST_F(SystemNodeTest, ALimitBelowItsRateOrAboveItsLoopIsToldAndNothingRuns)
{
  for (const std::string wrong : {"localizer_node:dummy.rt_max_freq:=20.0",
      "controller_node:dummy.rt_max_freq:=500.0", "localizer_node:dummy.rt_max_freq:=-1.0"})
  {
    auto bad = arguments();
    for (const std::string & parameter : {std::string("localizer_node:dummy.rt_freq:=50.0"),
        std::string("controller_node:dummy.rt_freq:=50.0"), wrong})
    {
      bad.push_back("-p");
      bad.push_back(parameter);
    }
    SystemNode system(bad);
    easynav::testing::LogCapture log;
    const auto result = system.run(5);
    EXPECT_FALSE(result.ok) << wrong;
    EXPECT_EQ(result.reason, "Invalid parameters") << wrong;
    EXPECT_EQ(log.count({"at most rt_max_freq"}, "ERROR"), 1u) << wrong;
  }
}

TEST_F(SystemNodeTest, TheControllerComputesOnlyWhileTheRobotPoseIsRecent)
{
  auto with_contract = arguments();
  for (const std::string override : {"controller_node:dummy.rt_freq:=100.0",
      "controller_node:pose_max_age:=0.1"})
  {
    with_contract.push_back("-p");
    with_contract.push_back(override);
  }
  SystemNode system(with_contract);
  crom::Component localizer("localizer", "/", Parameters().arguments());
  auto pose = localizer.connect_out<crom::nav_msgs::msg::Odometry>("/odometry/filtered");
  std::thread giving([&] {
      // A pose every few milliseconds for 400 ms once EasyNav works, and then none.
      const auto deadline = std::chrono::steady_clock::now() + 10s;
      while (system.state() != State::Active && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(1ms);
      }
      const auto until = std::chrono::steady_clock::now() + 400ms;
      while (std::chrono::steady_clock::now() < until) {
        crom::nav_msgs::msg::Odometry odom;
        odom.header.stamp = easynav::to_stamp(localizer.now());
        pose.set(odom);
        std::this_thread::sleep_for(2ms);
      }
    });
  const auto result = system.run(100);
  giving.join();
  ASSERT_TRUE(result.ok) << result.reason;
  const auto & controller = result.rt.stages.at(2);
  // About 40 cycles with a pose, and the rest held: loose, the loops are not real-time here.
  EXPECT_GE(controller.steps, 15u);
  EXPECT_LE(controller.steps, 70u);
  EXPECT_GE(controller.held, 15u);
}

TEST_F(SystemNodeTest, IfItCannotBeConfiguredItEndsAndSaysSo)
{
  auto broken = arguments();
  broken.push_back("-p");
  broken.push_back("localizer_node:dummy.plugin:=easynav_localizer/NoSuchLocalizer");
  SystemNode system(broken);
  const auto start = std::chrono::steady_clock::now();
  const auto result = system.run();
  EXPECT_LT(std::chrono::steady_clock::now() - start, 5s) << "it does not stay waiting";
  EXPECT_FALSE(result.ok);
  EXPECT_EQ(result.reason, "Unable to configure EasyNav");
  // Nothing of EasyNav ever ran.
  for (const auto & stage : result.rt.stages) {
    EXPECT_EQ(stage.steps, 0u);
  }
  EXPECT_TRUE(crom::ok());
}

TEST_F(SystemNodeTest, AShutdownRequestedByTheRecoverySystemEndsItWithItsReason)
{
  SystemNode system(arguments());
  std::thread recovery([&] {
      // Once EasyNav works, something unrecoverable is found.
      const auto deadline = std::chrono::steady_clock::now() + 10s;
      while (system.state() != State::Active && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(2ms);
      }
      std::this_thread::sleep_for(50ms);
      system.request_shutdown("the map is gone");
      system.request_shutdown("a later reason");
    });
  const auto result = system.run();
  recovery.join();
  EXPECT_FALSE(result.ok);
  EXPECT_EQ(result.reason, "the map is gone") << "the first reason is the one kept";
  EXPECT_TRUE(system.is_shutdown_requested());
  EXPECT_GT(result.nort.stages[0].steps, 2u);
  EXPECT_EQ(system.state(), State::Finalized);
}

TEST_F(SystemNodeTest, WhenItEndsTheRobotIsLeftStopped)
{
  // A robot that reaches any speed at once and brakes at one metre per second squared.
  auto with_limits = arguments(
    dummies().set("robot_limits.max_linear_vel", 1.0).set("robot_limits.max_linear_acc", 1000.0)
    .set("robot_limits.max_linear_decel", 1.0));
  SystemNode system(with_limits);
  crom::Component robot("robot", "/", Parameters().arguments());
  auto cmd_vel = robot.connect_in<crom::geometry_msgs::msg::Twist>("cmd_vel");
  auto takeover = robot.connect_out<crom::geometry_msgs::msg::TwistStamped>(
    easynav::kTakeoverVelocityTopic);
  std::atomic<double> top {0.0};
  std::thread driver([&] {
      // Something keeps commanding the robot, as a recovery behaviour would.
      const auto deadline = std::chrono::steady_clock::now() + 10s;
      while (system.state() != State::Finalized &&
      std::chrono::steady_clock::now() < deadline)
      {
        crom::geometry_msgs::msg::TwistStamped cmd;
        cmd.twist.linear.x = 0.5;
        takeover.set(cmd);
        if (const auto * twist = cmd_vel.get()) {
          top = std::max(top.load(), twist->linear.x);
        }
        std::this_thread::sleep_for(1ms);
      }
    });
  const auto result = system.run(50);
  driver.join();
  EXPECT_TRUE(result.ok) << result.reason;
  EXPECT_NEAR(top.load(), 0.5, 1e-9) << "it was moving";
  ASSERT_NE(cmd_vel.get(), nullptr);
  EXPECT_EQ(*cmd_vel.get(), crom::geometry_msgs::msg::Twist()) << "and the last word is a stop";
}

TEST_F(SystemNodeTest, TheRecoverySystemWorksInBothLoopsAndAsksThingsOfTheSystem)
{
  SystemNode system(arguments());
  ASSERT_TRUE(easynav::make_transition(system, crom::Transition::Configure));
  auto manager = std::dynamic_pointer_cast<easynav::DummyRecoveryManager>(
    system.recovery_node().get_recovery_manager());
  ASSERT_NE(manager, nullptr);
  ASSERT_TRUE(easynav::make_transition(system, crom::Transition::Activate));
  EXPECT_TRUE(manager->is_active());
  // Without a mission there is nothing to abort, and nothing breaks.
  EXPECT_NO_THROW(system.abort_mission("nothing to abort"));
  EXPECT_NO_THROW(system.hold_mission_progress(true));
  EXPECT_NO_THROW(system.hold_mission_progress(false));
  ASSERT_TRUE(easynav::make_transition(system, crom::Transition::Deactivate));
  EXPECT_FALSE(manager->is_active());
}

TEST_F(SystemNodeTest, AnAbortAskedFromAnotherLoopEndsTheMissionInTheGoalsLoop)
{
  // The recovery system runs in the slow and the real-time loops; the mission lives in the
  // fast one. An abort asked from another thread is applied there, once.
  SystemNode system(arguments());
  crom::Component outside("outside", "/", Parameters().arguments());
  auto goal = outside.connect_out<crom::geometry_msgs::msg::PoseStamped>("/goal_pose");
  auto state =
    outside.connect_in<crom::easynav_interfaces::msg::NavigationState>("/navigation_state");
  using Nav = crom::easynav_interfaces::msg::NavigationState;
  const auto wait_for = [&](std::uint8_t wanted) {
      const auto deadline = std::chrono::steady_clock::now() + 10s;
      while (std::chrono::steady_clock::now() < deadline) {
        if (const auto * now = state.get(); now && now->state == wanted) {
          return true;
        }
        std::this_thread::sleep_for(5ms);
      }
      return false;
    };
  easynav::testing::LogCapture log;
  std::atomic<bool> done{false};
  bool active = false, idle_again = false;
  std::thread other_loop([&] {
      const auto deadline = std::chrono::steady_clock::now() + 10s;
      while (system.state() != State::Active && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(2ms);
      }
      crom::geometry_msgs::msg::PoseStamped pose;
      pose.header.frame_id = "map";
      pose.pose.position.x = 5.0;
      pose.pose.orientation.w = 1.0;
      goal.set(pose);
      active = wait_for(Nav::ACTIVE);
      // As the recovery system would, from its own loop; twice: the first reason is told.
      system.abort_mission("the map is gone");
      system.abort_mission("a later reason");
      idle_again = wait_for(Nav::IDLE);
      // Without a mission, nothing to abort.
      system.abort_mission("nothing to abort");
      std::this_thread::sleep_for(50ms);
      done = true;
      system.request_shutdown("test over");
    });
  const auto result = system.run();
  other_loop.join();
  EXPECT_TRUE(done);
  EXPECT_TRUE(active) << "the goal started a mission";
  EXPECT_TRUE(idle_again) << "the abort ended it";
  EXPECT_EQ(log.count({"Mission aborted by recovery: the map is gone"}, "ERROR"), 1u);
  EXPECT_EQ(log.count({"a later reason"}, "ERROR"), 0u);
  EXPECT_EQ(log.count({"nothing to abort"}, "ERROR"), 0u);
  EXPECT_EQ(result.reason, "test over");
}
