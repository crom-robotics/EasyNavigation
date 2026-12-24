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
/// \brief A recovery system has parameters of EasyNav changed and restored: when it is
/// applied, what happens when it cannot be, and what is kept.

#include <algorithm>
#include <chrono>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "gtest/gtest.h"

#include "crom/geometry_msgs/msg/pose_stamped.hpp"
#include "crom/nav_msgs/msg/goals.hpp"
#include "crom/nav_msgs/msg/path.hpp"

#include "easynav_common/RobotGeometry.hpp"
#include "easynav_common/TFInfo.hpp"
#include "easynav_common/testing/Domain.hpp"
#include "easynav_common/testing/LogCapture.hpp"
#include "easynav_recovery/DummyRecoveryManager.hpp"
#include "easynav_system/SystemNode.hpp"

#include "SystemHarness.hpp"

using easynav::ParameterChange;
using easynav::SystemNode;
using easynav::testing::Parameters;
using State = crom::State;
using namespace std::chrono_literals;
namespace st = easynav_system_tests;

namespace
{

const char kSpeed[] = "robot_limits.max_linear_vel";
const char kSpeedKey[] = "controller_node/robot_limits.max_linear_vel";

class SystemReconfigureTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    easynav::set_tf_info(easynav::TFInfo());
    easynav::RobotGeometryRegistry::getInstance()->set_geometry(easynav::RobotGeometry{});
  }

  // EasyNav with the dummy plugin of every kind, the chains and activities at 100 per second, and
  // these parameters of single nodes ("node:name:=value").
  static std::vector<std::string> arguments(const std::vector<std::string> & of_nodes = {})
  {
    const std::vector<std::string> one {"dummy"};
    auto all = Parameters().set("rt_freq", 100.0).set("freq", 100.0).set("slow_freq", 100.0)
      .set("use_real_time", false).set("controller_types", one).set("localizer_types", one)
      .set("planner_types", one).set("map_types", one).arguments();
    std::vector<std::string> each {
      "controller_node:dummy.plugin:=easynav_controller/DummyController",
      "localizer_node:dummy.plugin:=easynav_localizer/DummyLocalizer",
      "planner_node:dummy.plugin:=easynav_planner/DummyPlanner",
      "maps_manager_node:dummy.plugin:=easynav_maps_manager/DummyMapsManager",
      "controller_node:robot_limits.max_linear_vel:=1.0",
      "recovery_node:recovery_manager.freq:=100.0"};
    each.insert(each.end(), of_nodes.begin(), of_nodes.end());
    for (const auto & parameter : each) {
      all.push_back("-p");
      all.push_back(parameter);
    }
    return all;
  }

  // The recovery manager asks for `value` on `parameter` of `node` after 5 of its updates.
  static std::vector<std::string> asking(
    const std::string & node, const std::string & parameter, double value,
    std::vector<std::string> more = {})
  {
    more.push_back("recovery_node:recovery_manager.reconfigure_after:=5");
    more.push_back("recovery_node:recovery_manager.reconfigure_node:=" + node);
    more.push_back("recovery_node:recovery_manager.reconfigure_parameter:=" + parameter);
    more.push_back(
      "recovery_node:recovery_manager.reconfigure_value:=" +
      easynav::testing::parameter_text(value));
    return arguments(more);
  }

  static double speed_of(SystemNode & system)
  {
    return system.controller_node().get_robot_limits().max_linear_vel;
  }

  // The parameters changed and not restored, as the navigation state says them.
  static std::vector<std::string> told_changed(SystemNode & system)
  {
    auto seen = system.nav_state().view("test");
    return st::value_of<std::vector<std::string>>(seen, SystemNode::kReconfiguredKey);
  }

  easynav::testing::Domain domain_;
};

}  // namespace

TEST_F(SystemReconfigureTest, NothingIsChangedUnlessARecoverySystemAsks)
{
  SystemNode system(arguments());
  easynav::testing::LogCapture log;
  const auto result = system.run(40);
  EXPECT_TRUE(result.ok) << result.reason;
  EXPECT_EQ(result.supervise.steps, 40u);
  EXPECT_DOUBLE_EQ(speed_of(system), 1.0);
  EXPECT_TRUE(system.get_reconfigured_parameters().empty());
  EXPECT_FALSE(system.is_reconfigure_pending());
  EXPECT_EQ(log.count({"Reconfiguring EasyNav"}, "WARN"), 0u);
  auto seen = system.nav_state().view("test");
  EXPECT_FALSE(seen.has(SystemNode::kReconfiguredKey)) << "nothing to say until one is applied";
}

TEST_F(SystemReconfigureTest, AParameterAskedForIsSetAndEasyNavRunsOnWithIt)
{
  SystemNode system(asking("controller_node", kSpeed, 0.1));
  easynav::testing::LogCapture log;
  const auto result = system.run(80);
  EXPECT_TRUE(result.ok) << result.reason;
  EXPECT_DOUBLE_EQ(speed_of(system), 0.1) << "the controller was configured again with it";
  EXPECT_EQ(system.get_reconfigured_parameters(), std::vector<std::string>{kSpeedKey});
  EXPECT_EQ(told_changed(system), std::vector<std::string>{kSpeedKey}) << "in the NavState too";
  EXPECT_EQ(
    log.count({"Reconfiguring EasyNav: the dummy recovery manager was told to"}, "WARN"), 1u)
    << "once: the new recovery manager sees it is already changed";
  EXPECT_FALSE(system.is_reconfigure_pending());
  // The same activities and chains ran before and after it, up to the cycles they were given
  // (a cycle of the supervision while EasyNav was being configured again runs no step).
  EXPECT_EQ(result.supervise.stop, crom::Stop::MaxCycles);
  EXPECT_GE(result.supervise.steps, 75u);
  EXPECT_LE(result.supervise.steps, 80u);
  // The recovery system was made again: its count started afresh.
  const auto manager = std::dynamic_pointer_cast<easynav::DummyRecoveryManager>(
    system.recovery_node().get_recovery_manager());
  EXPECT_EQ(manager, nullptr) << "EasyNav was shut down at the end of the run";
}

TEST_F(SystemReconfigureTest, TheLoopsOfTheRunGoOnWithTheNewRates)
{
  // The controller goes from 20 to 100 cycles per second, in the loop it was in.
  SystemNode system(
    asking("controller_node", "dummy.rt_freq", 100.0, {"controller_node:dummy.rt_freq:=20.0"}));
  const auto result = system.run(200);
  ASSERT_TRUE(result.ok) << result.reason;
  const auto & rt = result.rt;
  EXPECT_GT(rt.whole.steps, 180u) << "one run, from start to end";
  // Two seconds: at 20 Hz it would have been 40, and the change comes in the first moments.
  EXPECT_GT(rt.stages.at(3).steps, 120u);
  EXPECT_EQ(
    system.get_reconfigured_parameters(),
    std::vector<std::string>{"controller_node/dummy.rt_freq"});
}

TEST_F(SystemReconfigureTest, WhatALoopKeepsWhileItRunsIsRefusedAndEasyNavGoesOnAsItWas)
{
  for (const std::string name : {"rt_freq", "freq", "slow_freq",
      "safety.rt_monitor.max_period_factor"})
  {
    SystemNode system(asking("system_node", name, 150.0));
    easynav::testing::LogCapture log;
    const auto result = system.run(80);
    EXPECT_TRUE(result.ok) << name << ": " << result.reason;
    EXPECT_GE(
      log.count({"Reconfiguration rejected", name + " cannot change while EasyNav runs"}, "ERROR"),
      1u) << name;
    EXPECT_EQ(log.count({"Reconfiguring EasyNav"}, "WARN"), 0u) << name << ": undisturbed";
    EXPECT_TRUE(system.get_reconfigured_parameters().empty()) << name;
    EXPECT_EQ(result.supervise.steps, 80u) << name;
  }
}

TEST_F(SystemReconfigureTest, WhatALoopKeepsWhileItRunsIsRefusedFromOutsideTooUntilItIsPutBack)
{
  SystemNode system(arguments());
  easynav::testing::LogCapture log;
  st::Running run(system);
  ASSERT_TRUE(run.wait_for(crom::State::Active));
  ASSERT_TRUE(run.set_parameter("/system_node", {"rt_freq", 150.0})) << run.why();
  ASSERT_TRUE(run.ask(crom::Transition::Deactivate)) << run.why();
  ASSERT_TRUE(run.ask(crom::Transition::Cleanup)) << run.why();
  EXPECT_FALSE(run.ask(crom::Transition::Configure));
  EXPECT_EQ(system.state(), crom::State::Unconfigured);
  EXPECT_GE(
    log.count({"Invalid parameter: rt_freq cannot change while EasyNav runs"}, "ERROR"), 1u);

  ASSERT_TRUE(run.set_parameter("/system_node", {"rt_freq", 100.0})) << run.why();
  EXPECT_TRUE(run.ask(crom::Transition::Configure)) << run.why();
  EXPECT_TRUE(run.ask(crom::Transition::Activate)) << run.why();
  const auto result = run.end();
  EXPECT_TRUE(result.ok) << result.reason;
}

TEST_F(SystemReconfigureTest, AShutdownAskedFromOutsideDuringReconfigurationsIsNeverLost)
{
  // The recovery manager reconfigures EasyNav and restores it, over and over.
  for (int round = 0; round < 6; ++round) {
    SystemNode system(
      asking(
        "controller_node", kSpeed, 0.1, {"recovery_node:recovery_manager.restore_after:=1",
          "recovery_node:recovery_manager.reconfigure_after:=1"}));
    st::Running run(system);
    ASSERT_TRUE(run.wait_for(crom::State::Active));
    std::this_thread::sleep_for(std::chrono::milliseconds(60 + 7 * round));
    crom::Component plc("plc", "/", Parameters().arguments());
    auto manager = plc.manager();
    // Asked once.
    const auto asked = manager.transition("/system_node", crom::Transition::Shutdown)
      .wait(std::chrono::seconds(10));
    EXPECT_TRUE(asked.done) << round << ": " << asked.why;
    const auto result = run.join();
    EXPECT_EQ(system.state(), crom::State::Finalized) << round;
    EXPECT_TRUE(result.ok) << round << ": " << result.reason;
  }
}

TEST_F(SystemReconfigureTest, WhatWasChangedIsRestoredWhenAsked)
{
  SystemNode system(
    asking(
      "controller_node", kSpeed, 0.1, {"recovery_node:recovery_manager.restore_after:=5"}));
  easynav::testing::LogCapture log;
  const auto result = system.run(150);
  EXPECT_TRUE(result.ok) << result.reason;
  // Changed, restored, and then changed again by the third recovery manager, and so on:
  // whatever the last one was, the two are consistent.
  const auto changed = system.get_reconfigured_parameters();
  EXPECT_EQ(told_changed(system), changed);
  if (changed.empty()) {
    EXPECT_DOUBLE_EQ(speed_of(system), 1.0) << "restored: the value it had before";
  } else {
    EXPECT_EQ(changed, std::vector<std::string>{kSpeedKey});
    EXPECT_DOUBLE_EQ(speed_of(system), 0.1);
  }
  EXPECT_GE(log.count({"Reconfiguring EasyNav"}, "WARN"), 2u) << "changed, and restored";
}

TEST_F(SystemReconfigureTest, OnlyTheValueBeforeTheFirstChangeIsTheOriginal)
{
  SystemNode system(arguments());
  ASSERT_TRUE(easynav::make_transition(system, crom::Transition::Configure));
  ASSERT_TRUE(easynav::make_transition(system, crom::Transition::Activate));
  // Asked as a recovery system would; applied by a run, which ends once it is.
  const auto apply = [&](double value) {
      ASSERT_TRUE(
        system.request_reconfigure({{"controller_node", {kSpeed, value}}}, "slower"));
      EXPECT_TRUE(system.is_reconfigure_pending());
      const auto result = system.run(10);
      EXPECT_TRUE(result.ok) << result.reason;
    };
  apply(0.5);
  // A run shuts EasyNav down when it ends: what was changed is remembered across it.
  EXPECT_EQ(system.get_reconfigured_parameters(), std::vector<std::string>{kSpeedKey});
}

TEST_F(SystemReconfigureTest, ANewerRequestReplacesAPendingOne)
{
  SystemNode system(arguments());
  ASSERT_TRUE(system.request_reconfigure({{"controller_node", {kSpeed, 0.7}}}, "first"));
  ASSERT_TRUE(system.request_reconfigure({{"controller_node", {kSpeed, 0.2}}}, "second"));
  easynav::testing::LogCapture log;
  const auto result = system.run(20);
  EXPECT_TRUE(result.ok) << result.reason;
  EXPECT_DOUBLE_EQ(speed_of(system), 0.2);
  EXPECT_EQ(log.count({"Reconfiguring EasyNav: second"}, "WARN"), 1u);
  EXPECT_EQ(log.count({"Reconfiguring EasyNav: first"}, "WARN"), 0u);
}

TEST_F(SystemReconfigureTest, ParametersOfSeveralNodesAreChangedTogether)
{
  SystemNode system(arguments());
  ASSERT_TRUE(
    system.request_reconfigure(
      {{"controller_node", {kSpeed, 0.3}}, {"controller_node", {"cmd_timeout", 2.0}},
        {"system_node", {"nav_state_freq", 0.0}}}, "several"));
  const auto result = system.run(20);
  EXPECT_TRUE(result.ok) << result.reason;
  EXPECT_DOUBLE_EQ(speed_of(system), 0.3);
  EXPECT_DOUBLE_EQ(system.controller_node().param("cmd_timeout", 0.5).get(), 2.0);
  EXPECT_DOUBLE_EQ(system.param("nav_state_freq", 5.0).get(), 0.0);
  const std::vector<std::string> all {"controller_node/cmd_timeout", kSpeedKey,
    "system_node/nav_state_freq"};
  EXPECT_EQ(system.get_reconfigured_parameters(), all);
  EXPECT_EQ(told_changed(system), all);
}

TEST_F(SystemReconfigureTest, ARequestForANodeThatIsNotOfEasyNavChangesNothing)
{
  SystemNode system(arguments());
  easynav::testing::LogCapture log;
  EXPECT_FALSE(
    system.request_reconfigure(
      {{"controller_node", {kSpeed, 0.3}}, {"no_such_node", {"x", 1.0}}}, "a typo"))
    << "refused at once";
  EXPECT_FALSE(system.is_reconfigure_pending());
  const auto result = system.run(20);
  EXPECT_TRUE(result.ok) << result.reason;
  EXPECT_EQ(result.supervise.steps, 20u) << "EasyNav was never taken down";
  EXPECT_DOUBLE_EQ(speed_of(system), 1.0) << "all or nothing";
  EXPECT_TRUE(system.get_reconfigured_parameters().empty());
  EXPECT_TRUE(told_changed(system).empty());
  EXPECT_EQ(
    log.count({"Reconfiguration rejected (a typo)", "no node [no_such_node]"}, "ERROR"), 1u);
  EXPECT_EQ(log.count({"Reconfiguring EasyNav"}, "WARN"), 0u);
}

TEST_F(SystemReconfigureTest, UnknownNodeOrParameterIsRejected)
{
  const std::vector<std::vector<ParameterChange>> requests {
    {{"no_such_node", {kSpeed, 0.1}}},
    {{"controller_node", {"no_such_parameter", 0.1}}},
    {{"controller_node", {kSpeed, 0.1}}, {"controller_node", {"no_such_parameter", 0.1}}}};
  for (const auto & changes : requests) {
    SystemNode system(arguments());
    ASSERT_TRUE(easynav::make_transition(system, crom::Transition::Configure));
    ASSERT_TRUE(easynav::make_transition(system, crom::Transition::Activate));
    EXPECT_FALSE(system.request_reconfigure(changes, "wrong"));
    EXPECT_FALSE(system.is_reconfigure_pending());
    EXPECT_EQ(system.state(), State::Active);
    const auto names = system.controller_node().param_names();
    EXPECT_EQ(std::count(names.begin(), names.end(), "no_such_parameter"), 0);
    EXPECT_DOUBLE_EQ(speed_of(system), 1.0) << "nothing applied";
    EXPECT_TRUE(system.get_reconfigured_parameters().empty());
  }
}

TEST_F(SystemReconfigureTest, AnUnknownParameterAskedBeforeItsNodeIsConfiguredIsRejectedToo)
{
  // Nobody knows yet which parameters its plugins have: it is found when it is applied.
  SystemNode system(arguments());
  ASSERT_TRUE(
    system.request_reconfigure(
      {{"controller_node", {kSpeed, 0.1}}, {"controller_node", {"dummy.no_such", 0.1}}}, "a typo"));
  easynav::testing::LogCapture log;
  const auto result = system.run(20);
  EXPECT_TRUE(result.ok) << result.reason;
  EXPECT_EQ(
    log.count(
      {"Reconfiguration rejected (a typo)", "no parameter [dummy.no_such] in [controller_node]"},
      "ERROR"), 1u);
  EXPECT_EQ(log.count({"Reconfiguring EasyNav"}, "WARN"), 0u) << "never taken down";
  const auto names = system.controller_node().param_names();
  EXPECT_EQ(std::count(names.begin(), names.end(), "dummy.no_such"), 0);
  EXPECT_DOUBLE_EQ(speed_of(system), 1.0) << "all or nothing";
  EXPECT_TRUE(system.get_reconfigured_parameters().empty());
}

TEST_F(SystemReconfigureTest, WaitsUntilActive)
{
  SystemNode system(arguments());
  easynav::testing::LogCapture log;
  st::Running run(system);
  ASSERT_TRUE(run.wait_for(State::Active));
  ASSERT_TRUE(run.ask(crom::Transition::Deactivate)) << run.why();
  ASSERT_TRUE(system.request_reconfigure({{"controller_node", {kSpeed, 0.1}}}, "slow down"));

  // Whoever took EasyNav down keeps it down, whatever is pending.
  std::this_thread::sleep_for(200ms);
  EXPECT_EQ(system.state(), State::Inactive);
  ASSERT_TRUE(run.ask(crom::Transition::Cleanup)) << run.why();
  std::this_thread::sleep_for(100ms);
  EXPECT_EQ(system.state(), State::Unconfigured);
  ASSERT_TRUE(run.ask(crom::Transition::Configure)) << run.why();
  std::this_thread::sleep_for(100ms);
  EXPECT_EQ(system.state(), State::Inactive);
  EXPECT_DOUBLE_EQ(speed_of(system), 1.0);
  EXPECT_TRUE(system.is_reconfigure_pending());
  EXPECT_EQ(log.count({"Reconfiguring EasyNav"}, "WARN"), 0u);

  ASSERT_TRUE(run.ask(crom::Transition::Activate)) << run.why();
  EXPECT_TRUE(st::until([&] {
      return log.count({"Reconfiguring EasyNav: slow down"}, "WARN") == 1;
    }));
  EXPECT_TRUE(st::until([&] {return told_changed(system) == std::vector<std::string>{kSpeedKey};}));
  ASSERT_TRUE(run.wait_for(State::Active));
  EXPECT_DOUBLE_EQ(speed_of(system), 0.1);

  // Applied once: activated again, there is nothing pending.
  ASSERT_TRUE(run.ask(crom::Transition::Deactivate)) << run.why();
  ASSERT_TRUE(run.ask(crom::Transition::Activate)) << run.why();
  std::this_thread::sleep_for(100ms);
  EXPECT_EQ(log.count({"Reconfiguring EasyNav"}, "WARN"), 1u);
  const auto result = run.end();
  EXPECT_TRUE(result.ok) << result.reason;
}

TEST_F(SystemReconfigureTest, ARequestWaitingForAnEasyNavThatIsShutDownIsNotApplied)
{
  SystemNode system(arguments());
  easynav::testing::LogCapture log;
  st::Running run(system);
  ASSERT_TRUE(run.wait_for(State::Active));
  ASSERT_TRUE(run.ask(crom::Transition::Deactivate)) << run.why();
  ASSERT_TRUE(system.request_reconfigure({{"controller_node", {kSpeed, 0.1}}}, "slow down"));
  const auto result = run.end();
  EXPECT_TRUE(result.ok) << result.reason;
  EXPECT_EQ(system.state(), State::Finalized);
  EXPECT_EQ(log.count({"Reconfiguring EasyNav"}, "WARN"), 0u);
  EXPECT_FALSE(system.is_reconfigure_pending()) << "not left for a later run";
}

TEST_F(SystemReconfigureTest, AValueOfAnotherTypeIsRefusedAndThePreviousOnesStay)
{
  SystemNode system(arguments());
  ASSERT_TRUE(
    system.request_reconfigure(
      {{"controller_node", {"cmd_timeout", 2.0}}, {"controller_node", {kSpeed, "fast"}}},
      "a wrong type"));
  easynav::testing::LogCapture log;
  const auto result = system.run(20);
  EXPECT_TRUE(result.ok) << result.reason;
  EXPECT_DOUBLE_EQ(speed_of(system), 1.0);
  EXPECT_DOUBLE_EQ(system.controller_node().param("cmd_timeout", 0.5).get(), 0.5)
    << "the one that could be set is put back";
  EXPECT_TRUE(system.get_reconfigured_parameters().empty());
  EXPECT_TRUE(told_changed(system).empty());
  EXPECT_EQ(log.count({"Unable to set [controller_node/robot_limits.max_linear_vel]"}, "ERROR"),
    1u);
  EXPECT_EQ(log.count({"Reconfiguration failed, restoring the previous values"}, "ERROR"), 1u);
}

TEST_F(SystemReconfigureTest, AValueEasyNavCannotBeConfiguredWithIsUndone)
{
  // A speed limit that makes no sense: the controller refuses to configure with it.
  SystemNode system(arguments());
  ASSERT_TRUE(system.request_reconfigure({{"controller_node", {kSpeed, -1.0}}}, "nonsense"));
  easynav::testing::LogCapture log;
  const auto result = system.run(30);
  EXPECT_TRUE(result.ok) << result.reason;
  EXPECT_DOUBLE_EQ(speed_of(system), 1.0) << "running again with what it had";
  EXPECT_TRUE(system.get_reconfigured_parameters().empty());
  EXPECT_EQ(log.count({"Reconfiguration failed, restoring the previous values"}, "ERROR"), 1u);
  EXPECT_GT(result.supervise.steps, 0u) << "and it ran on after that";
}

TEST_F(SystemReconfigureTest, ARateThatDoesNotFitItsLoopIsUndoneToo)
{
  SystemNode system(arguments());
  ASSERT_TRUE(
    system.request_reconfigure({{"planner_node", {"dummy.freq", 5000.0}}}, "too fast"));
  easynav::testing::LogCapture log;
  const auto result = system.run(30);
  EXPECT_TRUE(result.ok) << result.reason;
  EXPECT_DOUBLE_EQ(system.planner_node().get_frequency(), 10.0);
  EXPECT_TRUE(system.get_reconfigured_parameters().empty());
  EXPECT_EQ(log.count({"planner_node runs its plugin at freq = 5000.0 Hz"}, "ERROR"), 1u);
  EXPECT_EQ(log.count({"Reconfiguration failed, restoring the previous values"}, "ERROR"), 1u);
}

TEST_F(SystemReconfigureTest, TheRatesOfTheStagesAreThoseOfTheNewConfiguration)
{
  SystemNode system(arguments({"planner_node:dummy.freq:=10.0"}));
  ASSERT_TRUE(system.request_reconfigure({{"planner_node", {"dummy.freq", 100.0}}}, "faster"));
  // 100 cycles, a second: nearly all of it with the planner at 100 Hz, not at 10.
  const auto result = system.run(100);
  EXPECT_TRUE(result.ok) << result.reason;
  EXPECT_DOUBLE_EQ(system.planner_node().get_frequency(), 100.0);
  // Localizer, maps, the watch of the goals, planner, recovery, the state as text.
  ASSERT_EQ(result.slow.stages.size(), 6u);
  EXPECT_GT(result.slow.stages[3].steps, 40u) << "at 10 Hz it would be about ten";
}

TEST_F(SystemReconfigureTest, RestoringWithNothingChangedDoesNothing)
{
  SystemNode system(arguments());
  ASSERT_TRUE(system.request_restore_parameters("nothing to restore"));
  easynav::testing::LogCapture log;
  const auto result = system.run(20);
  EXPECT_TRUE(result.ok) << result.reason;
  EXPECT_EQ(log.count({"Reconfiguring EasyNav"}, "WARN"), 0u);
  EXPECT_DOUBLE_EQ(speed_of(system), 1.0);
}

TEST_F(SystemReconfigureTest, ARequestWithNoChangesDoesNothing)
{
  SystemNode system(arguments());
  ASSERT_TRUE(system.request_reconfigure({}, "nothing"));
  easynav::testing::LogCapture log;
  const auto result = system.run(20);
  EXPECT_TRUE(result.ok) << result.reason;
  EXPECT_EQ(log.count({"Reconfiguring EasyNav"}, "WARN"), 0u);
}

TEST_F(SystemReconfigureTest, NothingIsReconfiguredOnceAShutdownWasRequested)
{
  SystemNode system(asking("controller_node", kSpeed, 0.1));
  system.request_shutdown("the test says so");
  easynav::testing::LogCapture log;
  const auto result = system.run(50);
  EXPECT_FALSE(result.ok);
  EXPECT_EQ(result.reason, "the test says so");
  EXPECT_EQ(log.count({"Reconfiguring EasyNav"}, "WARN"), 0u);
  EXPECT_FALSE(system.is_reconfigure_pending()) << "not left for a later run";
}

TEST_F(SystemReconfigureTest, TheMissionGoesOnAcrossAReconfiguration)
{
  // Late enough for the goal to be taken first: after 40 updates of the recovery manager.
  auto args = asking("controller_node", kSpeed, 0.1);
  for (auto & argument : args) {
    if (argument == "recovery_node:recovery_manager.reconfigure_after:=5") {
      argument = "recovery_node:recovery_manager.reconfigure_after:=40";
    }
  }
  SystemNode system(args);
  crom::Component outside("outside", "/", Parameters().arguments());
  auto goal = outside.connect_out<crom::geometry_msgs::msg::PoseStamped>("/goal_pose");
  auto seen = system.nav_state().view("test");
  using Nav = easynav::GoalManager::State;
  bool was_active = false;
  std::thread client([&] {
      const auto deadline = std::chrono::steady_clock::now() + 10s;
      while (system.state() != State::Active && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(2ms);
      }
      goal.set(st::goal_at(5.0));
      was_active = st::until(
        [&] {return st::value_of<Nav>(seen, "navigation_state", Nav::IDLE) == Nav::ACTIVE;});
    });
  easynav::testing::LogCapture log;
  const auto result = system.run(150);
  client.join();
  EXPECT_TRUE(result.ok) << result.reason;
  ASSERT_TRUE(was_active) << "the goal started a mission before the reconfiguration";
  EXPECT_EQ(log.count({"Reconfiguring EasyNav"}, "WARN"), 1u);
  EXPECT_DOUBLE_EQ(speed_of(system), 0.1);
  // The mission was not lost: it is in the navigation state, which outlived it all.
  EXPECT_EQ(st::value_of<Nav>(seen, "navigation_state", Nav::IDLE), Nav::ACTIVE);
  const auto & goals = seen.get<crom::nav_msgs::msg::Goals>("goals");
  ASSERT_EQ(goals.goals.size(), 1u);
  EXPECT_DOUBLE_EQ(goals.goals[0].pose.position.x, 5.0);
  EXPECT_FALSE(seen.get<bool>("navigation_paused"));
}

TEST_F(SystemReconfigureTest, TheWholeLifeCycleIsWalkedFromOutsideWhileTheLoopsRun)
{
  // What an operator does with `crom lifecycle set` and `crom param set`: EasyNav goes from
  // active down to unconfigured and up again with another configuration, its loops alive.
  SystemNode system(arguments());
  crom::Component outside("operator", "/", Parameters().arguments());
  auto manager = outside.manager();
  SystemNode::Result result;
  std::thread running([&] {result = system.run();});
  const auto ask = [&](crom::Transition transition) {
      return manager.transition("/system_node", transition).wait(10s);
    };
  const auto wait_for = [&](State wanted) {
      const auto deadline = std::chrono::steady_clock::now() + 10s;
      while (system.state() != wanted && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(2ms);
      }
      return system.state() == wanted;
    };
  ASSERT_TRUE(wait_for(State::Active));
  EXPECT_DOUBLE_EQ(speed_of(system), 1.0);

  // Its cycles take requests a moment after it says it is active.
  auto outcome = ask(crom::Transition::Deactivate);
  for (int i = 0; i < 100 && !outcome.done; ++i) {
    std::this_thread::sleep_for(10ms);
    outcome = ask(crom::Transition::Deactivate);
  }
  EXPECT_TRUE(outcome.done) << outcome.why;
  EXPECT_EQ(system.state(), State::Inactive);
  outcome = ask(crom::Transition::Cleanup);
  EXPECT_TRUE(outcome.done) << outcome.why;
  EXPECT_EQ(system.state(), State::Unconfigured);

  // Another configuration, given while it is unconfigured.
  outcome = manager.set_parameters("/controller_node", {crom::ParamSetting(kSpeed, 0.4)}).wait(10s);
  EXPECT_TRUE(outcome.done) << outcome.why;
  outcome = ask(crom::Transition::Configure);
  EXPECT_TRUE(outcome.done) << outcome.why;
  EXPECT_EQ(system.state(), State::Inactive);
  EXPECT_DOUBLE_EQ(speed_of(system), 0.4);
  outcome = ask(crom::Transition::Activate);
  EXPECT_TRUE(outcome.done) << outcome.why;
  EXPECT_EQ(system.state(), State::Active);

  // It works again, and ends in order when asked to.
  std::this_thread::sleep_for(200ms);
  outcome = ask(crom::Transition::Shutdown);
  EXPECT_TRUE(outcome.done) << outcome.why;
  running.join();
  EXPECT_TRUE(result.ok) << result.reason;
  EXPECT_GT(result.rt.whole.steps, 0u);
}

// With the plugins of the tests: the recovery manager asks what the test tells it to in the
// navigation state, and the controller says there the limits it was configured with.
class SystemReconfigureSequenceTest : public st::SystemTest
{
protected:
  SystemReconfigureSequenceTest()
  : system_(st::arguments(
        {"controller_node:robot_limits.max_linear_vel:=1.0",
          "recovery_node:recovery_manager.freq:=100.0"}, st::Plugins::TEST)),
    mine_(system_.nav_state().view("test")), seen_(system_.nav_state().view("reader"))
  {
  }

  // The top speed the controller plugin now working was configured with.
  double speed() {return st::value_of<double>(seen_, "test.controller.max_linear_vel", -1.0);}

  bool wait_for_speed(double wanted) {return st::until([&] {return speed() == wanted;});}

  std::vector<std::string> changed()
  {
    return st::value_of<std::vector<std::string>>(seen_, SystemNode::kReconfiguredKey);
  }

  SystemNode system_;
  easynav::NavState mine_;
  easynav::NavState seen_;
};

TEST_F(SystemReconfigureSequenceTest, RestoreBringsBackTheOriginalValues)
{
  st::Running run(system_);
  ASSERT_TRUE(wait_for_speed(1.0));
  EXPECT_TRUE(changed().empty());

  mine_.set("test.speed", 0.2);
  ASSERT_TRUE(wait_for_speed(0.2));
  EXPECT_EQ(changed(), std::vector<std::string>{kSpeedKey});
  mine_.set("test.speed", 0.1);
  ASSERT_TRUE(wait_for_speed(0.1));
  EXPECT_EQ(changed(), std::vector<std::string>{kSpeedKey}) << "the same parameter, once";

  mine_.set("test.restore", 1);
  ASSERT_TRUE(wait_for_speed(1.0)) << "the value before the first change";
  EXPECT_TRUE(st::until([&] {return changed().empty();}));

  // Nothing to restore: EasyNav is not taken down again.
  ASSERT_TRUE(st::until([&] {return st::value_of<int>(seen_, "test.recovery.instance") == 4;}));
  const int instance = 4;
  mine_.set("test.restore", 2);
  ASSERT_TRUE(st::until([&] {
      return st::value_of<int>(seen_, "test.recovery.restore_asked") == 2;
    }));
  const int updates = st::value_of<int>(seen_, "test.recovery.updates");
  ASSERT_TRUE(
    st::until([&] {return st::value_of<int>(seen_, "test.recovery.updates") > updates + 20;}));
  EXPECT_EQ(st::value_of<int>(seen_, "test.recovery.instance"), instance);
  EXPECT_DOUBLE_EQ(speed(), 1.0);

  const auto result = run.end();
  EXPECT_TRUE(result.ok) << result.reason;
  EXPECT_FALSE(system_.is_shutdown_requested());
}

TEST_F(SystemReconfigureSequenceTest, TheRecoverySystemIsReloaded)
{
  st::Running run(system_);
  ASSERT_TRUE(wait_for_speed(1.0));
  ASSERT_TRUE(st::until([&] {return st::value_of<int>(seen_, "test.recovery.instance") == 1;}));
  for (int change = 1; change <= 3; ++change) {
    mine_.set("test.speed", 1.0 - 0.1 * change);
    ASSERT_TRUE(wait_for_speed(1.0 - 0.1 * change)) << change;
    // Another recovery manager, and another plugin of every kind: their counts start again.
    ASSERT_TRUE(
      st::until([&] {return st::value_of<int>(seen_, "test.recovery.instance") == change + 1;}))
      << change;
  }
  const auto result = run.end();
  EXPECT_TRUE(result.ok) << result.reason;
}

TEST_F(SystemReconfigureSequenceTest, WhatTheNodesLeftIsStillThereForTheNewPlugins)
{
  st::Running run(system_);
  ASSERT_TRUE(wait_for_speed(1.0));
  st::Navigator navigator;
  mine_.set("test.robot_pose", st::robot_at(2.0, 1.0));
  ASSERT_TRUE(navigator.navigate_to(5.0));
  ASSERT_TRUE(
    st::until([&] {return st::value_of<int>(seen_, "test.recovery.path_poses") == 2;}));
  ASSERT_TRUE(
    st::until(
      [&] {return st::value_of<st::Odometry>(seen_, "robot_pose").pose.pose.position.x == 2.0;}));

  // The localizer made for the new configuration leaves nothing: what it finds is the pose
  // the one before left, and so do the planner and the controller.
  ASSERT_TRUE(run.ask(crom::Transition::Deactivate)) << run.why();
  ASSERT_TRUE(run.ask(crom::Transition::Cleanup)) << run.why();
  const std::uint64_t poses = seen_.changes("robot_pose");
  ASSERT_TRUE(run.set_parameter("/localizer_node", {"dummy.write", false})) << run.why();
  ASSERT_TRUE(run.ask(crom::Transition::Configure)) << run.why();
  ASSERT_TRUE(run.ask(crom::Transition::Activate)) << run.why();
  ASSERT_TRUE(
    st::until([&] {return st::value_of<int>(seen_, "test.recovery.instance") == 2;}));
  ASSERT_TRUE(st::until([&] {return st::value_of<int>(seen_, "test.planner.updates") >= 3;}));
  const auto pose = st::value_of<st::Odometry>(seen_, "robot_pose");
  EXPECT_DOUBLE_EQ(pose.pose.pose.position.x, 2.0);
  EXPECT_DOUBLE_EQ(pose.pose.pose.position.y, 1.0);
  EXPECT_EQ(seen_.changes("robot_pose"), poses) << "nobody writes it now";
  const auto path = st::value_of<crom::nav_msgs::msg::Path>(seen_, "path");
  ASSERT_EQ(path.poses.size(), 2u) << "planned by the new planner, from the pose that was left";
  EXPECT_DOUBLE_EQ(path.poses[0].pose.position.x, 2.0);
  EXPECT_DOUBLE_EQ(path.poses[1].pose.position.x, 5.0);
  EXPECT_EQ(navigator.state(), st::Client::State::ACCEPTED_AND_NAVIGATING);
  const auto result = run.end();
  EXPECT_TRUE(result.ok) << result.reason;
}
