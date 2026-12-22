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

#include <chrono>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "gtest/gtest.h"

#include "crom/easynav_interfaces/msg/navigation_state.hpp"
#include "crom/geometry_msgs/msg/pose_stamped.hpp"

#include "easynav_common/RobotGeometry.hpp"
#include "easynav_common/TFInfo.hpp"
#include "easynav_common/testing/Domain.hpp"
#include "easynav_common/testing/LogCapture.hpp"
#include "easynav_recovery/DummyRecoveryManager.hpp"
#include "easynav_system/SystemNode.hpp"

using easynav::ParameterChange;
using easynav::SystemNode;
using easynav::testing::Parameters;
using State = crom::State;
using namespace std::chrono_literals;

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

  // EasyNav with the dummy plugin of every kind, the three loops at 100 per second, and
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

  easynav::testing::Domain domain_;
};

}  // namespace

TEST_F(SystemReconfigureTest, NothingIsChangedUnlessARecoverySystemAsks)
{
  SystemNode system(arguments());
  easynav::testing::LogCapture log;
  const auto result = system.run(40);
  EXPECT_TRUE(result.ok) << result.reason;
  EXPECT_EQ(result.nort.whole.steps, 40u);
  EXPECT_DOUBLE_EQ(speed_of(system), 1.0);
  EXPECT_TRUE(system.get_reconfigured_parameters().empty());
  EXPECT_FALSE(system.is_reconfigure_pending());
  EXPECT_EQ(log.count({"Reconfiguring EasyNav"}, "WARN"), 0u);
}

TEST_F(SystemReconfigureTest, AParameterAskedForIsSetAndEasyNavRunsOnWithIt)
{
  SystemNode system(asking("controller_node", kSpeed, 0.1));
  easynav::testing::LogCapture log;
  const auto result = system.run(80);
  EXPECT_TRUE(result.ok) << result.reason;
  EXPECT_DOUBLE_EQ(speed_of(system), 0.1) << "the controller was configured again with it";
  EXPECT_EQ(system.get_reconfigured_parameters(), std::vector<std::string>{kSpeedKey});
  EXPECT_EQ(
    log.count({"Reconfiguring EasyNav: the dummy recovery manager was told to"}, "WARN"), 1u)
    << "once: the new recovery manager sees it is already changed";
  EXPECT_FALSE(system.is_reconfigure_pending());
  // It ran on after it, up to the cycles it was given in all.
  EXPECT_GT(result.nort.whole.steps, 0u);
  EXPECT_LT(result.nort.whole.steps, 80u) << "the cycles before the change count too";
  // The recovery system was made again: its count started afresh.
  const auto manager = std::dynamic_pointer_cast<easynav::DummyRecoveryManager>(
    system.recovery_node().get_recovery_manager());
  EXPECT_EQ(manager, nullptr) << "EasyNav was shut down at the end of the run";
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
        {"system_node", {"stringview_freq", 0.0}}}, "several"));
  const auto result = system.run(20);
  EXPECT_TRUE(result.ok) << result.reason;
  EXPECT_DOUBLE_EQ(speed_of(system), 0.3);
  EXPECT_DOUBLE_EQ(system.controller_node().param("cmd_timeout", 0.5).get(), 2.0);
  EXPECT_DOUBLE_EQ(system.param("stringview_freq", 5.0).get(), 0.0);
  EXPECT_EQ(
    system.get_reconfigured_parameters(),
    (std::vector<std::string>{"controller_node/cmd_timeout", kSpeedKey,
      "system_node/stringview_freq"}));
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
  EXPECT_EQ(result.nort.whole.steps, 20u) << "EasyNav was never taken down";
  EXPECT_DOUBLE_EQ(speed_of(system), 1.0) << "all or nothing";
  EXPECT_TRUE(system.get_reconfigured_parameters().empty());
  EXPECT_EQ(
    log.count({"Reconfiguration rejected (a typo)", "no node [no_such_node]"}, "ERROR"), 1u);
  EXPECT_EQ(log.count({"Reconfiguring EasyNav"}, "WARN"), 0u);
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
  EXPECT_GT(result.nort.whole.steps, 0u) << "and it ran on after that";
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
  // At the rate of its loop the planner listens to nothing: no stage watches the goals.
  ASSERT_EQ(result.slow.stages.size(), 5u);
  EXPECT_GT(result.slow.stages[2].steps, 40u) << "at 10 Hz it would be about ten";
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
  auto state =
    outside.connect_in<crom::easynav_interfaces::msg::NavigationState>("/navigation_state");
  using Nav = crom::easynav_interfaces::msg::NavigationState;
  bool was_active = false;
  std::thread client([&] {
      const auto deadline = std::chrono::steady_clock::now() + 10s;
      while (system.state() != State::Active && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(2ms);
      }
      crom::geometry_msgs::msg::PoseStamped pose;
      pose.header.frame_id = "map";
      pose.pose.position.x = 5.0;
      pose.pose.orientation.w = 1.0;
      goal.set(pose);
      while (std::chrono::steady_clock::now() < deadline) {
        if (const auto * now = state.get(); now && now->state == Nav::ACTIVE) {
          was_active = true;
          break;
        }
        std::this_thread::sleep_for(2ms);
      }
    });
  easynav::testing::LogCapture log;
  const auto result = system.run(150);
  client.join();
  EXPECT_TRUE(result.ok) << result.reason;
  ASSERT_TRUE(was_active) << "the goal started a mission before the reconfiguration";
  EXPECT_EQ(log.count({"Reconfiguring EasyNav"}, "WARN"), 1u);
  EXPECT_DOUBLE_EQ(speed_of(system), 0.1);
  ASSERT_NE(state.get(), nullptr);
  EXPECT_EQ(state.get()->state, Nav::ACTIVE) << "the mission was not lost";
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
