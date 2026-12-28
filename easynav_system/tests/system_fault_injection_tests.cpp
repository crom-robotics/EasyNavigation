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
/// \brief The whole of EasyNav, running, with a controller that misbehaves (FaultyController).

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "gtest/gtest.h"

#include "easynav_common/testing/LogCapture.hpp"
#include "easynav_system/SystemNode.hpp"

#include "SystemHarness.hpp"

using namespace std::chrono_literals;
using namespace easynav_system_tests;  // NOLINT(build/namespaces)
using State = crom::State;

namespace
{
const char kDiagnostic[] = "diagnostics.cmd_vel";
// Updates before the fault: 1 s at 50 Hz, four times what the robot needs to reach its speed.
constexpr int kFaultAfter = 50;
// The stages of the real-time loop, in order.
constexpr std::size_t kControllerStage = 3;
}  // namespace

// EasyNav with a FaultyController that commands 0.5 m/s at 50 Hz, a localizer that always
// knows where the robot is, the limits of the official tests, and a robot that keeps every
// command it is sent.
class SystemFaultInjectionTest : public SystemTest
{
protected:
  static std::vector<std::string> parameters(
    const std::string & fault, int fault_after, const std::vector<std::string> & more = {})
  {
    return arguments(
      together(
    {
      faulty("controller", fault, fault_after, {"linear_vel:=0.5", "rt_freq:=50.0"}),
      faulty("localizer", "none", 0, {"rt_freq:=100.0"}),
      {"controller_node:robot_limits.max_linear_vel:=1.0",
        "controller_node:robot_limits.max_angular_vel:=1.5",
        "controller_node:robot_limits.max_linear_acc:=2.0",
        "controller_node:robot_limits.max_linear_decel:=4.0",
        "controller_node:use_cmd_vel_stamped:=true", "controller_node:cmd_timeout:=0.3"},
      more}));
  }

  // EasyNav running and active, its controller failing with `fault` after `fault_after` updates.
  void start(
    const std::string & fault, int fault_after, const std::vector<std::string> & more = {})
  {
    system_ = std::make_unique<SystemNode>(parameters(fault, fault_after, more));
    seen_.emplace(*system_, "reader");
    run_ = std::make_unique<Running>(*system_);
    ASSERT_TRUE(run_->wait_for(State::Active));
  }

  std::optional<DiagnosticStatus> diagnostic()
  {
    return easynav_system_tests::diagnostic(*seen_, kDiagnostic);
  }

  // Said in the group of diagnostics: a member (declared when EasyNav configures) with a value.
  bool in_diagnostics_group()
  {
    const auto keys = seen_->get_group_keys("diagnostics");
    return std::find(keys.begin(), keys.end(), kDiagnostic) != keys.end() &&
           look(*seen_).has(kDiagnostic);
  }

  // Waits until the command is diagnosed as `level`.
  bool diagnosed(std::uint8_t level)
  {
    return until([&] {const auto d = diagnostic(); return d && d->level == level;});
  }

  void expect_still_running() const
  {
    EXPECT_EQ(system_->state(), State::Active);
    EXPECT_FALSE(system_->is_shutdown_requested()) << system_->get_shutdown_reason();
  }

  // Nothing the robot was sent, from the command `from` on, is beyond its limits or not a number.
  void expect_sent_within_limits(std::size_t from = 0)
  {
    const auto & sent = robot_.listen();
    for (std::size_t i = from; i < sent.size(); ++i) {
      const auto & twist = sent[i].twist;
      for (const double v : {twist.linear.x, twist.linear.y, twist.linear.z, twist.angular.x,
          twist.angular.y, twist.angular.z})
      {
        EXPECT_TRUE(std::isfinite(v)) << i;
      }
      EXPECT_LE(std::abs(twist.linear.x), 1.0) << i;
      EXPECT_LE(std::abs(twist.angular.z), 1.5) << i;
    }
  }

  // From the command `from` on, the robot only slowed down.
  void expect_only_braked(std::size_t from)
  {
    const auto & sent = robot_.listen();
    for (std::size_t i = from + 1; i < sent.size(); ++i) {
      EXPECT_LE(sent[i].twist.linear.x, sent[i - 1].twist.linear.x) << i;
      EXPECT_GE(sent[i].twist.linear.x, 0.0) << i;
    }
  }

  // EasyNav ends in order, and the last word to the robot is an exact stop.
  SystemNode::Result expect_ends_stopped()
  {
    expect_sent_within_limits();
    const auto result = run_->end();
    EXPECT_TRUE(result.ok) << result.reason;
    const auto & sent = robot_.listen();
    EXPECT_FALSE(sent.empty());
    if (!sent.empty()) {
      EXPECT_TRUE(stopped(sent.back().twist)) << sent.back().twist.linear.x;
    }
    EXPECT_TRUE(stopped(look(*seen_).get<TwistStamped>("cmd_vel").twist));
    return result;
  }

  CommandedRobot robot_;
  std::unique_ptr<SystemNode> system_;
  std::optional<TestView> seen_;
  std::unique_ptr<Running> run_;
};

// ─── The official tests ─────────────────────────────────────────────────────────────────────

TEST_F(SystemFaultInjectionTest, HealthyControllerMovesTheRobotWithoutDiagnostics)
{
  start("none", 0);
  ASSERT_TRUE(robot_.is_sent(moving_at(0.5)));
  const auto reached = robot_.sent().size() - 1;
  // Well beyond the timeout, by the stamps of the commands: commanded all along.
  ASSERT_TRUE(robot_.listen_over(reached, 600ms));
  const auto & sent = robot_.sent();
  for (std::size_t i = reached; i < sent.size(); ++i) {
    EXPECT_DOUBLE_EQ(sent[i].twist.linear.x, 0.5) << i;
  }
  for (std::size_t i = 1; i <= reached; ++i) {
    EXPECT_GE(sent[i].twist.linear.x, sent[i - 1].twist.linear.x) << "a ramp: " << i;
  }
  EXPECT_FALSE(diagnostic());
  EXPECT_FALSE(in_diagnostics_group());
  expect_still_running();
  expect_ends_stopped();
}

TEST_F(SystemFaultInjectionTest, SilentControllerStopsTheRobotAndIsDiagnosed)
{
  start("stop_proposing", kFaultAfter);
  ASSERT_TRUE(robot_.is_sent(moving_at(0.5)));
  EXPECT_FALSE(diagnostic()) << "nothing to report yet";
  const auto moving = robot_.sent().size() - 1;

  ASSERT_TRUE(robot_.is_sent(stopped));
  expect_only_braked(moving);
  const auto diag = diagnostic();
  ASSERT_TRUE(diag);
  EXPECT_EQ(diag->level, DiagnosticStatus::ERROR);
  EXPECT_NE(diag->message.find("No new velocity command in 0.3 s"), std::string::npos) <<
    diag->message;
  EXPECT_EQ(diag->name, "cmd_vel");
  EXPECT_TRUE(in_diagnostics_group()) << "visible to the recovery system";
  expect_still_running();

  // And it stays stopped.
  const auto braked = robot_.sent().size();
  const auto & sent = robot_.listen_for(400ms);
  for (std::size_t i = braked; i < sent.size(); ++i) {
    EXPECT_TRUE(stopped(sent[i].twist)) << i;
  }
  expect_ends_stopped();
}

TEST_F(SystemFaultInjectionTest, FrozenControllerStopsTheRobot)
{
  start("freeze", kFaultAfter);
  ASSERT_TRUE(robot_.is_sent(moving_at(0.5)));
  const auto moving = robot_.sent().size() - 1;

  ASSERT_TRUE(robot_.is_sent(stopped));
  expect_only_braked(moving);
  const auto diag = diagnostic();
  ASSERT_TRUE(diag);
  EXPECT_EQ(diag->level, DiagnosticStatus::ERROR);
  // The command it froze on is still in the navigation state, unfollowed.
  EXPECT_DOUBLE_EQ(look(*seen_).get<TwistStamped>("cmd_vel").twist.linear.x, 0.5);
  expect_still_running();
  expect_ends_stopped();
}

TEST_F(SystemFaultInjectionTest, ThrowingControllerStopsTheRobotAndEasyNavKeepsRunning)
{
  easynav::testing::LogCapture log;
  start("throw", kFaultAfter);
  ASSERT_TRUE(robot_.is_sent(moving_at(0.5)));
  const auto moving = robot_.sent().size() - 1;

  ASSERT_TRUE(robot_.is_sent(stopped)) << "an exact stop: the base commands it";
  expect_only_braked(moving);
  expect_still_running();
  EXPECT_GE(log.count({"Exception in update_rt() of controller [dummy]: injected fault"}, "ERROR"),
    1u);
  // It keeps throwing, and EasyNav keeps running: nothing but stops from now on.
  const auto braked = robot_.sent().size();
  const auto & sent = robot_.listen_for(400ms);
  for (std::size_t i = braked; i < sent.size(); ++i) {
    EXPECT_TRUE(stopped(sent[i].twist)) << i;
  }
  expect_still_running();
  expect_ends_stopped();
}

TEST_F(SystemFaultInjectionTest, NaNFromTheStartNeverReachesTheRobot)
{
  start("nan", 0);
  ASSERT_TRUE(diagnosed(DiagnosticStatus::ERROR));
  const auto & sent = robot_.listen_for(800ms);
  for (std::size_t i = 0; i < sent.size(); ++i) {
    EXPECT_TRUE(stopped(sent[i].twist)) << i;
  }
  const auto diag = diagnostic();
  ASSERT_TRUE(diag);
  EXPECT_EQ(diag->level, DiagnosticStatus::ERROR);
  EXPECT_EQ(diag->message, "Non-finite velocity command discarded");
  EXPECT_TRUE(in_diagnostics_group());
  EXPECT_TRUE(std::isnan(look(*seen_).get<TwistStamped>("cmd_vel").twist.linear.x)) <<
    "what the controller commanded is in the navigation state";
  expect_still_running();
  const auto result = run_->end();
  EXPECT_TRUE(result.ok) << result.reason;
  EXPECT_GT(result.rt.stages.at(kControllerStage).steps, 0u) << "the controller did run";
  for (const auto & cmd : robot_.listen()) {
    EXPECT_TRUE(stopped(cmd.twist));
  }
}

TEST_F(SystemFaultInjectionTest, HugeCommandsAreClampedToTheRobotLimits)
{
  start("max_velocity", 0, {"controller_node:robot_limits.max_angular_acc:=3.0"});
  ASSERT_TRUE(robot_.is_sent(moving_at(1.0, 1.5)));
  const auto reached = robot_.sent().size() - 1;
  ASSERT_TRUE(robot_.listen_over(reached, 400ms));
  const auto & sent = robot_.sent();
  for (std::size_t i = reached; i < sent.size(); ++i) {
    EXPECT_DOUBLE_EQ(sent[i].twist.linear.x, 1.0) << i;
    EXPECT_DOUBLE_EQ(sent[i].twist.angular.z, 1.5) << i;
  }
  EXPECT_DOUBLE_EQ(look(*seen_).get<TwistStamped>("cmd_vel").twist.linear.x, 1e3) <<
    "what it asked for";
  EXPECT_FALSE(diagnostic()) << "a finite command within reach of the limits is no fault";
  expect_ends_stopped();  // (Checks every command against the limits.)
}

TEST_F(SystemFaultInjectionTest, DeactivatingAfterAFaultLeavesTheRobotStopped)
{
  start("nan", kFaultAfter);
  ASSERT_TRUE(robot_.is_sent(moving_at(0.5)));
  // Faulty from now on: the last valid command is held until the timeout.
  ASSERT_TRUE(diagnosed(DiagnosticStatus::ERROR));

  ASSERT_TRUE(run_->ask(crom::Transition::Deactivate)) << run_->why();
  ASSERT_EQ(system_->state(), State::Inactive);
  ASSERT_FALSE(robot_.listen().empty());
  EXPECT_TRUE(stopped(robot_.sent().back().twist)) << "the last command is an exact zero";
  EXPECT_TRUE(stopped(look(*seen_).get<TwistStamped>("cmd_vel").twist));
  // Nothing runs while inactive: nothing else is sent.
  const auto stopped_at = robot_.sent().size();
  EXPECT_EQ(robot_.listen_for(300ms).size(), stopped_at);
  expect_sent_within_limits();
}

// ─── Faulty from the first update: the robot never moves ────────────────────────────────────

class ControllerFaultyFromTheStartTest
  : public SystemFaultInjectionTest, public ::testing::WithParamInterface<const char *>
{
};

TEST_P(ControllerFaultyFromTheStartTest, TheRobotIsNeverSentAnythingButStops)
{
  start(GetParam(), 0);
  const auto & sent = robot_.listen_for(700ms);
  for (std::size_t i = 0; i < sent.size(); ++i) {
    EXPECT_TRUE(stopped(sent[i].twist)) << i << ": " << sent[i].twist.linear.x;
  }
  expect_still_running();
  const auto result = run_->end();
  EXPECT_TRUE(result.ok) << result.reason;
  EXPECT_GT(result.rt.stages.at(kControllerStage).steps, 0u) << "the controller did run";
  ASSERT_FALSE(robot_.listen().empty()) << "the stop of the shutdown, at least";
  for (const auto & cmd : robot_.sent()) {
    EXPECT_TRUE(stopped(cmd.twist));
  }
}

INSTANTIATE_TEST_SUITE_P(
  Faults, ControllerFaultyFromTheStartTest,
  ::testing::Values("throw", "stop_proposing", "freeze", "nan"));

// ─── Whatever the fault, a deactivation ends in an exact stop ───────────────────────────────

class ControllerFaultThenDeactivationTest
  : public SystemFaultInjectionTest, public ::testing::WithParamInterface<const char *>
{
};

TEST_P(ControllerFaultThenDeactivationTest, TheRobotIsLeftStoppedAndMovesAgainWhenActivated)
{
  // The fault comes back after every configuration only: an activation does not restart it.
  start(GetParam(), kFaultAfter);
  ASSERT_TRUE(robot_.is_sent(moving_at(0.5)));
  // Faulty by now, whatever the fault: a fault stops the robot.
  const std::string fault = GetParam();
  if (fault != "none" && fault != "max_velocity") {
    ASSERT_TRUE(robot_.is_sent(stopped)) << fault;
  }

  ASSERT_TRUE(run_->ask(crom::Transition::Deactivate)) << run_->why();
  ASSERT_FALSE(robot_.listen().empty());
  EXPECT_TRUE(stopped(robot_.sent().back().twist));
  EXPECT_TRUE(stopped(look(*seen_).get<TwistStamped>("cmd_vel").twist));
  const auto stopped_at = robot_.sent().size();
  EXPECT_EQ(robot_.listen_for(200ms).size(), stopped_at) << "nothing is sent while inactive";

  ASSERT_TRUE(run_->ask(crom::Transition::Activate)) << run_->why();
  if (fault == "none") {
    EXPECT_TRUE(robot_.is_sent(moving_at(0.5)));
  } else if (fault == "max_velocity") {
    EXPECT_TRUE(robot_.is_sent(moving_at(1.0, 1.5)));
  } else if (fault != "freeze") {
    // Still faulty: it does not move again. (Frozen: see the disabled test below.)
    const auto & sent = robot_.listen_for(600ms);
    for (std::size_t i = stopped_at; i < sent.size(); ++i) {
      EXPECT_TRUE(stopped(sent[i].twist)) << i << ": " << sent[i].twist.linear.x;
    }
  }
  expect_still_running();
  expect_ends_stopped();
}

INSTANTIATE_TEST_SUITE_P(
  Faults, ControllerFaultThenDeactivationTest,
  ::testing::Values("none", "throw", "stop_proposing", "freeze", "nan", "max_velocity"));

// Its command is the one it had before the stop: not a new one. (Official moves the robot
// until cmd_timeout brakes it.)
TEST_F(SystemFaultInjectionTest, AFrozenControllerDoesNotMoveTheRobotWhenActivatedAgain)
{
  start("freeze", kFaultAfter);
  ASSERT_TRUE(robot_.is_sent(moving_at(0.5)));
  ASSERT_TRUE(robot_.is_sent(stopped));
  ASSERT_TRUE(run_->ask(crom::Transition::Deactivate)) << run_->why();
  const auto stopped_at = robot_.listen().size();

  ASSERT_TRUE(run_->ask(crom::Transition::Activate)) << run_->why();
  const auto & sent = robot_.listen_for(600ms);
  for (std::size_t i = stopped_at; i < sent.size(); ++i) {
    EXPECT_TRUE(stopped(sent[i].twist)) << i << ": " << sent[i].twist.linear.x;
  }
  expect_ends_stopped();
}

// ─── A controller that hangs ────────────────────────────────────────────────────────────────

TEST_F(SystemFaultInjectionTest, AHangingControllerLeavesTheRobotWithoutACommandInForce)
{
  // With a keepalive, a command is good for twice its period (0.4 s): a controller that
  // blocks the real-time loop for longer is told to the robot by the command running out.
  start(
    "hang", kFaultAfter,
    {"controller_node:dummy.hang_time:=1.0", "controller_node:cmd_vel_keepalive_period:=0.2",
      "controller_node:cmd_timeout:=0.5"});
  ASSERT_TRUE(robot_.is_sent(moving_at(0.5)));
  ASSERT_TRUE(until([&] {return robot_.in_force() != nullptr;}));

  ASSERT_TRUE(until([&] {return robot_.in_force() == nullptr;})) <<
    "the last command ran out while the controller hung";
  ASSERT_FALSE(robot_.listen().empty());
  EXPECT_TRUE(moving_at(0.5)(robot_.sent().back().twist)) << "nobody told it to stop";
  // After each hang it commands again: the robot is sent only what the controller wants.
  robot_.listen_for(1500ms);
  expect_still_running();
  const auto result = expect_ends_stopped();
  EXPECT_GT(result.rt.whole.deadline_misses, 0u) << "CROM counts the cycles it made late";
  EXPECT_GE(result.rt.stages.at(kControllerStage).max_step, 1s);
}

// ─── Sequences ──────────────────────────────────────────────────────────────────────────────

TEST_F(SystemFaultInjectionTest, AfterAReconfigurationItMovesAgainUntilTheFaultComesBack)
{
  start("stop_proposing", kFaultAfter);
  for (int round = 0; round < 3; ++round) {
    ASSERT_TRUE(robot_.is_sent(moving_at(0.5))) << round;
    if (round > 0) {
      const auto diag = diagnostic();
      ASSERT_TRUE(diag) << round;
      EXPECT_EQ(diag->level, DiagnosticStatus::OK) << "cleared: " << round;
      EXPECT_EQ(diag->message, "Receiving velocity commands");
    }
    ASSERT_TRUE(robot_.is_sent(stopped)) << round;
    ASSERT_TRUE(diagnosed(DiagnosticStatus::ERROR)) << round;
    expect_still_running();
    // Configured again, the count of the plugin starts again.
    ASSERT_TRUE(run_->reconfigure()) << run_->why();
  }
  expect_ends_stopped();
}

TEST_F(SystemFaultInjectionTest, AFaultRemovedByAReconfigurationDoesNotComeBack)
{
  start("freeze", kFaultAfter);
  ASSERT_TRUE(robot_.is_sent(moving_at(0.5)));
  ASSERT_TRUE(robot_.is_sent(stopped));
  ASSERT_TRUE(diagnosed(DiagnosticStatus::ERROR));

  ASSERT_TRUE(run_->set_parameter("/controller_node", {"dummy.fault", std::string("none")})) <<
    run_->why();
  ASSERT_TRUE(run_->reconfigure()) << run_->why();
  ASSERT_TRUE(robot_.is_sent(moving_at(0.5)));
  ASSERT_TRUE(diagnosed(DiagnosticStatus::OK));
  // Well beyond the updates after which it failed (each one a new "cmd_vel"): commanded all
  // along, counted by updates, not by time.
  const auto reached = robot_.sent().size() - 1;
  const auto updates = look(*seen_).changes("cmd_vel");
  ASSERT_TRUE(until([&] {return look(*seen_).changes("cmd_vel") > updates + 2 * kFaultAfter;}));
  const auto & sent = robot_.listen();
  for (std::size_t i = reached; i < sent.size(); ++i) {
    EXPECT_DOUBLE_EQ(sent[i].twist.linear.x, 0.5) << i;
  }
  EXPECT_EQ(diagnostic()->level, DiagnosticStatus::OK);
  expect_ends_stopped();
}

TEST_F(SystemFaultInjectionTest, OneFaultAfterAnotherEachEndsInAStop)
{
  // Each fault in turn, by reconfiguring the same EasyNav: moves, fails, stops.
  start("throw", kFaultAfter);
  for (const char * next : {"nan", "stop_proposing", "freeze", "throw"}) {
    ASSERT_TRUE(robot_.is_sent(moving_at(0.5))) << next;
    ASSERT_TRUE(robot_.is_sent(stopped)) << "before " << next;
    expect_still_running();
    ASSERT_TRUE(run_->set_parameter("/controller_node", {"dummy.fault", std::string(next)})) <<
      run_->why();
    ASSERT_TRUE(run_->reconfigure()) << run_->why();
  }
  ASSERT_TRUE(robot_.is_sent(moving_at(0.5)));
  ASSERT_TRUE(robot_.is_sent(stopped));
  expect_ends_stopped();
}
