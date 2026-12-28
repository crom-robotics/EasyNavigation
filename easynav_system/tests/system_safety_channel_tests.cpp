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
/// \brief The safety channel in EasyNav as a whole: what the robot is sent during a protective
/// stop, within a safely limited speed and with the channel lost, in and out of safety mode.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "gtest/gtest.h"

#include "crom/diagnostic_msgs/msg/diagnostic_array.hpp"

#include "easynav_common/testing/LogCapture.hpp"
#include "easynav_core/SafetyChannel.hpp"
#include "easynav_system/SystemNode.hpp"

#include "SystemHarness.hpp"

using namespace std::chrono_literals;
using namespace easynav_system_tests;  // NOLINT(build/namespaces)
using State = crom::State;
using Strings = std::vector<std::string>;
using crom::diagnostic_msgs::msg::DiagnosticArray;

namespace
{
constexpr double kAcc = 10.0;
constexpr double kDecel = 5.0;

double seconds_between(const TwistStamped & a, const TwistStamped & b)
{
  return (easynav::to_time(b.header.stamp) - easynav::to_time(a.header.stamp)).seconds();
}
}  // namespace

class SystemSafetyChannelTest : public SystemTest
{
protected:
  // A controller that commands 0.5 m/s and quick ramps.
  static Strings moving(const Strings & more = {})
  {
    return together(
      {faulty("controller", "none", 0, {"linear_vel:=0.5", "rt_freq:=100.0"}),
        faulty("localizer", "none", 0, {"rt_freq:=100.0"}),
        {"controller_node:robot_limits.max_linear_acc:=" + std::to_string(kAcc),
          "controller_node:robot_limits.max_linear_decel:=" + std::to_string(kDecel),
          "controller_node:use_cmd_vel_stamped:=true"}, more});
  }

  void start(const Strings & of_nodes)
  {
    system_ = std::make_unique<SystemNode>(arguments(of_nodes));
    seen_.emplace(*system_, "reader");
    run_ = std::make_unique<Running>(*system_);
    ASSERT_TRUE(run_->wait_for(State::Active));
  }

  void start_with_safety_status(const Strings & more = {})
  {
    start(moving(together({{"system_node:safety.status.timeout:=0.3"}, more})));
  }

  easynav::SafetyChannelState channel_state()
  {
    return value_of<easynav::SafetyChannelState>(*seen_, easynav::kSafetyStatusKey);
  }

  std::optional<DiagnosticStatus> safety_diagnostic()
  {
    return diagnostic(*seen_, "diagnostics.safety_status");
  }

  // Waits until the safety channel is reported as `level`, with `text` in what is said.
  bool reported(std::uint8_t level, const std::string & text)
  {
    return until(
      [&] {
        const auto status = safety_diagnostic();
        return status && status->level == level &&
               status->message.find(text) != std::string::npos;
      });
  }

  // Waits until a whole real-time cycle that found what the channel says now has ended: two
  // more may have started, the one in progress and the one that says so.
  bool applied()
  {
    const auto written = [&] {return look(*seen_).changes(easynav::kSafetyStatusKey);};
    const auto before = written();
    return until([&] {return written() >= before + 3;});
  }

  // How many commands the robot was sent so far.
  std::size_t so_far() {return robot_.listen().size();}

  // From the command `from` on, the robot is sent nothing but exact stops for a while.
  void expect_held(std::size_t from, std::chrono::milliseconds duration = 200ms)
  {
    robot_.listen_for(duration);
    for (std::size_t i = from; i < robot_.sent().size(); ++i) {
      EXPECT_TRUE(stopped(robot_.sent()[i].twist)) << i << ": " << robot_.sent()[i].twist.linear.x;
    }
  }

  // The commands from `from` on, up to the first exact stop: none is a step of a ramp.
  void expect_stopped_at_once(std::size_t from, double speed)
  {
    const auto & sent = robot_.listen();
    std::size_t i = from;
    while (i < sent.size() && !stopped(sent[i].twist)) {
      EXPECT_DOUBLE_EQ(sent[i].twist.linear.x, speed) << "a ramp: " << i;
      ++i;
    }
    ASSERT_LT(i, sent.size()) << "never stopped";
    for (; i < sent.size(); ++i) {
      EXPECT_TRUE(stopped(sent[i].twist)) << i;
    }
  }

  // From `from` on, the speed changes within the acceleration limits.
  void expect_within_acceleration_limits(std::size_t from)
  {
    const auto & sent = robot_.listen();
    for (std::size_t i = std::max<std::size_t>(from, 1); i < sent.size(); ++i) {
      const double before = sent[i - 1].twist.linear.x;
      const double change = sent[i].twist.linear.x - before;
      const double dt = seconds_between(sent[i - 1], sent[i]);
      EXPECT_LE(change, kAcc * dt + 1e-6) << i;
      EXPECT_GE(change, -kDecel * dt - 1e-6) << i;
    }
  }

  void expect_still_running() const
  {
    EXPECT_EQ(system_->state(), State::Active);
    EXPECT_FALSE(system_->is_shutdown_requested()) << system_->get_shutdown_reason();
  }

  // EasyNav ends in order, and the last word to the robot is an exact stop.
  SystemNode::Result expect_ends_stopped()
  {
    (void)robot_.listen();  // Before EasyNav is gone, and its topic with it.
    const auto result = run_->end();
    EXPECT_TRUE(result.ok) << result.reason;
    EXPECT_FALSE(robot_.listen().empty());
    if (!robot_.sent().empty()) {EXPECT_TRUE(stopped(robot_.sent().back().twist));}
    return result;
  }

  CommandedRobot robot_;
  std::unique_ptr<SystemNode> system_;
  std::optional<TestView> seen_;
  std::unique_ptr<Running> run_;
};

// ─── The official tests ──────────────────────────────────────────────────────────────────────

TEST_F(SystemSafetyChannelTest, TheRobotOnlyMovesWithAValidSafetyStatus)
{
  SafetyChannel channel;
  start_with_safety_status();
  expect_held(0, 300ms);
  ASSERT_FALSE(robot_.sent().empty());
  EXPECT_TRUE(reported(DiagnosticStatus::ERROR, "No safety status received"));

  channel.say(channel_status(false));
  ASSERT_TRUE(robot_.is_sent(moving_at(0.5)));
  EXPECT_TRUE(reported(DiagnosticStatus::OK, "Safety channel: no stop"));
  ASSERT_FALSE(safety_diagnostic()->values.empty());
  EXPECT_EQ(safety_diagnostic()->values[0].value, "warehouse");
  expect_ends_stopped();
}

TEST_F(SystemSafetyChannelTest, AProtectiveStopStopsTheRobotAndItResumesFromZero)
{
  SafetyChannel channel(channel_status(false));
  start_with_safety_status();
  ASSERT_TRUE(robot_.is_sent(moving_at(0.5)));

  auto from = so_far();
  channel.say(channel_status(true));
  ASSERT_TRUE(robot_.is_sent(stopped));
  expect_stopped_at_once(from, 0.5);
  expect_held(so_far());
  EXPECT_TRUE(reported(DiagnosticStatus::WARN, "Protective stop by the safety channel"));
  EXPECT_TRUE(channel_state().protective_stop);
  EXPECT_FALSE(channel_state().status_lost);
  expect_still_running();

  from = so_far();
  channel.say(channel_status(false));
  ASSERT_TRUE(robot_.is_sent(moving_at(0.5)));
  ASSERT_GT(robot_.sent().size(), from);
  // A ramp from the last stop: each command within the acceleration limits of the one before,
  // for the time between their stamps. How many there are depends on the load (16.18).
  expect_within_acceleration_limits(from);
  EXPECT_TRUE(reported(DiagnosticStatus::OK, "Safety channel: no stop"));
  expect_ends_stopped();
}

TEST_F(SystemSafetyChannelTest, LosingTheSafetyStatusStopsTheRobot)
{
  SafetyChannel channel(channel_status(false));
  start_with_safety_status();
  ASSERT_TRUE(robot_.is_sent(moving_at(0.5)));

  const auto from = so_far();
  channel.silence();  // The safety channel goes silent.
  const auto silent_since = crom::now();
  ASSERT_TRUE(robot_.is_sent(stopped));
  expect_stopped_at_once(from, 0.5);
  const auto stop = std::find_if(
    robot_.sent().begin() + from, robot_.sent().end(),
    [](const TwistStamped & cmd) {return stopped(cmd.twist);});
  const double took = (easynav::to_time(stop->header.stamp) - silent_since).seconds();
  EXPECT_GT(took, 0.3 - 0.05) << "not before the timeout";
  EXPECT_LT(took, 0.3 + 0.5);
  EXPECT_TRUE(reported(DiagnosticStatus::ERROR, "No safety status for more than 0.3 s"));
  EXPECT_TRUE(channel_state().status_lost);
  expect_held(so_far());
  expect_still_running();
  expect_ends_stopped();
}

TEST_F(SystemSafetyChannelTest, AnInvalidSafetyStatusStopsTheRobot)
{
  SafetyChannel channel(channel_status(false, std::numeric_limits<double>::quiet_NaN()));
  start_with_safety_status();
  ASSERT_TRUE(reported(DiagnosticStatus::ERROR, "Invalid safety status"));
  expect_held(0);

  // And one that turns invalid while it moves.
  channel.say(channel_status(false));
  ASSERT_TRUE(robot_.is_sent(moving_at(0.5)));
  const auto from = so_far();
  channel.say(channel_status(false, -0.2));
  ASSERT_TRUE(robot_.is_sent(stopped));
  expect_stopped_at_once(from, 0.5);
  EXPECT_TRUE(reported(DiagnosticStatus::ERROR, "max_linear_vel = -0.2"));
  expect_still_running();
  expect_ends_stopped();
}

TEST_F(SystemSafetyChannelTest, ASpeedLimitSlowsTheRobotDownAndIsLifted)
{
  SafetyChannel channel(channel_status(false));
  start_with_safety_status();
  ASSERT_TRUE(robot_.is_sent(moving_at(0.5)));

  const auto from = so_far();
  channel.say(channel_status(false, 0.2));
  ASSERT_TRUE(robot_.is_sent(moving_at(0.2)));
  expect_within_acceleration_limits(from);  // It brakes to it, it does not drop.
  EXPECT_TRUE(reported(DiagnosticStatus::OK, "speed limited to 0.2"));
  EXPECT_DOUBLE_EQ(system_->controller_node().get_robot_limits().max_linear_vel, 0.2);
  const auto limited = so_far();
  robot_.listen_for(200ms);
  for (std::size_t i = limited; i < robot_.sent().size(); ++i) {
    EXPECT_LE(robot_.sent()[i].twist.linear.x, 0.2) << i;
  }

  channel.say(channel_status(false));
  ASSERT_TRUE(robot_.is_sent(moving_at(0.5)));
  EXPECT_DOUBLE_EQ(system_->controller_node().get_robot_limits().max_linear_vel, 0.5);
  expect_ends_stopped();
}

TEST_F(SystemSafetyChannelTest, WithTwoDevicesTheMostRestrictiveWins)
{
  const auto of = [](const std::string & name, bool stop) {
      auto status = channel_status(stop);
      status.header.frame_id = name;
      return status;
    };
  SafetyChannel plc(of("plc", false), {}, "plc");
  auto scanner = std::make_unique<SafetyChannel>(of("scanner", false), crom::Options(), "scanner");
  start_with_safety_status();
  ASSERT_TRUE(robot_.is_sent(moving_at(0.5)));

  // The stop of one, while the other goes on saying that there is none.
  scanner->say(of("scanner", true));
  ASSERT_TRUE(robot_.is_sent(stopped));
  expect_held(so_far(), 400ms);
  EXPECT_TRUE(reported(DiagnosticStatus::WARN, "Protective stop by the safety channel of scanner"));
  scanner->say(of("scanner", false));
  ASSERT_TRUE(robot_.is_sent(moving_at(0.5)));

  // One is gone: the other does not speak for it.
  scanner.reset();
  ASSERT_TRUE(robot_.is_sent(stopped));
  EXPECT_TRUE(reported(DiagnosticStatus::ERROR, "No safety status of scanner for more than 0.3 s"));
  expect_held(so_far(), 400ms);
  // Until it is back.
  scanner = std::make_unique<SafetyChannel>(of("scanner", false), crom::Options(), "scanner");
  ASSERT_TRUE(robot_.is_sent(moving_at(0.5)));
  expect_ends_stopped();
}

TEST_F(SystemSafetyChannelTest, WithoutSafetyStatusNothingChanges)
{
  SafetyChannel channel(channel_status(true));  // It stops the robot, and nobody listens.
  start(moving());
  EXPECT_FALSE(system_->get_safety().is_safety_status_enabled());
  ASSERT_TRUE(robot_.is_sent(moving_at(0.5)));
  EXPECT_FALSE(safety_diagnostic()) << "nothing to report";
  EXPECT_EQ(channel_state(), easynav::SafetyChannelState());
  expect_ends_stopped();
}

TEST_F(SystemSafetyChannelTest, InvalidSafetyStatusTimeoutsFailToConfigure)
{
  for (const std::string timeout : {"-0.1", ".nan", ".inf"}) {
    SystemNode system(arguments({"system_node:safety.status.timeout:=" + timeout}));
    EXPECT_FALSE(easynav::make_transition(system, crom::Transition::Configure)) << timeout;
    EXPECT_EQ(system.state(), State::Unconfigured);
    EXPECT_EQ(system.controller_node().state(), State::Unconfigured);
    EXPECT_FALSE(system.get_safety().is_safety_status_enabled()) << timeout;
  }
  SystemNode system(arguments({"system_node:safety.status.timeout:=0.5"}));
  EXPECT_TRUE(easynav::make_transition(system, crom::Transition::Configure));
  EXPECT_TRUE(system.get_safety().is_safety_status_enabled());
}

// ─── In and out of safety mode ───────────────────────────────────────────────────────────────

class SafetyChannelInAnyModeTest
  : public SystemSafetyChannelTest, public ::testing::WithParamInterface<bool>
{
protected:
  void start_in_this_mode()
  {
    if (GetParam()) {
      // (Nothing here is about late cycles: the load of the machine must not end the run.)
      start(moving(safe({"system_node:safety.rt_monitor.max_late_cycles:=64"})));
    } else {
      start_with_safety_status({"controller_node:cmd_vel_keepalive_period:=0.1"});
    }
  }

  static bool allowed() {return !GetParam() || real_time();}
};

TEST_P(SafetyChannelInAnyModeTest, StoppedAndReleasedDuringAMissionTheMissionGoesOn)
{
  if (!allowed()) {GTEST_SKIP() << "needs real-time scheduling, not allowed here";}
  SafetyChannel channel(channel_status(false));
  start_in_this_mode();
  Navigator navigator;
  ASSERT_TRUE(navigator.navigate_to(100.0));
  ASSERT_TRUE(robot_.is_sent(moving_at(0.5)));

  for (int round = 0; round < 4; ++round) {
    const auto from = so_far();
    channel.say(channel_status(true));
    ASSERT_TRUE(robot_.is_sent(stopped)) << round;
    expect_stopped_at_once(from, 0.5);
    expect_held(so_far(), 150ms);
    EXPECT_EQ(navigator.state(), Client::State::ACCEPTED_AND_NAVIGATING) << round;

    channel.say(channel_status(false));
    ASSERT_TRUE(robot_.is_sent(moving_at(0.5))) << round;
    EXPECT_EQ(navigator.state(), Client::State::ACCEPTED_AND_NAVIGATING) << round;
  }
  expect_still_running();
  expect_ends_stopped();
}

TEST_P(SafetyChannelInAnyModeTest, AChannelThatDiesInTheMiddleOfAMotionLeavesTheRobotStopped)
{
  if (!allowed()) {GTEST_SKIP() << "needs real-time scheduling, not allowed here";}
  auto channel = std::make_unique<SafetyChannel>(channel_status(false));
  start_in_this_mode();
  ASSERT_TRUE(robot_.is_sent(moving_at(0.5)));

  // Not only silent: its topic has no publisher any more.
  const auto from = so_far();
  channel.reset();
  ASSERT_TRUE(robot_.is_sent(stopped));
  expect_stopped_at_once(from, 0.5);
  expect_held(so_far(), 400ms);
  EXPECT_TRUE(reported(DiagnosticStatus::ERROR, "No safety status for more than"));
  expect_still_running();

  // Another one takes its place.
  channel = std::make_unique<SafetyChannel>(channel_status(false));
  ASSERT_TRUE(robot_.is_sent(moving_at(0.5)));
  expect_ends_stopped();
}

TEST_P(SafetyChannelInAnyModeTest, ALimitBelowTheCurrentSpeedAndThenAStop)
{
  if (!allowed()) {GTEST_SKIP() << "needs real-time scheduling, not allowed here";}
  SafetyChannel channel(channel_status(false));
  start_in_this_mode();
  ASSERT_TRUE(robot_.is_sent(moving_at(0.5)));
  auto from = so_far();
  channel.say(channel_status(false, 0.1));
  ASSERT_TRUE(robot_.is_sent(moving_at(0.1)));
  expect_within_acceleration_limits(from);

  auto stop_limited = channel_status(true, 0.1);
  from = so_far();
  channel.say(stop_limited);
  ASSERT_TRUE(robot_.is_sent(stopped));
  expect_stopped_at_once(from, 0.1);
  // Released, still limited; and a limit of zero, which is a stop with a ramp.
  channel.say(channel_status(false, 0.1));
  ASSERT_TRUE(robot_.is_sent(moving_at(0.1)));
  channel.say(channel_status(false, 0.0));
  ASSERT_TRUE(robot_.is_sent(stopped));
  channel.say(channel_status(false));
  ASSERT_TRUE(robot_.is_sent(moving_at(0.5)));
  expect_ends_stopped();
}

INSTANTIATE_TEST_SUITE_P(
  Modes, SafetyChannelInAnyModeTest, ::testing::Bool(),
  [](const ::testing::TestParamInfo<bool> & info) {
    return info.param ? "SafetyMode" : "NormalMode";
  });

// ─── Whatever comes, the safety stage runs ───────────────────────────────────────────────────

TEST_F(SystemSafetyChannelTest, AStatusThatExpiresNeverHoldsTheSafetyStage)
{
  // Its publisher says each status is good for 60 ms: CROM holds a stage whose declared input
  // expired. Here the robot has to be stopped then, long before the timeout.
  crom::Options options;
  options.valid_for = 60ms;
  SafetyChannel channel(channel_status(false), options);
  start_with_safety_status({"system_node:safety.status.timeout:=30.0"});
  ASSERT_TRUE(robot_.is_sent(moving_at(0.5)));
  const auto from = so_far();
  channel.silence();
  ASSERT_TRUE(robot_.is_sent(stopped, 5s));
  expect_stopped_at_once(from, 0.5);
  EXPECT_TRUE(channel_state().status_lost);
  expect_held(so_far(), 300ms);
  channel.say(channel_status(false));
  ASSERT_TRUE(robot_.is_sent(moving_at(0.5)));

  const auto result = expect_ends_stopped();
  ASSERT_FALSE(result.rt.stages.empty());
  // Held is a broken contract only; what the test looked at between steps is withheld.
  EXPECT_EQ(result.rt.stages[0].held, 0u) << "in every cycle";
  EXPECT_EQ(result.rt.whole.held, 0u);
}

TEST_F(SystemSafetyChannelTest, ABrokenMessageStopsTheRobotAndEasyNavGoesOn)
{
  auto channel = std::make_unique<SafetyChannel>(channel_status(false));
  start_with_safety_status();
  ASSERT_TRUE(robot_.is_sent(moving_at(0.5)));
  channel.reset();
  crom::Component broken("broken_channel", "/", Parameters().arguments());
  auto raw = broken.connect_out_generic("/easynav_safety_status", SafetyStatus::TYPE);
  const std::vector<std::uint8_t> cut {0, 1, 0, 0, 7};
  raw.set(cut.data(), cut.size());
  ASSERT_TRUE(reported(DiagnosticStatus::ERROR, "Invalid safety status (it cannot be read: "));
  ASSERT_TRUE(robot_.is_sent(stopped));
  expect_held(so_far());
  expect_still_running();

  channel = std::make_unique<SafetyChannel>(channel_status(false));
  ASSERT_TRUE(robot_.is_sent(moving_at(0.5)));
  expect_ends_stopped();
}

TEST_F(SystemSafetyChannelTest, AFlappingChannelEndsInWhatItSaysLast)
{
  SafetyChannel channel(channel_status(false));
  start_with_safety_status();
  ASSERT_TRUE(robot_.is_sent(moving_at(0.5)));
  // As fast as it can say it, for half a second.
  for (int i = 0; i < 50; ++i) {
    channel.say(i % 3 == 2 ? channel_status(false, 0.1) : channel_status(i % 3 == 0));
    robot_.listen_for(10ms);
  }
  channel.say(channel_status(true));
  ASSERT_TRUE(applied());
  EXPECT_TRUE(stopped(robot_.listen().back().twist));
  expect_held(so_far());
  EXPECT_TRUE(reported(DiagnosticStatus::WARN, "Protective stop"));
  expect_still_running();
  channel.say(channel_status(false));
  ASSERT_TRUE(robot_.is_sent(moving_at(0.5)));
  expect_ends_stopped();
}

TEST_F(SystemSafetyChannelTest, DeactivatedDuringAStopAndActivatedAgainItIsStillStopped)
{
  SafetyChannel channel(channel_status(true));
  start_with_safety_status();
  ASSERT_TRUE(reported(DiagnosticStatus::WARN, "Protective stop"));
  ASSERT_TRUE(run_->ask(crom::Transition::Deactivate)) << run_->why();
  ASSERT_TRUE(run_->ask(crom::Transition::Activate)) << run_->why();
  expect_held(0, 200ms);
  EXPECT_TRUE(channel_state().protective_stop);

  // Released while it is inactive: it moves once it is active.
  ASSERT_TRUE(run_->ask(crom::Transition::Deactivate)) << run_->why();
  channel.say(channel_status(false));
  expect_held(so_far(), 100ms);
  ASSERT_TRUE(run_->ask(crom::Transition::Activate)) << run_->why();
  ASSERT_TRUE(robot_.is_sent(moving_at(0.5)));

  // Stopped while it is inactive: it does not move at all when it is active.
  ASSERT_TRUE(run_->ask(crom::Transition::Deactivate)) << run_->why();
  channel.say(channel_status(true));
  std::this_thread::sleep_for(50ms);
  const auto from = so_far();
  ASSERT_TRUE(run_->ask(crom::Transition::Activate)) << run_->why();
  expect_held(from, 300ms);
  expect_ends_stopped();
}

TEST_F(SystemSafetyChannelTest, TurnedOffAndOnByAReconfigurationWhileItRuns)
{
  start_with_safety_status();  // No channel: stopped.
  ASSERT_TRUE(reported(DiagnosticStatus::ERROR, "No safety status received"));
  const auto timeout = [&](double value) {
      return run_->set_parameter(
        "/system_node", crom::ParamSetting("safety.status.timeout", value)) &&
             run_->reconfigure();
    };
  ASSERT_TRUE(timeout(0.0)) << run_->why();
  ASSERT_TRUE(robot_.is_sent(moving_at(0.5))) << "its restrictions are lifted";
  EXPECT_TRUE(reported(DiagnosticStatus::OK, "Safety channel: not used"));
  EXPECT_EQ(channel_state(), easynav::SafetyChannelState());

  ASSERT_TRUE(timeout(0.3)) << run_->why();
  const auto from = so_far();
  expect_held(from, 300ms);
  EXPECT_TRUE(reported(DiagnosticStatus::ERROR, "No safety status received"));
  SafetyChannel channel(channel_status(false, 0.2));
  ASSERT_TRUE(robot_.is_sent(moving_at(0.2)));

  // Off with a speed limit in force: lifted too.
  ASSERT_TRUE(timeout(0.0)) << run_->why();
  ASSERT_TRUE(robot_.is_sent(moving_at(0.5)));
  EXPECT_DOUBLE_EQ(system_->controller_node().get_robot_limits().max_linear_vel, 0.5);
  expect_ends_stopped();
}

TEST_F(SystemSafetyChannelTest, WhatItSaysIsOnTheDiagnosticsTopicAndInTheNavigationStateAsText)
{
  SafetyChannel channel(channel_status(true, 0.2));
  crom::Component monitor("monitor", "/", Parameters().arguments());
  auto diagnostics = monitor.connect_in<DiagnosticArray>("/diagnostics", events());
  std::optional<DiagnosticStatus> told;
  const auto told_level = [&](std::uint8_t level) {
      diagnostics.drain(
        [&](const DiagnosticArray & array, const crom::SampleInfo &) {
          for (const auto & status : array.status) {
            if (status.name == "safety_status") {told = status;}
          }
        });
      return told && told->level == level;
    };
  start_with_safety_status();
  ASSERT_TRUE(until([&] {return told_level(DiagnosticStatus::WARN);}));
  EXPECT_EQ(told->hardware_id, "system_node");
  const auto text = [&] {return look(*seen_).debug_string();};
  EXPECT_TRUE(
    until(
      [&] {
        return text().find(
          "safety_status = protective stop, speed limited to 0.2 m/s, 0.2 rad/s") !=
               std::string::npos;
      })) << text();
  channel.say(channel_status(false));
  ASSERT_TRUE(until([&] {return told_level(DiagnosticStatus::OK);}));
  EXPECT_NE(text().find("safety_status = no stop"), std::string::npos) << text();
  channel.silence();
  ASSERT_TRUE(until([&] {return told_level(DiagnosticStatus::ERROR);}));
  EXPECT_NE(text().find("safety_status = protective stop (status lost)"), std::string::npos);
  expect_ends_stopped();
}
