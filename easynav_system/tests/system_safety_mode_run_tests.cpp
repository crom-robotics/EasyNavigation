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
/// \brief EasyNav running in safety mode: in real time, and what its recovery system is told.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "gtest/gtest.h"

#include "crom/diagnostic_msgs/msg/diagnostic_array.hpp"
#include "crom/diagnostic_msgs/msg/diagnostic_status.hpp"
#include "crom/easynav_interfaces/msg/heartbeat.hpp"

#include "easynav_common/testing/LogCapture.hpp"
#include "easynav_core/VelocityCommand.hpp"
#include "easynav_system/SystemNode.hpp"

#include "SystemHarness.hpp"

using namespace std::chrono_literals;
using namespace easynav_system_tests;  // NOLINT(build/namespaces)
using State = crom::State;
using crom::diagnostic_msgs::msg::DiagnosticArray;
using crom::diagnostic_msgs::msg::DiagnosticStatus;
using crom::easynav_interfaces::msg::Heartbeat;
using Strings = std::vector<std::string>;

namespace
{

std::string hash_of(SystemNode & system) {return system.get_safety().get_configuration_hash();}

// The robot as EasyNav has it: the linear speeds it is sent on "cmd_vel", oldest first.
struct Robot
{
  const std::vector<double> & listen()
  {
    in.drain(
      [this](const Twist & twist, const crom::SampleInfo &) {speeds.push_back(twist.linear.x);});
    return speeds;
  }

  // Waits until the last thing it was sent is `speed`.
  [[nodiscard]] bool is_sent(double speed)
  {
    return until([&] {return !listen().empty() && std::abs(speeds.back() - speed) < 1e-9;});
  }

  // What it is sent during `time` from now.
  std::vector<double> sent_during(std::chrono::milliseconds time)
  {
    listen();
    speeds.clear();
    (void)until([&] {listen(); return false;}, time);
    return speeds;
  }

  crom::Component node {"robot", "/", Parameters().arguments()};
  crom::In<Twist> in {node.connect_in<Twist>("/cmd_vel", events())};
  std::vector<double> speeds;
};

// Who watches the heartbeat of EasyNav (the safety PLC): every heartbeat, in order.
struct Plc
{
  // Looks: whether there is a heartbeat that is still good.
  bool alive()
  {
    in.drain([this](const Heartbeat & beat, const crom::SampleInfo &) {beats.push_back(beat);});
    return watchdog.get() != nullptr;
  }

  // Looks every two milliseconds for `time`: how many times it found no good heartbeat.
  int missed_during(std::chrono::milliseconds time)
  {
    int missed = 0;
    (void)until([&] {missed += alive() ? 0 : 1; return false;}, time);
    return missed;
  }

  crom::Component node {"plc", "/", Parameters().arguments()};
  crom::In<Heartbeat> in {node.connect_in<Heartbeat>("/easynav_heartbeat")};
  // Another look at the same topic, that only asks whether its last heartbeat is good.
  crom::Component watcher {"watchdog", "/", Parameters().arguments()};
  crom::In<Heartbeat> watchdog {watcher.connect_in<Heartbeat>("/easynav_heartbeat")};
  std::vector<Heartbeat> beats;
};

// A status of the diagnostics in the navigation state ("diagnostics.<name>"), once said.
std::optional<DiagnosticStatus> safety_diagnostic(NavState & seen, const std::string & name)
{
  if (!look(seen).has("diagnostics." + name)) {return std::nullopt;}
  return seen.get<DiagnosticStatus>("diagnostics." + name);
}

// Whether the status `name` of the navigation state is of `level`.
bool is_level(NavState & seen, const std::string & name, std::uint8_t level)
{
  const auto status = safety_diagnostic(seen, name);
  return status && status->level == level;
}

// The loops at 20 Hz in real time: late above 100 ms, so that the load of the machine never
// makes a cycle late. What CROM counts is told twenty times per second.
Strings slow_rt(Strings extra = {})
{
  Strings args {
    "system_node:rt_freq:=20.0", "system_node:safety.rt_monitor.report_freq:=20.0",
    "controller_node:dummy.rt_freq:=20.0", "localizer_node:dummy.rt_freq:=20.0",
    "controller_node:dummy.linear:=0.3"};
  args.insert(args.end(), extra.begin(), extra.end());
  return args;
}

// The controller is a FaultyController that commands 0.5 m/s and, after `fault_after`
// updates, blocks for `hang_time` seconds in every one.
Strings hanging_controller(double hang_time, int fault_after, Strings extra = {})
{
  Strings args {
    "controller_node:dummy.plugin:=easynav_controller/FaultyController",
    "controller_node:dummy.fault:=hang",
    "controller_node:dummy.fault_after:=" + std::to_string(fault_after),
    "controller_node:dummy.hang_time:=" + std::to_string(hang_time)};
  args.insert(args.end(), extra.begin(), extra.end());
  return args;
}

}  // namespace

class SystemSafetyModeRunTest : public SystemTest
{
};

TEST_F(SystemSafetyModeRunTest, SafetyModeRunsInRealTime)
{
  if (!real_time()) {
    GTEST_SKIP() << "the safety mode needs real-time scheduling, not allowed here";
  }
  SystemNode system(arguments(safe()));
  system.set_system_check(fits());
  const auto result = system.run(20);
  EXPECT_TRUE(result.ok) << result.reason;
  EXPECT_EQ(result.nort.whole.steps, 20u);
  EXPECT_TRUE(result.rt.whole.realtime.has_value()) << "required, not just tried";
}


TEST_F(SystemSafetyModeRunTest, TheRecoverySystemIsToldNoInSafetyModeAndEasyNavRunsOn)
{
  if (!real_time()) {
    GTEST_SKIP() << "the safety mode needs real-time scheduling, not allowed here";
  }
  SystemNode system(
    arguments(
      safe({"controller_node:robot_limits.max_linear_vel:=1.0",
        "recovery_node:recovery_manager.freq:=100.0"}), Plugins::TEST));
  auto seen = system.nav_state().view("reader");
  auto asks = system.nav_state().view("test");
  Running run(system);
  ASSERT_TRUE(run.wait_for(State::Active));
  const auto hash = hash_of(system);
  ASSERT_TRUE(until([&] {return value_of<int>(seen, "test.recovery.updates") >= 3;}));

  easynav::testing::LogCapture log;
  asks.set("test.speed", 0.1);
  ASSERT_TRUE(until([&] {return look(seen).has("test.recovery.speed_accepted");}));
  EXPECT_FALSE(seen.get<bool>("test.recovery.speed_accepted")) << "the recovery system is told";
  asks.set("test.restore", 1);
  ASSERT_TRUE(until([&] {return look(seen).has("test.recovery.restore_accepted");}));
  EXPECT_FALSE(seen.get<bool>("test.recovery.restore_accepted"));

  // Nothing changed, and EasyNav goes on: the same plugins, the same configuration.
  const int updates = value_of<int>(seen, "test.recovery.updates");
  ASSERT_TRUE(until([&] {return value_of<int>(seen, "test.recovery.updates") >= updates + 10;}));
  EXPECT_EQ(system.state(), State::Active);
  EXPECT_EQ(value_of<int>(seen, "test.recovery.instance"), 1) << "never made again";
  EXPECT_FALSE(system.is_reconfigure_pending());
  EXPECT_TRUE(system.get_reconfigured_parameters().empty());
  EXPECT_FALSE(look(seen).has(SystemNode::kReconfiguredKey));
  EXPECT_DOUBLE_EQ(system.controller_node().get_robot_limits().max_linear_vel, 1.0);
  EXPECT_EQ(hash_of(system), hash);
  EXPECT_EQ(
    log.count(
      {"[safety.mode] Reconfiguration rejected (the test asked): the configuration is frozen"},
      "ERROR"), 2u);
  EXPECT_EQ(log.count({"Reconfiguring EasyNav"}, "WARN"), 0u);

  const auto result = run.end();
  EXPECT_TRUE(result.ok) << result.reason;
}

// ─── The heartbeat ───────────────────────────────────────────────────────────────────────────

// (Official: TheHeartbeatStopsWhenTheRtCycleStops.)
TEST_F(SystemSafetyModeRunTest, TheHeartbeatStopsWhenTheRtCycleStops)
{
  // In real time if this machine allows it: only then is "in time" something to assert.
  SystemNode system(
    arguments(
      {"system_node:safety.heartbeat.period:=0.05", "system_node:use_real_time:=true"},
      Plugins::TEST));
  auto asks = system.nav_state().view("test");
  Plc plc;
  Running run(system);
  ASSERT_TRUE(run.wait_for(State::Active));
  ASSERT_TRUE(until([&] {return plc.alive();}));

  const int missed = plc.missed_during(500ms);
  ASSERT_GE(plc.beats.size(), 8u);
  for (std::size_t i = 1; i < plc.beats.size(); ++i) {
    EXPECT_EQ(plc.beats[i].sequence, plc.beats[i - 1].sequence + 1) << "none lost";
    EXPECT_GT(
      easynav::to_time(plc.beats[i].header.stamp),
      easynav::to_time(plc.beats[i - 1].header.stamp));
  }
  for (const auto & beat : plc.beats) {
    EXPECT_FALSE(beat.safety_mode);
    EXPECT_EQ(beat.configuration_hash, hash_of(system));
  }
  if (real_time()) {
    EXPECT_EQ(missed, 0) << "in time while the real-time loop runs";
  }

  // The real-time loop stops (a controller that blocks it): the heartbeats stop, and who
  // watches them notices.
  asks.set("test.controller.block_ms", 400);
  EXPECT_GT(plc.missed_during(700ms), 0);
  asks.set("test.controller.block_ms", 0);
  ASSERT_TRUE(until([&] {(void)plc.alive(); return plc.missed_during(200ms) == 0;}));

  // Deactivated, EasyNav commands nothing: no heartbeat either.
  ASSERT_TRUE(run.ask(crom::Transition::Deactivate));
  std::this_thread::sleep_for(150ms);
  (void)plc.alive();
  const auto sent = plc.beats.size();
  EXPECT_GT(plc.missed_during(200ms), 20);
  EXPECT_EQ(plc.beats.size(), sent) << "none while inactive";
  ASSERT_TRUE(run.ask(crom::Transition::Activate));
  ASSERT_TRUE(until([&] {return plc.alive();}));
  EXPECT_GT(plc.beats.size(), sent);

  const auto result = run.end();
  EXPECT_TRUE(result.ok) << result.reason;
  // Safety, sensors, localizer, controller, recovery, command, heartbeat.
  ASSERT_EQ(result.rt.stages.size(), 7u);
  (void)plc.alive();
  EXPECT_EQ(result.rt.stages[6].steps, plc.beats.back().sequence) << "one in each of its cycles";
  EXPECT_LT(result.rt.stages[6].steps, result.rt.stages[0].steps / 2) << "at its own period";
}

TEST_F(SystemSafetyModeRunTest, WithoutAPeriodThereIsNoHeartbeat)
{
  SystemNode system(arguments({}, Plugins::TEST));
  Plc plc;
  const auto result = system.run(30);
  ASSERT_TRUE(result.ok) << result.reason;
  EXPECT_FALSE(plc.alive());
  EXPECT_TRUE(plc.beats.empty());
  EXPECT_FALSE(plc.in.has_writer()) << "not even the topic";
}

TEST_F(SystemSafetyModeRunTest, AHeartbeatFasterThanTheRealTimeLoopDoesNotStart)
{
  // The real-time loop runs at 100 Hz here: a heartbeat every 10 ms at most.
  for (const std::string period : {"0.005", "0.0099", "0.000000001"}) {
    SystemNode system(arguments({"system_node:safety.heartbeat.period:=" + period}));
    easynav::testing::LogCapture log;
    const auto result = system.run(5);
    EXPECT_FALSE(result.ok) << period;
    EXPECT_EQ(result.reason, "Unable to configure EasyNav") << period;
    EXPECT_EQ(
      log.count(
        {"Invalid parameter: safety.heartbeat.period", "shorter than the period of rt_freq = "
          "100.0 Hz"}, "ERROR"), 1u) << period;
    EXPECT_EQ(system.state(), State::Finalized);
  }
  for (const std::string period : {"0.01", "0.0101", "0.5"}) {
    SystemNode system(arguments({"system_node:safety.heartbeat.period:=" + period}));
    const auto result = system.run(5);
    EXPECT_TRUE(result.ok) << period << ": " << result.reason;
    EXPECT_EQ(result.rt.stages.size(), 7u) << period;
  }
}

// ─── Late real-time cycles ───────────────────────────────────────────────────────────────────

TEST_F(SystemSafetyModeRunTest, LateRtCyclesAreOnlyReportedOutsideSafetyMode)
{
  SystemNode system(
    arguments(
      no_ramps(
        slow_rt(
          {"system_node:safety.rt_monitor.max_late_cycles:=3",
            "system_node:safety.heartbeat.period:=0.05"})), Plugins::TEST));
  auto seen = system.nav_state().view("reader");
  auto asks = system.nav_state().view("test");
  Robot robot;
  Plc plc;
  const auto told = [&](std::uint8_t status) {
      (void)plc.alive();
      return !plc.beats.empty() && plc.beats.back().rt_status == status;
    };
  easynav::testing::LogCapture log;
  const auto late_said = [&] {return log.count({"over their deadline of 100ms"});};
  Running run(system);
  ASSERT_TRUE(run.wait_for(State::Active));
  ASSERT_TRUE(robot.is_sent(0.3));
  ASSERT_TRUE(until([&] {return value_of<int>(seen, "test.controller.updates") >= 10;}));
  EXPECT_EQ(late_said(), 0u) << "nothing to say while all is fine";

  // E.g. a plugin that blocks the cycle: every cycle ends more than two periods late. Many
  // more than would stop it in safety mode.
  asks.set("test.controller.block_ms", 150);
  ASSERT_TRUE(until([&] {return late_said() >= 1;})) << "CROM says it";
  const int updates = value_of<int>(seen, "test.controller.updates");
  ASSERT_TRUE(
    until([&] {return value_of<int>(seen, "test.controller.updates") >= updates + 8;}));
  // Only reported: EasyNav goes on, and the robot is commanded as before.
  EXPECT_EQ(system.state(), State::Active);
  EXPECT_FALSE(system.is_shutdown_requested());
  const auto speeds = robot.sent_during(300ms);
  EXPECT_FALSE(speeds.empty());
  for (const double speed : speeds) {
    EXPECT_NEAR(speed, 0.3, 1e-9);
  }
  EXPECT_LE(late_said(), 2u) << "and not one by one";
  // The diagnostic says it while it happens, and that it is over.
  EXPECT_TRUE(until([&] {return is_level(seen, "rt_cycle", DiagnosticStatus::WARN);}));
  // And the heartbeat, that they are too many: the safety PLC may stop the robot itself.
  EXPECT_TRUE(until([&] {return told(Heartbeat::RT_ERROR);}));
  asks.set("test.controller.block_ms", 0);
  EXPECT_TRUE(until([&] {return is_level(seen, "rt_cycle", DiagnosticStatus::OK);}));
  EXPECT_TRUE(until([&] {return told(Heartbeat::RT_OK);}));

  // On time again.
  asks.set("test.controller.block_ms", 0);
  const int after = value_of<int>(seen, "test.controller.updates");
  ASSERT_TRUE(until([&] {return value_of<int>(seen, "test.controller.updates") >= after + 10;}));
  EXPECT_EQ(system.state(), State::Active);

  const auto result = run.end();
  EXPECT_TRUE(result.ok) << result.reason;
  EXPECT_GE(result.rt.whole.deadline_misses, 8u);
  EXPECT_GT(result.rt.whole.skipped, 0u);
  // What CROM counted is in the diagnostics once the loop ended: a WARN, no more.
  const auto status = safety_diagnostic(seen, "rt_cycle");
  ASSERT_TRUE(status);
  EXPECT_EQ(status->level, DiagnosticStatus::WARN);
  EXPECT_EQ(status->hardware_id, "system_node");
  EXPECT_NE(
    status->message.find(
      "(" + std::to_string(result.rt.whole.deadline_misses) + " late and " +
      std::to_string(result.rt.whole.skipped) + " skipped of " +
      std::to_string(result.rt.whole.steps) + " in this run)"), std::string::npos) <<
    status->message;
  const auto keys = look(seen).get_group_keys("diagnostics");
  EXPECT_NE(std::find(keys.begin(), keys.end(), "diagnostics.rt_cycle"), keys.end());
  EXPECT_EQ(log.count({"Real-time cycles ended late, more than 2 periods after starting"}), 1u);
}

TEST_F(SystemSafetyModeRunTest, LateRtCyclesStopEasyNavInSafetyMode)
{
  if (!real_time()) {
    GTEST_SKIP() << "the safety mode needs real-time scheduling, not allowed here";
  }
  SystemNode system(
    arguments(
      safe(slow_rt({"system_node:safety.rt_monitor.max_late_cycles:=3"})), Plugins::TEST));
  auto seen = system.nav_state().view("reader");
  auto asks = system.nav_state().view("test");
  Robot robot;
  SafetyChannel channel(channel_status(false));
  Plc plc;
  easynav::testing::LogCapture log;
  Running run(system);
  ASSERT_TRUE(run.wait_for(State::Active));
  ASSERT_TRUE(robot.is_sent(0.3));
  ASSERT_TRUE(until([&] {return value_of<int>(seen, "test.controller.updates") >= 20;}));
  EXPECT_FALSE(system.is_shutdown_requested()) << "on time";
  EXPECT_FALSE(safety_diagnostic(seen, "rt_cycle"));

  // Every cycle ends more than two periods late: three in a row, and EasyNav stops.
  asks.set("test.controller.block_ms", 150);
  ASSERT_TRUE(until([&] {return system.state() == State::Finalized;}, 20s));
  const auto result = run.join();
  EXPECT_FALSE(result.ok);
  EXPECT_NE(result.reason.find("[safety.mode] 3 of the last 3 real-time cycles ended late"),
    std::string::npos) << result.reason;
  EXPECT_TRUE(system.is_shutdown_requested());
  EXPECT_EQ(system.get_shutdown_reason(), result.reason);
  EXPECT_EQ(result.rt.whole.stop, crom::Stop::DeadlineMissed);
  EXPECT_GE(result.rt.whole.deadline_misses, 3u);
  EXPECT_LE(result.rt.whole.deadline_misses, 5u) << "it did not go on";
  EXPECT_TRUE(is_level(seen, "rt_cycle", DiagnosticStatus::ERROR));
  EXPECT_EQ(log.count({"3 of the last 3 real-time cycles ended late"}, "ERROR"), 1u);
  EXPECT_EQ(log.count({"Shutdown requested: [safety.mode] 3 of the last 3"}, "FATAL"), 1u);
  // The robot is left stopped: the last command is an exact zero.
  ASSERT_FALSE(robot.listen().empty());
  EXPECT_EQ(robot.speeds.back(), 0.0);
  // The last heartbeat says why there are no more, and nobody is told EasyNav lives.
  std::this_thread::sleep_for(250ms);
  EXPECT_FALSE(plc.alive());
  ASSERT_FALSE(plc.beats.empty());
  EXPECT_EQ(plc.beats.back().rt_status, Heartbeat::RT_ERROR);
  EXPECT_EQ(plc.beats.back().late_cycles, result.rt.whole.deadline_misses);
  EXPECT_TRUE(plc.beats.back().safety_mode);
}

TEST_F(SystemSafetyModeRunTest, OneLateCycleStopsEasyNavInSafetyModeIfSoConfigured)
{
  if (!real_time()) {
    GTEST_SKIP() << "the safety mode needs real-time scheduling, not allowed here";
  }
  SystemNode system(
    arguments(
      safe(slow_rt({"system_node:safety.rt_monitor.max_late_cycles:=1"})), Plugins::TEST));
  auto seen = system.nav_state().view("reader");
  auto asks = system.nav_state().view("test");
  Robot robot;
  SafetyChannel channel(channel_status(false));
  Running run(system);
  ASSERT_TRUE(run.wait_for(State::Active));
  ASSERT_TRUE(robot.is_sent(0.3));
  EXPECT_FALSE(system.is_shutdown_requested()) << "on time";

  asks.set("test.controller.block_ms", 150);
  ASSERT_TRUE(until([&] {return system.state() == State::Finalized;}, 20s));
  const auto result = run.join();
  EXPECT_FALSE(result.ok);
  EXPECT_NE(result.reason.find("[safety.mode] 1 of the last 1 real-time cycles ended late"),
    std::string::npos) << result.reason;
  EXPECT_EQ(result.rt.whole.stop, crom::Stop::DeadlineMissed);
  EXPECT_EQ(result.rt.whole.deadline_misses, 1u) << "the first one";
  EXPECT_TRUE(is_level(seen, "rt_cycle", DiagnosticStatus::ERROR));
  ASSERT_FALSE(robot.listen().empty());
  EXPECT_EQ(robot.speeds.back(), 0.0);
}

TEST_F(SystemSafetyModeRunTest, AnInactivePeriodIsNotALateCycle)
{
  for (const bool safety : {false, true}) {
    if (safety && !real_time()) {
      continue;
    }
    const Strings args = slow_rt({"system_node:safety.rt_monitor.max_late_cycles:=1"});
    SystemNode system(arguments(safety ? safe(args) : args, Plugins::TEST));
    auto seen = system.nav_state().view("reader");
    Running run(system);
    ASSERT_TRUE(run.wait_for(State::Active));
    ASSERT_TRUE(until([&] {return value_of<int>(seen, "test.controller.updates") >= 5;}));

    // No stage runs while inactive: the first cycles after activating again are not late.
    ASSERT_TRUE(run.ask(crom::Transition::Deactivate));
    std::this_thread::sleep_for(400ms);
    ASSERT_TRUE(run.ask(crom::Transition::Activate));
    const int updates = value_of<int>(seen, "test.controller.updates");
    ASSERT_TRUE(
      until([&] {return value_of<int>(seen, "test.controller.updates") >= updates + 10;}));
    EXPECT_EQ(system.state(), State::Active) << safety;

    const auto result = run.end();
    EXPECT_TRUE(result.ok) << result.reason;
    EXPECT_EQ(result.rt.whole.deadline_misses, 0u) << safety;
    EXPECT_FALSE(safety_diagnostic(seen, "rt_cycle")) << "nothing late: " << safety;
  }
}

// ─── A component that overruns the real-time cycle ───────────────────────────────────────────

TEST_F(SystemSafetyModeRunTest, AControllerOverrunningTheRtCycleStopsEasyNavInSafetyMode)
{
  if (!real_time()) {
    GTEST_SKIP() << "the safety mode needs real-time scheduling, not allowed here";
  }
  SystemNode system(
    arguments(
      safe(
        slow_rt(
          hanging_controller(0.15, 20, {"system_node:safety.rt_monitor.max_late_cycles:=3"}))),
      Plugins::TEST));
  auto seen = system.nav_state().view("reader");
  Robot robot;
  SafetyChannel channel(channel_status(false));
  Running run(system);
  ASSERT_TRUE(run.wait_for(State::Active));
  // About 16 cycles on time: it moves.
  ASSERT_TRUE(until([&] {return !robot.listen().empty() && robot.speeds.back() > 0.0;}));
  EXPECT_FALSE(system.is_shutdown_requested());

  // Each cycle now takes 150 ms instead of 50: more than two periods.
  ASSERT_TRUE(until([&] {return system.state() == State::Finalized;}, 20s));
  const auto result = run.join();
  EXPECT_FALSE(result.ok);
  EXPECT_TRUE(system.is_shutdown_requested());
  EXPECT_NE(system.get_shutdown_reason().find("late"), std::string::npos) <<
    system.get_shutdown_reason();
  EXPECT_NE(result.reason.find("[safety.mode]"), std::string::npos) << result.reason;
  ASSERT_TRUE(safety_diagnostic(seen, "rt_cycle"));
  EXPECT_EQ(safety_diagnostic(seen, "rt_cycle")->level, DiagnosticStatus::ERROR);
  // EasyNav ended, with the robot stopped: the last command is an exact zero.
  EXPECT_EQ(system.controller_node().state(), State::Finalized);
  ASSERT_FALSE(robot.listen().empty());
  EXPECT_EQ(robot.speeds.back(), 0.0);
}

TEST_F(SystemSafetyModeRunTest, AControllerOverrunningTheRtCycleIsOnlyReportedOutsideSafetyMode)
{
  SystemNode system(
    arguments(
      slow_rt(
        hanging_controller(0.15, 20, {"system_node:safety.rt_monitor.max_late_cycles:=3"})),
      Plugins::TEST));
  auto seen = system.nav_state().view("reader");
  Robot robot;
  easynav::testing::LogCapture log;
  Running run(system);
  ASSERT_TRUE(run.wait_for(State::Active));
  ASSERT_TRUE(until([&] {return log.count({"over their deadline of 100ms"}) >= 1;}));
  // Twice the late cycles that would stop it in safety mode, and more.
  std::this_thread::sleep_for(1200ms);
  EXPECT_FALSE(system.is_shutdown_requested());

  // The navigation goes on: the controller keeps commanding the robot.
  const auto speeds = robot.sent_during(400ms);
  ASSERT_FALSE(speeds.empty());
  for (const double speed : speeds) {
    EXPECT_GT(speed, 0.0);
  }
  EXPECT_EQ(system.state(), State::Active);
  const auto result = run.end();
  EXPECT_TRUE(result.ok) << result.reason;
  EXPECT_GE(result.rt.whole.deadline_misses, 6u);
  ASSERT_TRUE(safety_diagnostic(seen, "rt_cycle"));
  EXPECT_EQ(safety_diagnostic(seen, "rt_cycle")->level, DiagnosticStatus::WARN) <<
    "never more than a WARN";
}

TEST_F(SystemSafetyModeRunTest, ASlowControllerWithinTheToleranceIsNotReported)
{
  // That nothing is late can only be asserted if the load of the machine cannot delay it.
  if (!real_time()) {
    GTEST_SKIP() << "needs real-time scheduling, not allowed here";
  }
  // 70 ms per cycle instead of 50: slower than the period, but well within 3 periods.
  SystemNode system(
    arguments(
      slow_rt(
        hanging_controller(
          0.07, 0, {"system_node:safety.rt_monitor.max_period_factor:=3.0",
            "system_node:use_real_time:=true"})), Plugins::TEST));
  auto seen = system.nav_state().view("reader");
  const auto result = system.run(150);
  ASSERT_TRUE(result.ok) << result.reason;
  EXPECT_FALSE(system.is_shutdown_requested());
  EXPECT_EQ(result.rt.whole.deadline_misses, 0u);
  EXPECT_FALSE(safety_diagnostic(seen, "rt_cycle")) << "nothing to report";
  EXPECT_GE(result.rt.whole.max_step, 65ms) << "the cycles were really slower than 50 ms";
  EXPECT_GT(result.rt.whole.skipped, 0u);
}

TEST_F(SystemSafetyModeRunTest, IsolatedOverrunsDoNotStopEasyNavInSafetyMode)
{
  if (!real_time()) {
    GTEST_SKIP() << "the safety mode needs real-time scheduling, not allowed here";
  }
  // The controller runs (and blocks 150 ms) only every 0.5 s: isolated late cycles.
  SystemNode system(
    arguments(
      safe(
        slow_rt(
          hanging_controller(
            0.15, 0, {"system_node:safety.rt_monitor.max_late_cycles:=3",
              "controller_node:cmd_timeout:=0.8", "controller_node:dummy.rt_freq:=2.0",
              "controller_node:dummy.rt_max_freq:=2.0"}))), Plugins::TEST));
  auto seen = system.nav_state().view("reader");
  easynav::testing::LogCapture log;
  Running run(system);
  ASSERT_TRUE(run.wait_for(State::Active));
  ASSERT_TRUE(until([&] {return log.count({"over their deadline of 100ms"}) >= 1;})) <<
    "the overruns were seen";
  // Four more of them, half a second apart.
  std::this_thread::sleep_for(2200ms);
  EXPECT_FALSE(system.is_shutdown_requested()) << "more than three, but never in a row";
  EXPECT_EQ(system.state(), State::Active);

  const auto result = run.end();
  EXPECT_TRUE(result.ok) << result.reason;
  EXPECT_GE(result.rt.whole.deadline_misses, 4u);
  EXPECT_TRUE(is_level(seen, "rt_cycle", DiagnosticStatus::WARN)) << "told, when it ended";
}

// The same isolated overruns stop EasyNav if it is told to count them among more cycles.
TEST_F(SystemSafetyModeRunTest, LateCyclesThatAreNotInARowStopEasyNavWithAWiderWindow)
{
  if (!real_time()) {
    GTEST_SKIP() << "the safety mode needs real-time scheduling, not allowed here";
  }
  // One late cycle in about every eight: two of them among the last twenty.
  SystemNode system(
    arguments(
      safe(
        slow_rt(
          hanging_controller(
            0.15, 0, {"system_node:safety.rt_monitor.max_late_cycles:=2",
              "system_node:safety.rt_monitor.window:=20", "controller_node:cmd_timeout:=0.8",
              "controller_node:dummy.rt_freq:=2.0", "controller_node:dummy.rt_max_freq:=2.0"}))),
      Plugins::TEST));
  Running run(system);
  ASSERT_TRUE(until([&] {return system.state() == State::Finalized;}, 20s));
  const auto result = run.join();
  EXPECT_FALSE(result.ok);
  EXPECT_NE(result.reason.find("[safety.mode] 2 of the last 20 real-time cycles ended late"),
    std::string::npos) << result.reason;
  EXPECT_EQ(result.rt.whole.deadline_misses, 2u);
}

// ─── The age of the robot pose ───────────────────────────────────────────────────────────────

TEST_F(SystemSafetyModeRunTest, AnOldRobotPoseBrakesTheRobotInSafetyMode)
{
  if (!real_time()) {
    GTEST_SKIP() << "the safety mode needs real-time scheduling, not allowed here";
  }
  SystemNode system(
    arguments(
      safe({"controller_node:dummy.linear:=0.3", "controller_node:dummy.rt_freq:=100.0",
        "localizer_node:dummy.rt_freq:=100.0", "controller_node:robot_limits.max_linear_acc:=10.0",
        "controller_node:robot_limits.max_linear_decel:=2.0",
        "system_node:safety.max_pose_age:=0.3"}), Plugins::TEST));
  auto seen = system.nav_state().view("reader");
  auto asks = system.nav_state().view("test");
  Robot robot;
  SafetyChannel channel(channel_status(false));
  Running run(system);
  ASSERT_TRUE(run.wait_for(State::Active));
  ASSERT_TRUE(robot.is_sent(0.3)) << "localized: moving";
  EXPECT_FALSE(value_of<bool>(seen, easynav::kInhibitMotionKey, true));
  EXPECT_FALSE(safety_diagnostic(seen, "robot_pose"));

  for (int round = 0; round < 2; ++round) {
    // The localizer stops updating the pose.
    asks.set("test.localizer.silent", true);
    (void)robot.listen();
    robot.speeds.clear();
    ASSERT_TRUE(robot.is_sent(0.0)) << round;
    const auto first_braking = std::find_if(
      robot.speeds.begin(), robot.speeds.end(), [](double v) {return v < 0.3 - 1e-9;});
    ASSERT_NE(first_braking, robot.speeds.end());
    EXPECT_GT(*first_braking, 0.0) << "it brakes within the limits, not dead";
    for (auto it = first_braking + 1; it != robot.speeds.end(); ++it) {
      EXPECT_LE(*it, *(it - 1)) << "it only brakes";
    }
    EXPECT_TRUE(value_of<bool>(seen, easynav::kInhibitMotionKey, false));
    const auto status = safety_diagnostic(seen, "robot_pose");
    ASSERT_TRUE(status);
    EXPECT_EQ(status->level, DiagnosticStatus::ERROR);
    EXPECT_NE(status->message.find("s old (safety.max_pose_age: 0.3 s): motion inhibited"),
      std::string::npos) << status->message;
    // EasyNav keeps running, and its controller computing: nothing but stops meanwhile.
    EXPECT_FALSE(system.is_shutdown_requested());
    EXPECT_EQ(system.state(), State::Active);
    const int updates = value_of<int>(seen, "test.controller.updates");
    for (const double speed : robot.sent_during(200ms)) {
      EXPECT_EQ(speed, 0.0);
    }
    EXPECT_GT(value_of<int>(seen, "test.controller.updates"), updates + 5);

    // Back.
    asks.set("test.localizer.silent", false);
    ASSERT_TRUE(robot.is_sent(0.3)) << round;
    EXPECT_FALSE(value_of<bool>(seen, easynav::kInhibitMotionKey, true));
    EXPECT_TRUE(is_level(seen, "robot_pose", DiagnosticStatus::OK));
  }
  const auto result = run.end();
  EXPECT_TRUE(result.ok) << result.reason;
}

TEST_F(SystemSafetyModeRunTest, OutsideSafetyModeAnOldRobotPoseIsToldAndTheRobotGoesOn)
{
  SystemNode system(
    arguments(
      {"controller_node:dummy.linear:=0.3", "controller_node:dummy.rt_freq:=100.0",
        "localizer_node:dummy.rt_freq:=100.0", "system_node:safety.max_pose_age:=0.3",
        "system_node:safety.rt_monitor.report_freq:=20.0"}, Plugins::TEST));
  auto seen = system.nav_state().view("reader");
  auto asks = system.nav_state().view("test");
  Robot robot;
  crom::Component monitor("monitor", "/", Parameters().arguments());
  auto diagnostics = monitor.connect_in<DiagnosticArray>("/diagnostics");
  // The last thing the system said of the robot pose on "diagnostics", if anything.
  std::optional<DiagnosticStatus> told;
  const auto told_level = [&](std::uint8_t level) {
      diagnostics.drain(
        [&](const DiagnosticArray & array, const crom::SampleInfo &) {
          for (const auto & status : array.status) {
            if (status.name == "robot_pose") {told = status;}
          }
        });
      return told && told->level == level;
    };
  easynav::testing::LogCapture log;
  Running run(system);
  ASSERT_TRUE(run.wait_for(State::Active));
  ASSERT_TRUE(robot.is_sent(0.3));
  EXPECT_FALSE(safety_diagnostic(seen, "robot_pose"));

  // The localizer stops: an ERROR, in the navigation state and on "diagnostics".
  asks.set("test.localizer.silent", true);
  ASSERT_TRUE(until([&] {return is_level(seen, "robot_pose", DiagnosticStatus::ERROR);}));
  const auto status = safety_diagnostic(seen, "robot_pose");
  EXPECT_EQ(status->hardware_id, "system_node");
  EXPECT_NE(status->message.find("s old (safety.max_pose_age: 0.3 s)"), std::string::npos);
  EXPECT_EQ(status->message.find("inhibited"), std::string::npos) << status->message;
  ASSERT_TRUE(until([&] {return told_level(DiagnosticStatus::ERROR);}));
  EXPECT_EQ(told->hardware_id, "system_node");
  EXPECT_EQ(told->message, status->message);
  // And nothing else: the robot goes on as it was commanded.
  const auto speeds = robot.sent_during(400ms);
  ASSERT_FALSE(speeds.empty());
  for (const double speed : speeds) {
    EXPECT_NEAR(speed, 0.3, 1e-9);
  }
  EXPECT_FALSE(look(seen).has(easynav::kInhibitMotionKey)) << "only in safety mode";
  EXPECT_EQ(log.count({"robot_pose is", "s old"}, "ERROR"), 1u) << "said once";

  // Back: said too.
  asks.set("test.localizer.silent", false);
  ASSERT_TRUE(until([&] {return is_level(seen, "robot_pose", DiagnosticStatus::OK);}));
  ASSERT_TRUE(until([&] {return told_level(DiagnosticStatus::OK);}));
  EXPECT_EQ(log.count({"robot_pose up to date"}, "INFO"), 1u);

  const auto result = run.end();
  EXPECT_TRUE(result.ok) << result.reason;
}
