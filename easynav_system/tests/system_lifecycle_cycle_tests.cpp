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
/// \brief Exercises the life cycle of EasyNav through repeated full cycles, including
/// active -> inactive -> unconfigured -> inactive -> active, with its loops running.

#include <chrono>
#include <string>
#include <thread>
#include <vector>

#include "gtest/gtest.h"

#include "easynav_common/Time.hpp"
#include "easynav_system/SystemNode.hpp"

#include "SystemHarness.hpp"

using namespace std::chrono_literals;
using namespace easynav_system_tests;  // NOLINT(build/namespaces)
using State = crom::State;
using Transition = crom::Transition;

// EasyNav with the plugins of the tests: its controller commands what the test asks.
class SystemLifecycleCycleTest : public SystemTest
{
protected:
  // Whoever drives the robot: every command it is sent, in order.
  template<typename Command>
  struct Driver
  {
    explicit Driver(const std::string & topic)
    : node("driver", "/", Parameters().arguments()), in(node.connect_in<Command>(topic, events()))
    {
    }

    void listen()
    {
      in.drain(
        [this](const Command & cmd, const crom::SampleInfo &) {received.push_back(cmd);});
    }

    // Waits until the last command received is one that `done` accepts.
    bool receives(const std::function<bool(const Command &)> & done)
    {
      return until(
        [&] {
          listen();
          return !received.empty() && done(received.back());
        }, 3s);
    }

    crom::Component node;
    crom::In<Command> in;
    std::vector<Command> received;
  };

  static std::vector<State> states(SystemNode & system)
  {
    return {system.state(), system.controller_node().state(), system.localizer_node().state(),
      system.maps_manager_node().state(), system.planner_node().state(),
      system.recovery_node().state(), system.sensors_node().state()};
  }
};

TEST_F(SystemLifecycleCycleTest, ActiveToUnconfiguredAndBackRepeatedly)
{
  SystemNode system(arguments(no_ramps(), Plugins::TEST));
  auto mine = system.nav_state().view("test");
  auto seen = system.nav_state().view("reader");
  Driver<Twist> driver("/cmd_vel");
  Running run(system);
  ASSERT_TRUE(run.wait_for(State::Active));

  constexpr int kCycles = 4;
  for (int cycle = 0; cycle < kCycles; ++cycle) {
    SCOPED_TRACE(::testing::Message() << "cycle " << cycle);
    ASSERT_TRUE(run.ask(Transition::Deactivate)) << run.why();
    EXPECT_EQ(states(system), std::vector<State>(7, State::Inactive));
    ASSERT_TRUE(run.ask(Transition::Cleanup)) << run.why();
    EXPECT_EQ(states(system), std::vector<State>(7, State::Unconfigured));
    ASSERT_TRUE(run.ask(Transition::Configure)) << run.why();
    EXPECT_EQ(states(system), std::vector<State>(7, State::Inactive));
    ASSERT_TRUE(run.ask(Transition::Activate)) << run.why();
    EXPECT_EQ(states(system), std::vector<State>(7, State::Active));

    ASSERT_TRUE(look(seen).has("navigation_paused"));
    ASSERT_FALSE(seen.get<bool>("navigation_paused"));

    // The stop published on deactivation may still arrive: wait for the new command.
    mine.set("test.command", command(1.5 + cycle, 0.5));
    ASSERT_TRUE(
      driver.receives([&](const Twist & twist) {return twist.linear.x == 1.5 + cycle;}))
      << "no cmd_vel received after reconfiguring";
    EXPECT_DOUBLE_EQ(driver.received.back().linear.x, 1.5 + cycle);
    EXPECT_DOUBLE_EQ(driver.received.back().angular.z, 0.5);
  }
  const auto result = run.end();
  EXPECT_TRUE(result.ok) << result.reason;
}

TEST_F(SystemLifecycleCycleTest, AllPrimaryTransitionsRepeatedly)
{
  SystemNode system(arguments({}, Plugins::TEST));
  auto seen = system.nav_state().view("reader");

  for (int cycle = 0; cycle < 3; ++cycle) {
    SCOPED_TRACE(::testing::Message() << "cycle " << cycle);
    for (const Transition transition : {Transition::Configure, Transition::Activate,
        Transition::Deactivate, Transition::Activate, Transition::Deactivate,
        Transition::Cleanup})
    {
      ASSERT_TRUE(easynav::make_transition(system, transition)) << static_cast<int>(transition);
    }
    EXPECT_EQ(states(system), std::vector<State>(7, State::Unconfigured));
  }
  ASSERT_TRUE(easynav::make_transition(system, Transition::Configure));
  ASSERT_TRUE(easynav::make_transition(system, Transition::Activate));

  // After all of it, its chains and activities run as the first time.
  const auto result = system.run(50);
  EXPECT_TRUE(result.ok) << result.reason;
  EXPECT_EQ(result.supervise.steps, 50u);
  EXPECT_GE(value_of<int>(seen, "test.controller.updates"), 2);
  EXPECT_GE(value_of<int>(seen, "test.planner.updates"), 2);
  EXPECT_EQ(value_of<int>(seen, "test.recovery.instance"), 1) << "none of the others ever ran";
}

TEST_F(SystemLifecycleCycleTest, DeactivationStopsTheRobot)
{
  // Drivers usually keep executing the last command received.
  SystemNode system(arguments(no_ramps(), Plugins::TEST));
  auto mine = system.nav_state().view("test");
  auto seen = system.nav_state().view("reader");
  Driver<Twist> driver("/cmd_vel");
  Running run(system);
  ASSERT_TRUE(run.wait_for(State::Active));

  for (int round = 1; round <= 2; ++round) {
    // Moving.
    mine.set("test.command", command(0.5 * round, 0.2));
    ASSERT_TRUE(driver.receives([&](const Twist & twist) {return twist.linear.x == 0.5 * round;}));

    // Deactivated: the last command sent is a stop, also left in the NavState.
    ASSERT_TRUE(run.ask(Transition::Deactivate)) << run.why();
    driver.received.clear();
    driver.listen();
    ASSERT_FALSE(driver.received.empty()) << "round " << round;
    EXPECT_EQ(driver.received.back(), Twist());
    const auto & stop = look(seen).get<TwistStamped>("cmd_vel");
    EXPECT_DOUBLE_EQ(stop.twist.linear.x, 0.0);
    EXPECT_DOUBLE_EQ(stop.twist.angular.z, 0.0);
    // Nothing is commanded while it is not active.
    std::this_thread::sleep_for(100ms);
    driver.received.clear();
    driver.listen();
    EXPECT_TRUE(driver.received.empty()) << "round " << round;

    // Active again: commands flow again.
    ASSERT_TRUE(run.ask(Transition::Activate)) << run.why();
  }
  ASSERT_TRUE(driver.receives([](const Twist & twist) {return twist.linear.x == 1.0;}));
  const auto result = run.end();
  EXPECT_TRUE(result.ok) << result.reason;
}

TEST_F(SystemLifecycleCycleTest, DeactivationStopsTheRobotWithStampedCommands)
{
  SystemNode system(
    arguments(no_ramps({"controller_node:use_cmd_vel_stamped:=true"}), Plugins::TEST));
  auto mine = system.nav_state().view("test");
  Driver<TwistStamped> driver("/cmd_vel_stamped");
  Running run(system);
  ASSERT_TRUE(run.wait_for(State::Active));

  mine.set("test.command", command(0.5));
  ASSERT_TRUE(
    driver.receives([](const TwistStamped & cmd) {return cmd.twist.linear.x == 0.5;}));

  ASSERT_TRUE(run.ask(Transition::Deactivate)) << run.why();
  driver.received.clear();
  driver.listen();
  ASSERT_FALSE(driver.received.empty());
  const auto & stop = driver.received.back();
  EXPECT_DOUBLE_EQ(stop.twist.linear.x, 0.0);
  EXPECT_DOUBLE_EQ(stop.twist.angular.z, 0.0);
  EXPECT_FALSE(stop.header.frame_id.empty());
  EXPECT_GT(easynav::to_time(stop.header.stamp).nanoseconds(), 0);
  const auto result = run.end();
  EXPECT_TRUE(result.ok) << result.reason;
}

TEST_F(SystemLifecycleCycleTest, StopIsTheLastCommandEvenWithAnRtCycleRunning)
{
  // The real-time loop runs in its own thread while the transition is asked from outside.
  // With the default limits of the robot: braking in a ramp.
  SystemNode system(arguments({"controller_node:dummy.linear:=0.7"}, Plugins::TEST));
  Driver<Twist> driver("/cmd_vel");
  Running run(system);
  ASSERT_TRUE(run.wait_for(State::Active));

  for (int round = 0; round < 5; ++round) {
    ASSERT_TRUE(driver.receives([](const Twist & twist) {return twist.linear.x > 0.0;}))
      << "round " << round;
    std::this_thread::sleep_for(50ms);
    ASSERT_TRUE(run.ask(Transition::Deactivate)) << run.why();
    std::this_thread::sleep_for(50ms);

    // Everything published, the stop last.
    driver.received.clear();
    driver.listen();
    ASSERT_FALSE(driver.received.empty()) << "round " << round;
    EXPECT_EQ(driver.received.back(), Twist()) << "round " << round;
    driver.received.clear();
    ASSERT_TRUE(run.ask(Transition::Activate)) << run.why();
  }
  const auto result = run.end();
  EXPECT_TRUE(result.ok) << result.reason;
}
