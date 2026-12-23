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
/// \brief A shutdown requested through SystemActions ends EasyNav, with the robot stopped.

#include <chrono>
#include <string>
#include <vector>

#include "gtest/gtest.h"

#include "easynav_system/SystemNode.hpp"

#include "SystemHarness.hpp"

using namespace std::chrono_literals;
using namespace easynav_system_tests;  // NOLINT(build/namespaces)
using State = crom::State;

class SystemShutdownRequestTest : public SystemTest
{
};

TEST_F(SystemShutdownRequestTest, NoRequestByDefault)
{
  SystemNode system(arguments({}, Plugins::TEST));
  auto seen = system.nav_state().view("reader");
  Running run(system);
  ASSERT_TRUE(run.wait_for(State::Active));
  ASSERT_TRUE(until([&] {return value_of<int>(seen, "test.recovery.updates") >= 5;}));
  EXPECT_FALSE(system.is_shutdown_requested());
  EXPECT_EQ(system.get_shutdown_reason(), "");

  // A plain deactivation is still a normal one.
  ASSERT_TRUE(run.ask(crom::Transition::Deactivate)) << run.why();
  EXPECT_EQ(system.state(), State::Inactive);
  EXPECT_FALSE(system.is_shutdown_requested());
  const auto result = run.end();
  EXPECT_TRUE(result.ok) << result.reason;
  EXPECT_EQ(result.reason, "");
}

TEST_F(SystemShutdownRequestTest, RequestEndsFinalizedThroughErrorProcessing)
{
  // A robot that is moving when it happens.
  SystemNode system(arguments(no_ramps({"controller_node:dummy.linear:=0.5"}), Plugins::TEST));
  crom::Component robot("robot", "/", Parameters().arguments());
  auto cmd_vel = robot.connect_in<Twist>("/cmd_vel", events());
  std::vector<Twist> received;
  const auto listen = [&] {
      cmd_vel.drain([&](const Twist & twist, const crom::SampleInfo &) {
          received.push_back(twist);
      });
    };
  Running run(system);
  ASSERT_TRUE(run.wait_for(State::Active));
  ASSERT_TRUE(
    until(
      [&] {
        listen();
        return !received.empty() && received.back().linear.x == 0.5;
      }));

  // What a recovery system asks through SystemActions.
  system.request_shutdown("diagnostics.graph [ros_graph]: broken");
  const auto result = run.join();
  EXPECT_FALSE(result.ok);
  EXPECT_EQ(result.reason, "diagnostics.graph [ros_graph]: broken");
  EXPECT_TRUE(system.is_shutdown_requested());
  EXPECT_EQ(system.get_shutdown_reason(), "diagnostics.graph [ros_graph]: broken");

  for (crom::Component * node : std::initializer_list<crom::Component *>{&system,
      &system.controller_node(), &system.localizer_node(), &system.maps_manager_node(),
      &system.planner_node(), &system.recovery_node(), &system.sensors_node()})
  {
    EXPECT_EQ(node->state(), State::Finalized) << node->name();
  }

  // The robot was left with a zero velocity, also in the navigation state.
  listen();
  ASSERT_FALSE(received.empty());
  EXPECT_EQ(received.back(), Twist());
  auto seen = system.nav_state().view("reader");
  EXPECT_EQ(seen.get<TwistStamped>("cmd_vel").twist, Twist());
}
