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
/// \brief A paused navigation: EasyNav runs its whole cycle, and the robot is sent a stop.

#include <chrono>
#include <string>
#include <thread>
#include <vector>

#include "gtest/gtest.h"

#include "easynav_system/SystemNode.hpp"

#include "SystemHarness.hpp"

using namespace std::chrono_literals;
using namespace easynav_system_tests;  // NOLINT(build/namespaces)
using State = crom::State;

// EasyNav with the plugins of the tests, its controller asking for (1.5, 0.5) all along,
// and a robot that keeps every command it is sent.
class SystemPauseTest : public SystemTest
{
protected:
  SystemPauseTest()
  : system_(arguments(
        no_ramps({"controller_node:dummy.linear:=1.5", "controller_node:dummy.angular:=0.5"}),
        Plugins::TEST)),
    seen_(system_.nav_state().view("reader")),
    robot_("robot", "/", Parameters().arguments()),
    cmd_vel_(robot_.connect_in<Twist>("/cmd_vel", events()))
  {
  }

  // The commands the robot is sent from now on, until one is `wanted`: whether one was.
  bool robot_is_sent(const Twist & wanted)
  {
    received_.clear();
    return until(
      [&] {
        cmd_vel_.drain(
          [this](const Twist & twist, const crom::SampleInfo &) {received_.push_back(twist);});
        return !received_.empty() && received_.back() == wanted;
      }, 3s);
  }

  bool paused() {return value_of<bool>(seen_, "navigation_paused", false);}

  static Twist moving()
  {
    Twist twist;
    twist.linear.x = 1.5;
    twist.angular.z = 0.5;
    return twist;
  }

  SystemNode system_;
  NavState seen_;
  crom::Component robot_;
  crom::In<Twist> cmd_vel_;
  std::vector<Twist> received_;
  Navigator navigator_;
};

TEST_F(SystemPauseTest, PublishesZeroVelocityWhenPaused)
{
  Running run(system_);
  ASSERT_TRUE(run.wait_for(State::Active));
  ASSERT_TRUE(until([&] {return look(seen_).has("navigation_paused");}));
  ASSERT_FALSE(seen_.get<bool>("navigation_paused"));

  // Baseline: unpaused, the nonzero twist is published unchanged.
  ASSERT_TRUE(navigator_.navigate_to(5.0));
  ASSERT_TRUE(robot_is_sent(moving()));

  // Paused: the same nonzero cmd_vel in the NavState, but what is published is zero.
  navigator_.client().pause();
  ASSERT_TRUE(until([&] {return paused();}));
  ASSERT_TRUE(robot_is_sent(Twist()));
  const int computed = value_of<int>(seen_, "test.controller.updates");
  ASSERT_TRUE(
    until([&] {return value_of<int>(seen_, "test.controller.updates") > computed + 10;}))
    << "the controller keeps computing";
  EXPECT_DOUBLE_EQ(look(seen_).get<TwistStamped>("cmd_vel").twist.linear.x, 1.5);
  EXPECT_DOUBLE_EQ(seen_.get<TwistStamped>("cmd_vel").twist.angular.z, 0.5);
  // Nothing but stops while it is paused.
  received_.clear();
  std::this_thread::sleep_for(100ms);
  cmd_vel_.drain(
    [this](const Twist & twist, const crom::SampleInfo &) {received_.push_back(twist);});
  for (const auto & twist : received_) {
    EXPECT_EQ(twist, Twist());
  }

  // Resumed: the nonzero twist flows through again.
  navigator_.client().resume();
  ASSERT_TRUE(until([&] {return !paused();}));
  ASSERT_TRUE(robot_is_sent(moving()));
  const auto result = run.end();
  EXPECT_TRUE(result.ok) << result.reason;
}

TEST_F(SystemPauseTest, PauseEndToEndThroughGoalManagerClient)
{
  // GoalManagerClient::pause()/resume() -> GoalManager -> NavState -> the command published,
  // with the rest of the cycle (sensors, localizer, controller) left untouched.
  Running run(system_);
  ASSERT_TRUE(run.wait_for(State::Active));
  auto & client = navigator_.client();

  // Without a mission there is nothing to pause.
  ASSERT_TRUE(until([&] {return client.is_connected();}));
  client.pause();
  std::this_thread::sleep_for(100ms);
  navigator_.state();
  EXPECT_FALSE(client.is_paused());
  EXPECT_FALSE(paused());

  ASSERT_TRUE(navigator_.navigate_to(5.0));
  ASSERT_TRUE(robot_is_sent(moving()));

  // Pause via the real client -> server protocol.
  client.pause();
  ASSERT_TRUE(until([&] {navigator_.state(); return client.is_paused();}));
  ASSERT_TRUE(until([&] {return paused();}));
  ASSERT_TRUE(robot_is_sent(Twist()));
  EXPECT_EQ(navigator_.state(), Client::State::ACCEPTED_AND_NAVIGATING) << "paused, not ended";
  EXPECT_EQ(value_of<Mission>(seen_, "navigation_state", Mission::IDLE), Mission::ACTIVE);

  // Resume via the real client -> server protocol.
  client.resume();
  ASSERT_TRUE(until([&] {navigator_.state(); return !client.is_paused();}));
  ASSERT_TRUE(until([&] {return !paused();}));
  ASSERT_TRUE(robot_is_sent(moving()));

  // A mission that ends while paused is not paused any more: the next one moves.
  client.pause();
  ASSERT_TRUE(until([&] {return paused();}));
  client.cancel();
  ASSERT_TRUE(navigator_.wait_for(Client::State::NAVIGATION_CANCELLED));
  EXPECT_TRUE(until([&] {return !paused();}));
  const auto result = run.end();
  EXPECT_TRUE(result.ok) << result.reason;
}
