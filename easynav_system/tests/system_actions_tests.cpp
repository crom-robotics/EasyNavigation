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
/// \brief SystemNode as SystemActions (what a recovery system can ask of EasyNav), and
/// recovery_node as one more EasyNav node.

#include <chrono>
#include <optional>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "gtest/gtest.h"

#include "crom/easynav_interfaces/msg/navigation_control.hpp"

#include "easynav_system/SystemNode.hpp"

#include "SystemHarness.hpp"

using namespace std::chrono_literals;
using namespace easynav_system_tests;  // NOLINT(build/namespaces)
using State = crom::State;
using Control = crom::easynav_interfaces::msg::NavigationControl;

// EasyNav with the plugins of the tests: the robot is where the test says.
class SystemActionsTest : public SystemTest
{
protected:
  SystemActionsTest()
  : system_(arguments({}, Plugins::TEST)), mine_(system_.nav_state().view("test")),
    seen_(system_.nav_state().view("reader"))
  {
  }

  // EasyNav running, a connected client and a mission to x = 5 (the robot at x = 0).
  void start_mission()
  {
    mine_.set("test.robot_pose", robot_at(0.0));
    run_.emplace(system_);
    ASSERT_TRUE(run_->wait_for(State::Active));
    ASSERT_TRUE(navigator_.navigate_to(5.0));
  }

  bool navigating() {return navigator_.state() == Client::State::ACCEPTED_AND_NAVIGATING;}
  bool finishes() {return navigator_.wait_for(Client::State::NAVIGATION_FINISHED);}

  // Whether the mission is still going on after `time` of cycles.
  bool still_navigating_after(std::chrono::milliseconds time)
  {
    const auto until_then = std::chrono::steady_clock::now() + time;
    while (std::chrono::steady_clock::now() < until_then) {
      if (!navigating()) {return false;}
      std::this_thread::sleep_for(5ms);
    }
    return navigating();
  }

  SystemNode system_;
  NavState mine_;
  NavState seen_;
  Navigator navigator_;
  std::optional<Running> run_;
};

TEST_F(SystemActionsTest, RecoveryNodeIsOneMoreEasyNavNode)
{
  auto & recovery = system_.recovery_node();
  EXPECT_EQ(recovery.name(), "recovery_node");
  for (const auto & [transition, expected] : std::vector<std::pair<crom::Transition, State>>{
    {crom::Transition::Configure, State::Inactive},
    {crom::Transition::Activate, State::Active},
    {crom::Transition::Deactivate, State::Inactive},
    {crom::Transition::Cleanup, State::Unconfigured}})
  {
    ASSERT_TRUE(easynav::make_transition(system_, transition));
    EXPECT_EQ(system_.state(), expected);
    EXPECT_EQ(recovery.state(), expected);
    // Its plugin is there while it is configured, and only then.
    EXPECT_EQ(recovery.get_recovery_manager() != nullptr, expected != State::Unconfigured);
  }
}

TEST_F(SystemActionsTest, AbortMissionEndsItWithAnError)
{
  start_mission();
  system_.abort_mission("localization diverged");

  ASSERT_TRUE(until([&] {return !navigating();}));
  EXPECT_NE(navigator_.state(), Client::State::NAVIGATION_FINISHED);
  EXPECT_EQ(navigator_.client().get_last_control().type, Control::ERROR);
  EXPECT_EQ(navigator_.client().get_last_control().status_message, "localization diverged");
  EXPECT_EQ(value_of<Mission>(seen_, "navigation_state", Mission::ACTIVE), Mission::IDLE);
  EXPECT_TRUE(seen_.get<crom::nav_msgs::msg::Goals>("goals").goals.empty());
  EXPECT_FALSE(system_.is_shutdown_requested()) << "aborting does not shut EasyNav down";
  EXPECT_EQ(system_.state(), State::Active);
  const auto result = run_->end();
  EXPECT_TRUE(result.ok) << result.reason;
}

TEST_F(SystemActionsTest, AbortWithoutMissionDoesNothing)
{
  EXPECT_NO_THROW(system_.abort_mission("before configure"));
  run_.emplace(system_);
  ASSERT_TRUE(run_->wait_for(State::Active));
  ASSERT_TRUE(until([&] {return look(seen_).has("test.recovery.updates");}));
  EXPECT_NO_THROW(system_.abort_mission("no mission"));
  const int updates = value_of<int>(seen_, "test.recovery.updates");
  ASSERT_TRUE(until([&] {return value_of<int>(seen_, "test.recovery.updates") > updates + 5;}));
  EXPECT_EQ(system_.state(), State::Active);
  EXPECT_EQ(value_of<Mission>(seen_, "navigation_state", Mission::ACTIVE), Mission::IDLE);
  // What was asked before it ran is not kept for a mission that comes later.
  ASSERT_TRUE(navigator_.navigate_to(5.0));
  EXPECT_TRUE(still_navigating_after(200ms));
  const auto result = run_->end();
  EXPECT_TRUE(result.ok) << result.reason;
}

TEST_F(SystemActionsTest, HeldProgressDoesNotReachTheGoalUntilReleased)
{
  start_mission();
  system_.hold_mission_progress(true);

  mine_.set("test.robot_pose", robot_at(5.0));
  EXPECT_TRUE(still_navigating_after(500ms));
  EXPECT_EQ(value_of<Mission>(seen_, "navigation_state", Mission::IDLE), Mission::ACTIVE);

  system_.hold_mission_progress(false);
  EXPECT_TRUE(finishes());
}

TEST_F(SystemActionsTest, HoldSurvivesADeactivation)
{
  start_mission();
  system_.hold_mission_progress(true);
  mine_.set("test.robot_pose", robot_at(5.0));

  ASSERT_TRUE(run_->ask(crom::Transition::Deactivate)) << run_->why();
  ASSERT_TRUE(run_->ask(crom::Transition::Activate)) << run_->why();
  EXPECT_TRUE(still_navigating_after(500ms));

  system_.hold_mission_progress(false);
  EXPECT_TRUE(finishes());
}

TEST_F(SystemActionsTest, ReconfigurationReleasesTheHold)
{
  // The recovery system is unloaded on cleanup: it cannot release a hold it left.
  start_mission();
  system_.hold_mission_progress(true);
  mine_.set("test.robot_pose", robot_at(5.0));
  ASSERT_TRUE(still_navigating_after(300ms));

  ASSERT_TRUE(run_->reconfigure()) << run_->why();
  EXPECT_TRUE(finishes());
}

TEST_F(SystemActionsTest, ShutdownRequestKeepsTheFirstReason)
{
  EXPECT_FALSE(system_.is_shutdown_requested());
  EXPECT_EQ(system_.get_shutdown_reason(), "");

  system_.request_shutdown("first");
  system_.request_shutdown("second");
  EXPECT_TRUE(system_.is_shutdown_requested());
  EXPECT_EQ(system_.get_shutdown_reason(), "first");
}

TEST_F(SystemActionsTest, ShutdownRequestWithoutCyclesEndsFinalized)
{
  ASSERT_TRUE(easynav::make_transition(system_, crom::Transition::Configure));
  ASSERT_TRUE(easynav::make_transition(system_, crom::Transition::Activate));
  system_.request_shutdown("broken");

  // The supervision ends the run at once, and everything is taken to Finalized.
  const auto result = system_.run();
  EXPECT_FALSE(result.ok);
  EXPECT_EQ(result.reason, "broken");
  EXPECT_LE(result.nort.whole.steps, 2u);
  for (crom::Component * node : std::initializer_list<crom::Component *>{&system_,
      &system_.controller_node(), &system_.localizer_node(), &system_.maps_manager_node(),
      &system_.planner_node(), &system_.recovery_node(), &system_.sensors_node()})
  {
    EXPECT_EQ(node->state(), State::Finalized) << node->name();
  }
}
