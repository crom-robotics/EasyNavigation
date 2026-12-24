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
/// \brief A mission in progress, and the navigation state it lives in, outlive a full
/// reconfiguration of EasyNav (active -> inactive -> unconfigured -> inactive -> active).

#include <chrono>
#include <limits>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "gtest/gtest.h"

#include "crom/nav_msgs/msg/goals.hpp"
#include "crom/nav_msgs/msg/path.hpp"

#include "easynav_system/SystemNode.hpp"

#include "SystemHarness.hpp"

using namespace std::chrono_literals;
using namespace easynav_system_tests;  // NOLINT(build/namespaces)
using State = crom::State;
using Transition = crom::Transition;
using Goals = crom::nav_msgs::msg::Goals;
using Path = crom::nav_msgs::msg::Path;

// EasyNav with the plugins of the tests, running, with a connected client: the robot is
// where the test says ("test.robot_pose", which the localizer leaves as the robot pose).
class SystemLifecycleMissionTest : public SystemTest
{
protected:
  explicit SystemLifecycleMissionTest(const std::vector<std::string> & of_nodes = {})
  : system_(arguments(of_nodes, Plugins::TEST)), mine_(system_.nav_state().view("test")),
    seen_(system_.nav_state().view("reader"))
  {
  }

  void start()
  {
    set_robot_x(0.0);
    run_.emplace(system_);
    ASSERT_TRUE(run_->wait_for(State::Active));
  }

  void set_robot_x(double x) {mine_.set("test.robot_pose", robot_at(x));}

  // The x of the robot pose every node finds now.
  // NaN until the localizer has left a pose: under load its first cycle may come after
  // EasyNav is active, and a wait for the pose must not end in an exception.
  double robot_x()
  {
    if (!look(seen_).has("robot_pose")) {
      return std::numeric_limits<double>::quiet_NaN();
    }
    return seen_.get<Odometry>("robot_pose").pose.pose.position.x;
  }

  Mission mission() {return value_of<Mission>(seen_, "navigation_state", Mission::IDLE);}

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

  std::vector<State> states()
  {
    return {system_.state(), system_.controller_node().state(), system_.localizer_node().state(),
      system_.maps_manager_node().state(), system_.planner_node().state(),
      system_.recovery_node().state(), system_.sensors_node().state()};
  }

  SystemNode system_;
  NavState mine_;
  NavState seen_;
  Navigator navigator_;
  std::optional<Running> run_;
};

TEST_F(SystemLifecycleMissionTest, MissionSurvivesReconfigurationAndReachesTheGoal)
{
  start();
  ASSERT_TRUE(navigator_.navigate_to(5.0));

  // Halfway there.
  set_robot_x(2.5);
  ASSERT_TRUE(still_navigating_after(300ms));

  // active -> inactive -> unconfigured -> inactive -> active, e.g. to switch a plugin.
  for (const auto & [transition, expected] : std::vector<std::pair<Transition, State>>{
    {Transition::Deactivate, State::Inactive}, {Transition::Cleanup, State::Unconfigured},
    {Transition::Configure, State::Inactive}, {Transition::Activate, State::Active}})
  {
    ASSERT_TRUE(run_->ask(transition)) << run_->why();
    EXPECT_EQ(states(), std::vector<State>(7, expected));
    // The client goes on looking at what arrives between transitions.
    ASSERT_TRUE(still_navigating_after(100ms))
      << "mission interrupted after transition " << static_cast<int>(transition);
  }

  // Neither the goal nor the navigation were cancelled.
  EXPECT_TRUE(still_navigating_after(300ms));
  EXPECT_EQ(mission(), Mission::ACTIVE);
  const Goals goals = look(seen_).get<Goals>("goals");
  ASSERT_EQ(goals.goals.size(), 1u);
  EXPECT_DOUBLE_EQ(goals.goals[0].pose.position.x, 5.0);

  // The robot reaches the goal: the same mission finishes.
  set_robot_x(5.0);
  EXPECT_TRUE(finishes()) << "client state: " << static_cast<int>(navigator_.state());
  EXPECT_EQ(mission(), Mission::IDLE);
}

TEST_F(SystemLifecycleMissionTest, MissionSurvivesRepeatedReconfigurations)
{
  start();
  ASSERT_TRUE(navigator_.navigate_to(5.0));

  for (int i = 1; i <= 3; ++i) {
    set_robot_x(i);
    ASSERT_TRUE(until([&] {return robot_x() == i;}));
    ASSERT_TRUE(run_->ask(Transition::Deactivate)) << run_->why();
    ASSERT_TRUE(run_->ask(Transition::Cleanup)) << run_->why();
    // Nothing of EasyNav is configured: the last pose left in the NavState is still there
    // for the new localizer, and so is the mission.
    EXPECT_DOUBLE_EQ(robot_x(), i);
    EXPECT_EQ(mission(), Mission::ACTIVE);
    ASSERT_TRUE(run_->ask(Transition::Configure)) << run_->why();
    ASSERT_TRUE(run_->ask(Transition::Activate)) << run_->why();
    ASSERT_TRUE(still_navigating_after(200ms)) << "reconfiguration " << i;
    EXPECT_DOUBLE_EQ(robot_x(), i);
  }

  set_robot_x(5.0);
  EXPECT_TRUE(finishes());
}

TEST_F(SystemLifecycleMissionTest, ReconfigurationWithoutMissionThenNewMission)
{
  start();
  ASSERT_TRUE(run_->reconfigure()) << run_->why();
  std::this_thread::sleep_for(200ms);
  EXPECT_EQ(mission(), Mission::IDLE);
  EXPECT_TRUE(look(seen_).get<Goals>("goals").goals.empty());

  ASSERT_TRUE(navigator_.navigate_to(2.0));
  set_robot_x(2.0);
  EXPECT_TRUE(finishes());
}

TEST_F(SystemLifecycleMissionTest, MissionCanBeCancelledAfterReconfiguration)
{
  start();
  ASSERT_TRUE(navigator_.navigate_to(5.0));
  ASSERT_TRUE(run_->reconfigure()) << run_->why();
  ASSERT_TRUE(still_navigating_after(200ms));

  navigator_.client().cancel();
  EXPECT_TRUE(navigator_.wait_for(Client::State::NAVIGATION_CANCELLED));
  EXPECT_EQ(mission(), Mission::IDLE);
  EXPECT_TRUE(look(seen_).get<Goals>("goals").goals.empty());
}

// With another controller ready to be chosen.
class SystemLifecycleMissionPluginsTest : public SystemLifecycleMissionTest
{
protected:
  SystemLifecycleMissionPluginsTest()
  : SystemLifecycleMissionTest(
      {"controller_node:other.plugin:=easynav_system_tests/Controller",
        "controller_node:other.linear:=0.25"})
  {
  }
};

TEST_F(
  SystemLifecycleMissionPluginsTest, ParametersAndPluginsChangedWhileUnconfiguredApplyOnActivation)
{
  start();
  ASSERT_TRUE(navigator_.navigate_to(5.0));

  // Close to the goal, but outside the default position tolerance: not finished.
  set_robot_x(4.2);
  ASSERT_TRUE(still_navigating_after(200ms));
  EXPECT_DOUBLE_EQ(look(seen_).get<double>("goal_tolerance.position"), 0.03);
  ASSERT_TRUE(until([&] {return look(seen_).has("cmd_vel");}));
  EXPECT_DOUBLE_EQ(seen_.get<TwistStamped>("cmd_vel").twist.linear.x, 0.0);

  ASSERT_TRUE(run_->ask(Transition::Deactivate)) << run_->why();
  ASSERT_TRUE(run_->ask(Transition::Cleanup)) << run_->why();
  EXPECT_EQ(system_.controller_node().get_loaded_controller(), "");

  // Unconfigured: change a parameter and a plugin.
  ASSERT_TRUE(run_->set_parameter("/system_node", {"position_tolerance", 1.0})) << run_->why();
  ASSERT_TRUE(
    run_->set_parameter(
      "/controller_node", {"controller_types", std::vector<std::string>{"other"}}))
    << run_->why();
  EXPECT_DOUBLE_EQ(look(seen_).get<double>("goal_tolerance.position"), 0.03)
    << "not until it is configured";

  ASSERT_TRUE(run_->ask(Transition::Configure)) << run_->why();
  EXPECT_EQ(system_.controller_node().get_loaded_controller(), "other");
  EXPECT_DOUBLE_EQ(look(seen_).get<double>("goal_tolerance.position"), 1.0);
  ASSERT_TRUE(run_->ask(Transition::Activate)) << run_->why();

  // Both are in effect, and the same mission goes on: now within tolerance, it finishes.
  EXPECT_TRUE(finishes());
  EXPECT_TRUE(
    until([&] {return look(seen_).get<TwistStamped>("cmd_vel").twist.linear.x == 0.25;}))
    << "the command of the other controller";
}

TEST_F(SystemLifecycleMissionTest, TheNavigationStateOutlivesTheWholeLifeCycle)
{
  start();
  set_robot_x(1.0);
  mine_.set("test.command", command(0.2));
  ASSERT_TRUE(navigator_.navigate_to(5.0));
  ASSERT_TRUE(until([&] {return value_of<Path>(seen_, "path").poses.size() == 2;}));
  ASSERT_TRUE(until([&] {return robot_x() == 1.0;}));

  // What every node left is there in every state EasyNav goes through, and after it ends.
  const auto expect_state_kept = [&](const char * when, bool stopped) {
      SCOPED_TRACE(when);
      look(seen_);
      ASSERT_TRUE(seen_.has("robot_pose") && seen_.has("path") && seen_.has("cmd_vel"));
      EXPECT_DOUBLE_EQ(seen_.get<Odometry>("robot_pose").pose.pose.position.x, 1.0);
      EXPECT_EQ(seen_.get<Mission>("navigation_state"), Mission::ACTIVE);
      EXPECT_FALSE(seen_.get<bool>("navigation_paused"));
      ASSERT_EQ(seen_.get<Goals>("goals").goals.size(), 1u);
      EXPECT_DOUBLE_EQ(seen_.get<Goals>("goals").goals[0].pose.position.x, 5.0);
      EXPECT_DOUBLE_EQ(seen_.get<double>("goal_tolerance.position"), 0.03);
      EXPECT_DOUBLE_EQ(seen_.get<double>("goal_tolerance.height"), 10000.0);
      EXPECT_DOUBLE_EQ(seen_.get<double>("goal_tolerance.yaw"), 0.01);
      ASSERT_EQ(seen_.get<Path>("path").poses.size(), 2u);
      EXPECT_DOUBLE_EQ(seen_.get<Path>("path").poses[1].pose.position.x, 5.0);
      // The command: what the controller asks while it works, the stop it is left with.
      EXPECT_DOUBLE_EQ(seen_.get<TwistStamped>("cmd_vel").twist.linear.x, stopped ? 0.0 : 0.2);
    };
  ASSERT_TRUE(until([&] {return look(seen_).get<TwistStamped>("cmd_vel").twist.linear.x == 0.2;}));
  expect_state_kept("active", false);
  ASSERT_TRUE(run_->ask(Transition::Deactivate)) << run_->why();
  expect_state_kept("inactive", true);
  // Nothing runs: nothing changes in it.
  const std::uint64_t poses = seen_.changes("robot_pose");
  const std::uint64_t paths = seen_.changes("path");
  std::this_thread::sleep_for(100ms);
  EXPECT_EQ(seen_.changes("robot_pose"), poses);
  EXPECT_EQ(seen_.changes("path"), paths);
  ASSERT_TRUE(run_->ask(Transition::Cleanup)) << run_->why();
  expect_state_kept("unconfigured", true);
  ASSERT_TRUE(run_->ask(Transition::Configure)) << run_->why();
  expect_state_kept("inactive again", true);
  ASSERT_TRUE(run_->ask(Transition::Activate)) << run_->why();
  ASSERT_TRUE(until([&] {return look(seen_).get<TwistStamped>("cmd_vel").twist.linear.x == 0.2;}));
  expect_state_kept("active again", false);
  EXPECT_GT(seen_.changes("robot_pose"), poses) << "and the new plugins go on with it";

  const auto result = run_->end();
  EXPECT_TRUE(result.ok) << result.reason;
  expect_state_kept("shut down", true);
  EXPECT_TRUE(navigating()) << "nobody told the client its mission ended";
}
