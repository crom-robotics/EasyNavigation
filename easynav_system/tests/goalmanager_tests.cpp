// Copyright 2025 Intelligent Robotics Lab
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

#include <chrono>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "gtest/gtest.h"

#include "crom/easynav_interfaces/msg/goal_manager_info.hpp"
#include "crom/easynav_interfaces/msg/navigation_control.hpp"
#include "crom/geometry_msgs/msg/pose_stamped.hpp"
#include "crom/nav_msgs/msg/goals.hpp"
#include "crom/nav_msgs/msg/odometry.hpp"

#include "easynav_common/Time.hpp"
#include "easynav_common/testing/Domain.hpp"
#include "easynav_common/types/NavState.hpp"
#include "easynav_system/GoalManager.hpp"
#include "easynav_system/GoalManagerClient.hpp"

using easynav::GoalManager;
using easynav::GoalManagerClient;
using easynav::NavState;
using easynav::testing::in_cycles;
using easynav::testing::Parameters;
using crom::geometry_msgs::msg::PoseStamped;
using Control = crom::easynav_interfaces::msg::NavigationControl;
using Info = crom::easynav_interfaces::msg::GoalManagerInfo;
using Goals = crom::nav_msgs::msg::Goals;
using Odometry = crom::nav_msgs::msg::Odometry;
using ServerState = easynav::GoalManager::State;
using ClientState = easynav::GoalManagerClient::State;

namespace
{

// Cycles (one every millisecond) of a turn of a test: two feedback periods at 20 Hz.
constexpr std::uint64_t kCycles = 100;

crom::Options events()
{
  crom::Options options;
  options.history = 100;
  return options;
}

}  // namespace

// A GoalManager in the component of a system with its view of the navigation state, two
// clients of it, what a tool would use to talk to it and to listen to it without them, and
// the views of the localizer (which gives the robot pose) and of a reader of the state.
class GoalManagerTestCase : public ::testing::Test
{
protected:
  explicit GoalManagerTestCase(const Parameters & parameters = Parameters())
  : system_node_("system_node", "/", parameters.arguments()),
    gm_server_(system_state_, system_node_)
  {
    localizer_state_.set("robot_pose", Odometry());
  }

  // What everybody but the manager does in a cycle: look at what arrived.
  void listen()
  {
    gm_client1_.update();
    gm_client2_.update();
    control_sub_.drain(
      [this](const Control & msg, const crom::SampleInfo &) {controls_.push_back(msg);});
    info_sub_.drain([this](const Info & msg, const crom::SampleInfo &) {infos_.push_back(msg);});
  }

  // Runs `cycles` cycles of the system, one every millisecond.
  void spin(std::uint64_t cycles = kCycles)
  {
    in_cycles(
      system_node_, [&](crom::Cycle & cycle) {
        update(cycle);
        listen();
      }, cycles);
  }

  // A cycle of the system: its view starts it, as SystemNode does.
  void update(crom::Cycle & cycle)
  {
    system_state_.begin_cycle();
    gm_server_.update(cycle, system_state_);
  }

  // The navigation state as another node reads it now.
  NavState & told()
  {
    reader_state_.begin_cycle();
    return reader_state_;
  }

  // The goals another node reads now.
  const Goals & told_goals() {return told().get<Goals>("goals");}

  crom::builtin_interfaces::msg::Time now() {return easynav::to_stamp(client_node1_.now());}

  // A goal 5 m ahead, stamped now.
  PoseStamped goal_ahead()
  {
    PoseStamped goal;
    goal.header.frame_id = "map";
    goal.header.stamp = now();
    goal.pose.position.x = 5.0;
    return goal;
  }

  static PoseStamped goal_at(double x, double y)
  {
    PoseStamped goal;
    goal.header.frame_id = "map";
    goal.pose.position.x = x;
    goal.pose.position.y = y;
    goal.pose.orientation.w = 1.0;
    return goal;
  }

  void set_robot(double x, double y, double z = 0.0)
  {
    Odometry odom;
    odom.pose.pose.position.x = x;
    odom.pose.pose.position.y = y;
    odom.pose.pose.position.z = z;
    odom.pose.pose.orientation.w = 1.0;
    localizer_state_.set("robot_pose", odom);
  }

  // The state of the manager, as it tells it and as the NavState says it.
  ::testing::AssertionResult server_is(ServerState state)
  {
    if (gm_server_.get_state() != state) {
      return ::testing::AssertionFailure() << "the manager is in state " <<
             static_cast<int>(gm_server_.get_state());
    }
    if (!told().has("navigation_state")) {
      return ::testing::AssertionFailure() << "no navigation_state in the NavState";
    }
    const ServerState said = told().get<ServerState>("navigation_state");
    if (said != state) {
      return ::testing::AssertionFailure() << "the NavState says " << static_cast<int>(said);
    }
    return ::testing::AssertionSuccess();
  }

  // Whether the NavState says the mission is paused.
  bool told_paused()
  {
    return told().has("navigation_paused") && told().get<bool>("navigation_paused");
  }

  ::testing::AssertionResult all_idle()
  {
    if (const auto server = server_is(ServerState::IDLE); !server) {
      return server;
    }
    if (gm_client1_.get_state() != ClientState::IDLE ||
      gm_client2_.get_state() != ClientState::IDLE)
    {
      return ::testing::AssertionFailure() << "clients in states " <<
             static_cast<int>(gm_client1_.get_state()) << " and " <<
             static_cast<int>(gm_client2_.get_state());
    }
    return ::testing::AssertionSuccess();
  }

  // The manager pursues `goal` for `client`, whose last news is the feedback of it.
  ::testing::AssertionResult navigating(const GoalManagerClient & client, const PoseStamped & goal)
  {
    if (const auto server = server_is(ServerState::ACTIVE); !server) {
      return server;
    }
    if (client.get_state() != ClientState::ACCEPTED_AND_NAVIGATING) {
      return ::testing::AssertionFailure() << "the client is in state " <<
             static_cast<int>(client.get_state());
    }
    const Goals req_goals = gm_server_.get_goals();
    if (req_goals.header != goal.header || req_goals.header.frame_id != "map") {
      return ::testing::AssertionFailure() << "the goals do not have the header of the goal";
    }
    if (req_goals.goals.size() != 1u || req_goals.goals[0] != goal) {
      return ::testing::AssertionFailure() << "the goals are not the goal requested";
    }
    if (told_goals() != req_goals) {
      return ::testing::AssertionFailure() << "the NavState does not have the goals";
    }
    const auto & last_control = client.get_last_control();
    if (last_control != client.get_feedback()) {
      return ::testing::AssertionFailure() << "the last control message is not the feedback";
    }
    if (last_control.type != Control::FEEDBACK || last_control.user_id != "easynav_system") {
      return ::testing::AssertionFailure() << "the last control message is of type " <<
             static_cast<int>(last_control.type) << " from " << last_control.user_id;
    }
    if (last_control.goals.goals.size() != 1u || last_control.goals.goals != req_goals.goals) {
      return ::testing::AssertionFailure() << "the feedback does not carry the goals";
    }
    return ::testing::AssertionSuccess();
  }

  // The mission of `client` ended, leaving it in `state` with a message of `type` as its
  // last news and its result; the manager is idle and has no goals.
  ::testing::AssertionResult ended(
    const GoalManagerClient & client, ClientState state, std::uint8_t type)
  {
    if (const auto server = server_is(ServerState::IDLE); !server) {
      return server;
    }
    if (client.get_state() != state) {
      return ::testing::AssertionFailure() << "the client is in state " <<
             static_cast<int>(client.get_state());
    }
    if (!gm_server_.get_goals().goals.empty()) {
      return ::testing::AssertionFailure() << "the manager still has goals";
    }
    if (!told_goals().goals.empty()) {
      return ::testing::AssertionFailure() << "the NavState still has goals";
    }
    const auto & last_control = client.get_last_control();
    if (last_control.type != type || last_control.user_id != "easynav_system") {
      return ::testing::AssertionFailure() << "the last control message is of type " <<
             static_cast<int>(last_control.type) << " from " << last_control.user_id;
    }
    const auto & last_result = client.get_result();
    if (last_result.type != type || last_result.user_id != "easynav_system") {
      return ::testing::AssertionFailure() << "the result is of type " <<
             static_cast<int>(last_result.type) << " from " << last_result.user_id;
    }
    return ::testing::AssertionSuccess();
  }

  // A whole mission of `client` that the manager ends as reached; the client is reset.
  void successful_navigation(GoalManagerClient & client)
  {
    const auto goal = goal_ahead();
    client.send_goal(goal);
    spin();
    ASSERT_TRUE(navigating(client, goal));

    spin();
    gm_server_.set_finished();
    spin();
    ASSERT_TRUE(ended(client, ClientState::NAVIGATION_FINISHED, Control::FINISHED));
    ASSERT_EQ(gm_server_.get_goals().header.frame_id, "");

    client.reset();
    ASSERT_TRUE(all_idle());
  }

  bool received(std::uint8_t type) const
  {
    return std::any_of(
      controls_.begin(), controls_.end(), [type](const Control & msg) {return msg.type == type;});
  }

  int count(std::uint8_t status) const
  {
    return static_cast<int>(std::count_if(
             infos_.begin(), infos_.end(),
             [status](const auto & i) {return i.status == status;}));
  }

  static constexpr std::uint8_t kActive = Info::ACTIVE;
  static constexpr std::uint8_t kIdle = Info::IDLE;

  easynav::testing::Domain domain_;
  crom::Component system_node_;
  crom::Component client_node1_ {"client_node1", "/", Parameters().arguments()};
  crom::Component client_node2_ {"client_node2", "/", Parameters().arguments()};
  // The state of the navigation and three views of it: the system's (the manager writes as
  // it), the localizer's and that of whoever reads what the manager leaves.
  NavState nav_state_;
  NavState system_state_ {nav_state_.view("system_node")};
  NavState localizer_state_ {nav_state_.view("localizer_node")};
  NavState reader_state_ {nav_state_.view("planner_node")};
  GoalManager gm_server_;
  GoalManagerClient gm_client1_ {client_node1_};
  GoalManagerClient gm_client2_ {client_node2_};
  // A tool that is no GoalManagerClient: goal poses (as RViz), raw control messages, and
  // everything said on the control and info topics.
  crom::Component tool_node_ {"tool_node", "/", Parameters().arguments()};
  crom::Out<PoseStamped> pose_pub_ {tool_node_.connect_out<PoseStamped>("goal_pose", events())};
  crom::Out<Control> control_pub_ {tool_node_.connect_out<Control>("easynav_control", events())};
  crom::In<Control> control_sub_ {tool_node_.connect_in<Control>("easynav_control")};
  crom::In<Info> info_sub_ {tool_node_.connect_in<Info>("easynav_manager_info")};
  std::vector<Control> controls_;
  std::vector<Info> infos_;
};

TEST_F(GoalManagerTestCase, initpose_topic)
{
  ASSERT_TRUE(server_is(ServerState::IDLE));

  // Navigation 1 succesfull
  const auto goal = goal_ahead();
  pose_pub_.set(goal);
  spin();

  ASSERT_TRUE(server_is(ServerState::ACTIVE));

  Goals req_goals = gm_server_.get_goals();
  ASSERT_EQ(req_goals.goals.size(), 1u);
  ASSERT_EQ(req_goals.goals[0], goal);
  ASSERT_EQ(req_goals.header.frame_id, "map");
  ASSERT_EQ(req_goals.header.stamp, goal.header.stamp);

  ASSERT_FALSE(controls_.empty());
  ASSERT_EQ(controls_.back().type, Control::FEEDBACK);
  ASSERT_EQ(controls_.back().user_id, std::string("easynav_system"));
  ASSERT_EQ(controls_.back().goals.goals.size(), 1u);
  ASSERT_EQ(controls_.back().goals.goals, req_goals.goals);

  spin();
  gm_server_.set_finished();
  spin();

  ASSERT_TRUE(server_is(ServerState::IDLE));
  req_goals = gm_server_.get_goals();
  ASSERT_TRUE(req_goals.goals.empty());

  ASSERT_EQ(controls_.back().type, Control::FINISHED);
  ASSERT_EQ(controls_.back().user_id, std::string("easynav_system"));
}

TEST_F(GoalManagerTestCase, initpose_topic_with_preempt)
{
  ASSERT_TRUE(all_idle());

  // Navigation 1 succesfull
  auto goal = goal_ahead();
  gm_client1_.send_goal(goal);
  spin();

  ASSERT_TRUE(navigating(gm_client1_, goal));

  spin();

  // Navigation 2 preempt
  goal.pose.position.x = 6.0;
  pose_pub_.set(goal);
  spin();

  ASSERT_TRUE(server_is(ServerState::ACTIVE));
  ASSERT_EQ(gm_client1_.get_state(), ClientState::NAVIGATION_CANCELLED);

  Goals req_goals = gm_server_.get_goals();
  ASSERT_EQ(req_goals.goals.size(), 1u);
  ASSERT_EQ(req_goals.goals[0], goal);
  ASSERT_EQ(req_goals.header.frame_id, "map");

  ASSERT_EQ(controls_.back().type, Control::FEEDBACK);
  ASSERT_EQ(controls_.back().user_id, std::string("easynav_system"));
  ASSERT_EQ(controls_.back().goals.goals.size(), 1u);
  ASSERT_EQ(controls_.back().goals.goals, req_goals.goals);

  spin();
  gm_server_.set_finished();
  spin();

  ASSERT_TRUE(server_is(ServerState::IDLE));
  req_goals = gm_server_.get_goals();
  ASSERT_TRUE(req_goals.goals.empty());

  ASSERT_EQ(controls_.back().type, Control::FINISHED);
  ASSERT_EQ(controls_.back().user_id, std::string("easynav_system"));

  gm_client1_.reset();
  ASSERT_TRUE(all_idle());
}

TEST_F(GoalManagerTestCase, the_keys_are_in_the_nav_state_from_the_start_with_their_types)
{
  NavState & state = told();
  ASSERT_TRUE(state.has("navigation_state"));
  ASSERT_TRUE(state.has("navigation_paused"));
  ASSERT_TRUE(state.has("goals"));
  ASSERT_TRUE(state.has("goal_tolerance.position"));
  ASSERT_TRUE(state.has("goal_tolerance.height"));
  ASSERT_TRUE(state.has("goal_tolerance.yaw"));

  EXPECT_EQ(state.get<ServerState>("navigation_state"), ServerState::IDLE);
  EXPECT_FALSE(state.get<bool>("navigation_paused"));
  EXPECT_TRUE(state.get<Goals>("goals").goals.empty());
  EXPECT_DOUBLE_EQ(state.get<double>("goal_tolerance.position"), 0.03);
  EXPECT_DOUBLE_EQ(state.get<double>("goal_tolerance.height"), 10000.0);
  EXPECT_DOUBLE_EQ(state.get<double>("goal_tolerance.yaw"), 0.01);

  // Each key has the type official EasyNav gives it, and no other.
  EXPECT_THROW(state.get<int>("navigation_state"), std::runtime_error);
  EXPECT_THROW(state.get<ServerState>("navigation_paused"), std::runtime_error);
  EXPECT_THROW(state.get<float>("goal_tolerance.position"), std::runtime_error);

  // No topic stands for the goals or the pose any more.
  auto goals_in = tool_node_.connect_in<Goals>("/goals");
  auto pose_out = tool_node_.connect_out<Odometry>("/odometry/filtered");
  EXPECT_EQ(goals_in.writers(), 0u);
  EXPECT_EQ(pose_out.readers(), 0u);
  EXPECT_GT(control_pub_.readers(), 0u) << "the control topic is still attended";
}

TEST_F(GoalManagerTestCase, only_the_manager_writes_its_keys)
{
  EXPECT_THROW(reader_state_.set("navigation_state", ServerState::ACTIVE), std::runtime_error);
  EXPECT_THROW(reader_state_.set("navigation_paused", true), std::runtime_error);
  EXPECT_THROW(reader_state_.set("goals", Goals()), std::runtime_error);
  EXPECT_THROW(reader_state_.set("goal_tolerance.position", 1.0), std::runtime_error);
  EXPECT_THROW(reader_state_.set("goal_tolerance.height", 1.0), std::runtime_error);
  EXPECT_THROW(reader_state_.set("goal_tolerance.yaw", 1.0), std::runtime_error);

  // And it writes nothing else: the pose is the localizer's.
  spin();
  EXPECT_NO_THROW(localizer_state_.set("robot_pose", Odometry()));
  EXPECT_TRUE(server_is(ServerState::IDLE));
}

TEST_F(GoalManagerTestCase, the_state_is_shown_in_the_dump_of_the_nav_state)
{
  EXPECT_NE(told().debug_string().find("navigation_state = State IDLE"), std::string::npos) <<
    told().debug_string();

  gm_client1_.send_goal(goal_ahead());
  spin();
  EXPECT_NE(told().debug_string().find("navigation_state = State ACTIVE"), std::string::npos) <<
    told().debug_string();
  EXPECT_NE(told().debug_string().find("navigation_paused = false"), std::string::npos);
}

TEST_F(GoalManagerTestCase, the_goals_are_in_the_nav_state_whenever_they_change)
{
  // There when the manager is made: no goals.
  ASSERT_TRUE(told().has("goals"));
  EXPECT_TRUE(told_goals().goals.empty());

  // A goal: in the NavState in the very update that accepts it.
  const auto goal = goal_ahead();
  Control request;
  request.type = Control::REQUEST;
  request.user_id = "a_client";
  request.goals.header = goal.header;
  request.goals.goals = {goal};
  control_pub_.set(request);
  spin(1);
  ASSERT_EQ(told_goals().goals.size(), 1u);
  EXPECT_EQ(told_goals().goals[0], goal);
  EXPECT_EQ(told_goals().header, goal.header);
  EXPECT_TRUE(server_is(ServerState::ACTIVE));

  // Nothing changes: the same goals, however many cycles.
  spin();
  EXPECT_EQ(told_goals(), gm_server_.get_goals());
  ASSERT_EQ(told_goals().goals.size(), 1u);

  // Another goal of the same client replaces it.
  request.goals.goals[0].pose.position.x = 7.0;
  request.seq = 2;
  control_pub_.set(request);
  spin(1);
  ASSERT_EQ(told_goals().goals.size(), 1u);
  EXPECT_DOUBLE_EQ(told_goals().goals[0].pose.position.x, 7.0);

  // Ended outside update(): no goals from the next update on.
  gm_server_.set_finished();
  ASSERT_EQ(told_goals().goals.size(), 1u) << "the NavState is told in update()";
  spin(1);
  EXPECT_TRUE(told_goals().goals.empty());
  EXPECT_EQ(told_goals().header.frame_id, "");
  EXPECT_TRUE(server_is(ServerState::IDLE));
}

TEST_F(GoalManagerTestCase, a_new_manager_leaves_no_goals_of_a_previous_one)
{
  gm_client1_.send_goal(goal_ahead());
  spin();
  gm_client1_.pause();
  spin();
  ASSERT_EQ(told_goals().goals.size(), 1u);
  ASSERT_TRUE(server_is(ServerState::ACTIVE));
  ASSERT_TRUE(told_paused());

  // Another manager on the same state (a system made again): the NavState outlived the
  // first one, and what it held of its mission is not followed any more.
  crom::Component other_system("system_node", "/", Parameters().arguments());
  NavState other_state = nav_state_.view("system_node");
  GoalManager other(other_state, other_system);
  EXPECT_TRUE(told_goals().goals.empty());
  EXPECT_EQ(told().get<ServerState>("navigation_state"), ServerState::IDLE);
  EXPECT_FALSE(told_paused());

  gm_server_.set_finished();
  spin();
  gm_client1_.reset();
}

TEST_F(GoalManagerTestCase, the_navigation_state_follows_the_mission)
{
  // There when the manager is made: no mission, not paused.
  ASSERT_TRUE(server_is(ServerState::IDLE));
  ASSERT_TRUE(told().has("navigation_paused"));
  EXPECT_FALSE(told_paused());
  spin();
  EXPECT_TRUE(server_is(ServerState::IDLE)) << "nothing changed";

  gm_client1_.send_goal(goal_ahead());
  spin();
  EXPECT_TRUE(server_is(ServerState::ACTIVE));
  spin();
  EXPECT_TRUE(server_is(ServerState::ACTIVE)) << "a mission going on is no change";

  // Ended outside update(): the manager knows at once, the NavState from the next update.
  gm_server_.set_finished();
  EXPECT_EQ(gm_server_.get_state(), ServerState::IDLE);
  EXPECT_EQ(told().get<ServerState>("navigation_state"), ServerState::ACTIVE);
  spin(1);
  EXPECT_TRUE(server_is(ServerState::IDLE));
  gm_client1_.reset();

  // Every way a mission ends leaves IDLE, no pause and no goals.
  const std::vector<std::string> ways = {"failed", "error", "cancel", "reached"};
  for (const auto & way : ways) {
    gm_client1_.send_goal(goal_ahead());
    spin();
    gm_client1_.pause();
    spin();
    ASSERT_TRUE(server_is(ServerState::ACTIVE)) << way;
    ASSERT_TRUE(told_paused()) << way;
    if (way == "failed") {
      gm_server_.set_failed("no way");
    } else if (way == "error") {
      gm_server_.set_error("broken");
    } else if (way == "cancel") {
      gm_client1_.cancel();
    } else {
      set_robot(5.0, 0.0);
    }
    spin();
    EXPECT_TRUE(server_is(ServerState::IDLE)) << way;
    EXPECT_FALSE(told_paused()) << way;
    EXPECT_TRUE(told_goals().goals.empty()) << way;
    gm_client1_.reset();
    set_robot(0.0, 0.0);
  }
}

// A view keeps still what it read: a node sees the state of the mission of its own cycle.
TEST_F(GoalManagerTestCase, a_reader_sees_the_mission_change_at_its_next_cycle)
{
  NavState controller = nav_state_.view("controller_node");
  controller.begin_cycle();
  ASSERT_EQ(controller.get<ServerState>("navigation_state"), ServerState::IDLE);
  ASSERT_TRUE(controller.get<Goals>("goals").goals.empty());

  gm_client1_.send_goal(goal_ahead());
  spin();
  EXPECT_EQ(controller.get<ServerState>("navigation_state"), ServerState::IDLE);
  EXPECT_TRUE(controller.get<Goals>("goals").goals.empty());

  controller.begin_cycle();
  EXPECT_EQ(controller.get<ServerState>("navigation_state"), ServerState::ACTIVE);
  EXPECT_EQ(controller.get<Goals>("goals").goals.size(), 1u);
}

TEST(GoalManagerTolerances, the_tolerances_of_its_parameters_are_in_the_nav_state)
{
  easynav::testing::Domain domain;
  crom::Component system(
    "system_node", "/",
    Parameters().set("position_tolerance", 0.3).set("height_tolerance", 0.4)
    .set("angle_tolerance", 0.5).arguments());
  NavState nav_state;
  NavState system_state = nav_state.view("system_node");
  NavState controller = nav_state.view("controller_node");
  GoalManager manager(system_state, system);
  EXPECT_EQ(controller.get<ServerState>("navigation_state"), ServerState::IDLE);
  EXPECT_DOUBLE_EQ(controller.get<double>("goal_tolerance.position"), 0.3);
  EXPECT_DOUBLE_EQ(controller.get<double>("goal_tolerance.height"), 0.4);
  EXPECT_DOUBLE_EQ(controller.get<double>("goal_tolerance.yaw"), 0.5);

  // They stay through the updates, with and without a mission.
  system_state.set("robot_pose", Odometry());
  crom::Component tool("tool_node", "/", Parameters().arguments());
  auto goal_pub = tool.connect_out<PoseStamped>("goal_pose", events());
  PoseStamped goal;
  goal.pose.position.x = 5.0;
  goal_pub.set(goal);
  in_cycles(
    system, [&](crom::Cycle & cycle) {
      system_state.begin_cycle();
      manager.update(cycle, system_state);
    }, 10);
  controller.begin_cycle();
  ASSERT_EQ(controller.get<ServerState>("navigation_state"), ServerState::ACTIVE);
  EXPECT_DOUBLE_EQ(controller.get<double>("goal_tolerance.position"), 0.3);
  EXPECT_DOUBLE_EQ(controller.get<double>("goal_tolerance.height"), 0.4);
  EXPECT_DOUBLE_EQ(controller.get<double>("goal_tolerance.yaw"), 0.5);

  // A configure reads them again, and the mission goes on untouched.
  manager.read_parameters(system_state);
  controller.begin_cycle();
  EXPECT_DOUBLE_EQ(controller.get<double>("goal_tolerance.position"), 0.3);
  EXPECT_DOUBLE_EQ(controller.get<double>("goal_tolerance.height"), 0.4);
  EXPECT_DOUBLE_EQ(controller.get<double>("goal_tolerance.yaw"), 0.5);
  EXPECT_EQ(controller.get<ServerState>("navigation_state"), ServerState::ACTIVE);
  EXPECT_EQ(controller.get<Goals>("goals").goals.size(), 1u);
  EXPECT_EQ(manager.get_state(), ServerState::ACTIVE);
}

// A wrong "update_frequency" falls back to 20 Hz, and the tolerances are told all the same.
TEST(GoalManagerTolerances, a_wrong_update_frequency_does_not_keep_the_tolerances_out)
{
  for (const double frequency : {0.0, -5.0}) {
    easynav::testing::Domain domain;
    crom::Component system(
      "system_node", "/",
      Parameters().set("update_frequency", frequency).set("position_tolerance", 0.2).arguments());
    NavState nav_state;
    GoalManager manager(nav_state, system);
    EXPECT_DOUBLE_EQ(nav_state.get<double>("goal_tolerance.position"), 0.2) << frequency;
    EXPECT_DOUBLE_EQ(nav_state.get<double>("goal_tolerance.yaw"), 0.01) << frequency;
  }
}

// Without a pose of the robot a mission is accepted and waits: no feedback, no progress.
TEST(GoalManagerRobotPose, a_mission_waits_for_the_robot_pose_in_the_nav_state)
{
  easynav::testing::Domain domain;
  crom::Component system("system_node", "/", Parameters().arguments());
  crom::Component tool("tool_node", "/", Parameters().arguments());
  auto goal_pub = tool.connect_out<PoseStamped>("goal_pose", events());
  auto control_sub = tool.connect_in<Control>("easynav_control");
  auto info_sub = tool.connect_in<Info>("easynav_manager_info");
  NavState nav_state;
  NavState system_state = nav_state.view("system_node");
  NavState localizer_state = nav_state.view("localizer_node");
  GoalManager manager(system_state, system);
  ASSERT_FALSE(nav_state.has("robot_pose")) << "the manager does not write the pose";

  std::vector<Control> controls;
  std::vector<Info> infos;
  const auto spin = [&](std::uint64_t cycles) {
      in_cycles(
        system, [&](crom::Cycle & cycle) {
          system_state.begin_cycle();
          manager.update(cycle, system_state);
          control_sub.drain(
            [&](const Control & msg, const crom::SampleInfo &) {controls.push_back(msg);});
          info_sub.drain([&](const Info & msg, const crom::SampleInfo &) {infos.push_back(msg);});
        }, cycles);
    };
  const auto count = [&](std::uint8_t type) {
      return std::count_if(
        controls.begin(), controls.end(), [type](const Control & msg) {return msg.type == type;});
    };

  PoseStamped goal;
  goal.header.frame_id = "map";
  goal.pose.position.x = 2.0;
  goal.pose.orientation.w = 1.0;
  goal_pub.set(goal);
  spin(kCycles);
  ASSERT_EQ(manager.get_state(), ServerState::ACTIVE);
  EXPECT_EQ(count(Control::ACCEPT), 1);
  EXPECT_EQ(count(Control::FEEDBACK), 0);
  EXPECT_TRUE(infos.empty());
  // The mission is in the NavState all the same: the planner can start on it.
  EXPECT_EQ(system_state.get<ServerState>("navigation_state"), ServerState::ACTIVE);
  ASSERT_EQ(system_state.get<Goals>("goals").goals.size(), 1u);
  EXPECT_FALSE(nav_state.has("robot_pose"));

  // The localizer gives a pose: feedback with it, and progress.
  Odometry odom;
  odom.header.frame_id = "map";
  odom.header.stamp.sec = 12;
  odom.pose.pose.position.x = 0.5;
  odom.pose.pose.position.y = 0.25;
  odom.pose.pose.orientation.w = 1.0;
  localizer_state.set("robot_pose", odom);
  spin(kCycles);
  ASSERT_GT(count(Control::FEEDBACK), 0);
  const Control & feedback = controls.back();
  ASSERT_EQ(feedback.type, Control::FEEDBACK);
  EXPECT_EQ(feedback.current_pose.header, odom.header);
  EXPECT_EQ(feedback.current_pose.pose, odom.pose.pose);
  EXPECT_NEAR(feedback.distance_to_goal, std::hypot(1.5, 0.25), 1e-6);
  ASSERT_FALSE(infos.empty());
  EXPECT_NEAR(infos.back().position_distance, std::hypot(1.5, 0.25), 1e-6);

  // The pose of each cycle is the one used: the goal is reached when the localizer says so.
  odom.pose.pose.position.x = 2.0;
  odom.pose.pose.position.y = 0.0;
  localizer_state.set("robot_pose", odom);
  spin(2);
  EXPECT_EQ(manager.get_state(), ServerState::IDLE);
  EXPECT_EQ(count(Control::FINISHED), 1);
  EXPECT_EQ(system_state.get<ServerState>("navigation_state"), ServerState::IDLE);
  EXPECT_TRUE(system_state.get<Goals>("goals").goals.empty());
}

// The manager reads the pose of its view: it is the system that starts the cycle of it.
TEST_F(GoalManagerTestCase, the_pose_used_is_the_one_of_the_view_of_the_cycle)
{
  set_robot(0.0, 0.0);
  gm_client1_.send_goal(goal_at(1.0, 0.0));
  spin();
  ASSERT_TRUE(server_is(ServerState::ACTIVE));

  // The robot arrives, but the view of the system is not started again: nothing reached.
  set_robot(1.0, 0.0);
  in_cycles(
    system_node_, [&](crom::Cycle & cycle) {gm_server_.update(cycle, system_state_);}, 5);
  EXPECT_EQ(gm_server_.get_state(), ServerState::ACTIVE);

  spin(1);
  EXPECT_TRUE(server_is(ServerState::IDLE));
}

TEST_F(GoalManagerTestCase, simple_nav_node)
{
  auto & gm_client = gm_client1_;
  ASSERT_TRUE(all_idle());

  // Navigation 1 succesfull
  ASSERT_NO_FATAL_FAILURE(successful_navigation(gm_client));

  // Navigation 2 succesfull
  ASSERT_NO_FATAL_FAILURE(successful_navigation(gm_client));

  // Navigation 3 : Refresh goal position
  auto goal = goal_ahead();
  gm_client.send_goal(goal);
  spin();
  ASSERT_TRUE(navigating(gm_client, goal));

  gm_client.send_goal(goal);
  spin();
  gm_client.send_goal(goal);
  spin();
  ASSERT_TRUE(navigating(gm_client, goal));

  gm_server_.set_finished();
  spin();
  ASSERT_TRUE(ended(gm_client, ClientState::NAVIGATION_FINISHED, Control::FINISHED));

  gm_client.reset();
  ASSERT_TRUE(all_idle());

  // Navigation 4 : Cancel Navigation from Client
  goal = goal_ahead();
  gm_client.send_goal(goal);
  spin();
  ASSERT_TRUE(navigating(gm_client, goal));
  ASSERT_EQ(told_goals().goals.size(), 1u) << "the planner sees the goal it is going to";

  gm_client.cancel();
  spin();
  ASSERT_TRUE(ended(gm_client, ClientState::NAVIGATION_CANCELLED, Control::CANCELLED));

  // What the planner reads, the NavState's "goals", must also reflect the cancellation,
  // not just the server's internal goals: a CANCEL clears them while it is attended, before
  // the rest of update() sees the transition, so a guard keyed off the goals alone would
  // skip the write and leave "goals" stuck on the last non-empty value.
  const auto nav_state_goals = told_goals();
  ASSERT_TRUE(nav_state_goals.goals.empty());

  gm_client.reset();
  ASSERT_TRUE(all_idle());

  // Navigation 5 succesfull
  ASSERT_NO_FATAL_FAILURE(successful_navigation(gm_client));

  // Navigation 6 : Navigation failed
  goal = goal_ahead();
  gm_client.send_goal(goal);
  spin();
  ASSERT_TRUE(navigating(gm_client, goal));

  gm_server_.set_failed("Reason 1");
  spin();
  ASSERT_TRUE(ended(gm_client, ClientState::NAVIGATION_FAILED, Control::FAILED));
  ASSERT_EQ(gm_client.get_result().status_message, "Reason 1");

  gm_client.reset();
  ASSERT_TRUE(all_idle());

  // Navigation 7 succesfull
  ASSERT_NO_FATAL_FAILURE(successful_navigation(gm_client));

  // Navigation 8 : Navigation error
  goal = goal_ahead();
  gm_client.send_goal(goal);
  spin();
  ASSERT_TRUE(navigating(gm_client, goal));

  gm_server_.set_error("Reason 2");
  spin();
  ASSERT_TRUE(ended(gm_client, ClientState::ERROR, Control::ERROR));
  ASSERT_EQ(gm_server_.get_goals().header.frame_id, "");
  ASSERT_EQ(gm_client.get_result().status_message, "Reason 2");

  gm_client.reset();
  ASSERT_TRUE(all_idle());

  // Navigation 9 succesfull
  ASSERT_NO_FATAL_FAILURE(successful_navigation(gm_client));
}

TEST_F(GoalManagerTestCase, two_clients)
{
  ASSERT_TRUE(all_idle());

  // Navigation 1 succesfull client 1
  auto goal = goal_ahead();
  gm_client1_.send_goal(goal);
  spin();

  ASSERT_TRUE(navigating(gm_client1_, goal));
  ASSERT_EQ(gm_client2_.get_state(), ClientState::IDLE);

  spin();
  gm_server_.set_finished();
  spin();

  ASSERT_TRUE(ended(gm_client1_, ClientState::NAVIGATION_FINISHED, Control::FINISHED));
  ASSERT_EQ(gm_client2_.get_state(), ClientState::IDLE);

  gm_client1_.reset();
  ASSERT_TRUE(all_idle());

  // Navigation 2 succesfull client 2
  gm_client2_.send_goal(goal);
  spin();

  ASSERT_TRUE(navigating(gm_client2_, goal));
  ASSERT_EQ(gm_client1_.get_state(), ClientState::IDLE);

  spin();
  gm_server_.set_finished();
  spin();

  ASSERT_TRUE(ended(gm_client2_, ClientState::NAVIGATION_FINISHED, Control::FINISHED));
  ASSERT_EQ(gm_client1_.get_state(), ClientState::IDLE);

  gm_client2_.reset();
  ASSERT_TRUE(all_idle());

  // Navigation 3 succesfull client 2 and client 1 cancelling
  gm_client2_.send_goal(goal);
  spin();

  ASSERT_TRUE(navigating(gm_client2_, goal));
  ASSERT_EQ(gm_client1_.get_state(), ClientState::IDLE);

  spin();
  gm_client1_.cancel();
  spin();

  ASSERT_TRUE(server_is(ServerState::ACTIVE));
  ASSERT_EQ(gm_client2_.get_state(), ClientState::ACCEPTED_AND_NAVIGATING);
  ASSERT_EQ(gm_client1_.get_state(), ClientState::IDLE);

  gm_server_.set_finished();
  spin();

  ASSERT_TRUE(ended(gm_client2_, ClientState::NAVIGATION_FINISHED, Control::FINISHED));
  ASSERT_EQ(gm_client1_.get_state(), ClientState::IDLE);

  gm_client2_.reset();
  gm_client1_.reset();
  ASSERT_TRUE(all_idle());

  // Navigation 4 Preempt from different clients
  gm_client2_.send_goal(goal);
  spin();

  ASSERT_TRUE(navigating(gm_client2_, goal));
  ASSERT_EQ(gm_client1_.get_state(), ClientState::IDLE);

  spin();
  gm_client1_.send_goal(goal);
  spin();

  ASSERT_TRUE(server_is(ServerState::ACTIVE));
  ASSERT_EQ(gm_client1_.get_state(), ClientState::ACCEPTED_AND_NAVIGATING);
  ASSERT_EQ(gm_client2_.get_state(), ClientState::NAVIGATION_CANCELLED);

  gm_server_.set_finished();
  spin();

  ASSERT_TRUE(ended(gm_client1_, ClientState::NAVIGATION_FINISHED, Control::FINISHED));
  ASSERT_EQ(gm_client2_.get_state(), ClientState::NAVIGATION_CANCELLED);

  const auto last_result2 = gm_client2_.get_result();
  ASSERT_EQ(last_result2.type, Control::CANCELLED);
  ASSERT_EQ(last_result2.user_id, std::string("easynav_system"));
  ASSERT_EQ(last_result2.status_message, std::string("Navigation preempted by others"));

  gm_client2_.reset();
  gm_client1_.reset();
  ASSERT_TRUE(all_idle());
}

TEST_F(GoalManagerTestCase, default_update_frequency)
{
  // Declared by the manager: asking again gives the value it has, whatever default is given.
  ASSERT_DOUBLE_EQ(system_node_.param("update_frequency", 1.0).get(), 20.0);
}

// A manager whose "update_frequency" is not the default.
class GoalManagerAt10HzTest : public GoalManagerTestCase
{
protected:
  static constexpr double kFrequency = 10.0;

  GoalManagerAt10HzTest()
  : GoalManagerTestCase(Parameters().set("update_frequency", kFrequency)) {}
};

TEST_F(GoalManagerAt10HzTest, update_respects_frequency_limit)
{
  auto goal = goal_ahead();
  goal.pose.position.x = 1000.0;  // Far enough to never be reached during the test.
  pose_pub_.set(goal);

  // Warm-up: get GoalManager into ACTIVE state.
  spin(500);
  ASSERT_EQ(gm_server_.get_state(), ServerState::ACTIVE);

  // update() runs a thousand times per second; only kFrequency of them per second
  // should actually go through and publish feedback.
  controls_.clear();
  const std::uint64_t window_ms = 600;
  spin(window_ms);
  const auto feedback_count = std::count_if(
    controls_.begin(), controls_.end(),
    [](const Control & msg) {return msg.type == Control::FEEDBACK;});

  const int expected = static_cast<int>(kFrequency * static_cast<double>(window_ms) / 1000.0);
  ASSERT_GE(feedback_count, expected - 2);
  ASSERT_LE(feedback_count, expected + 2);
}

TEST_F(GoalManagerTestCase, PauseAndResumeCycle)
{
  auto & gm_client = gm_client1_;
  ASSERT_FALSE(gm_server_.is_paused());
  ASSERT_TRUE(told().has("navigation_paused"));
  ASSERT_FALSE(told_paused());
  ASSERT_FALSE(gm_client.is_paused());

  gm_client.send_goal(goal_ahead());
  spin();
  ASSERT_EQ(gm_client.get_state(), ClientState::ACCEPTED_AND_NAVIGATING);

  gm_client.pause();
  spin();

  ASSERT_TRUE(gm_server_.is_paused());
  ASSERT_TRUE(told_paused());
  ASSERT_TRUE(gm_client.is_paused());
  // Pausing must not touch the navigation/goal state itself.
  ASSERT_EQ(gm_server_.get_state(), ServerState::ACTIVE);
  ASSERT_EQ(gm_client.get_state(), ClientState::ACCEPTED_AND_NAVIGATING);

  gm_client.resume();
  spin();

  ASSERT_FALSE(gm_server_.is_paused());
  ASSERT_FALSE(told_paused());
  ASSERT_FALSE(gm_client.is_paused());
  ASSERT_EQ(gm_client.get_state(), ClientState::ACCEPTED_AND_NAVIGATING);
}

TEST_F(GoalManagerTestCase, PauseRejectedWhenIdle)
{
  ASSERT_EQ(gm_server_.get_state(), ServerState::IDLE);

  Control pause_msg;
  pause_msg.type = Control::PAUSE;
  pause_msg.user_id = "some_client";
  control_pub_.set(pause_msg);
  spin();

  ASSERT_FALSE(controls_.empty());
  ASSERT_EQ(controls_.back().type, Control::REJECT);
  ASSERT_FALSE(gm_server_.is_paused());
  ASSERT_FALSE(told_paused());
}

TEST_F(GoalManagerTestCase, PauseAcceptedFromThirdPartyClient)
{
  // Unlike CANCEL, PAUSE/RESUME are not restricted to the goal's owner: an
  // operator tool or a fleet-level conflict monitor -- represented here by
  // gm_client2_, which never sent any goal of its own -- must be able to
  // pause/resume whatever navigation gm_client1_ currently has active.
  gm_client1_.send_goal(goal_ahead());
  spin();

  ASSERT_EQ(gm_client1_.get_state(), ClientState::ACCEPTED_AND_NAVIGATING);
  ASSERT_EQ(gm_client2_.get_state(), ClientState::IDLE);

  gm_client2_.pause();
  spin();

  ASSERT_TRUE(gm_server_.is_paused());
  ASSERT_TRUE(told_paused());
  ASSERT_TRUE(gm_client2_.is_paused());
  // The requester's own goal-ownership state must stay untouched.
  ASSERT_EQ(gm_client2_.get_state(), ClientState::IDLE);
  // The owning client is not the one who paused, but the effect is still global.
  ASSERT_EQ(gm_client1_.get_state(), ClientState::ACCEPTED_AND_NAVIGATING);

  gm_client2_.resume();
  spin();

  ASSERT_FALSE(gm_server_.is_paused());
  ASSERT_FALSE(told_paused());
  ASSERT_FALSE(gm_client2_.is_paused());
}

TEST_F(GoalManagerTestCase, PauseFlagResetOnCancelAndFinish)
{
  auto & gm_client = gm_client1_;
  gm_client.send_goal(goal_ahead());
  spin();
  ASSERT_EQ(gm_client.get_state(), ClientState::ACCEPTED_AND_NAVIGATING);

  gm_client.pause();
  spin();
  ASSERT_TRUE(gm_server_.is_paused());

  // Cancelling a paused navigation must clear the pause flag too.
  gm_client.cancel();
  spin();

  ASSERT_EQ(gm_server_.get_state(), ServerState::IDLE);
  ASSERT_FALSE(gm_server_.is_paused());
  ASSERT_FALSE(told_paused());

  gm_client.reset();

  // A brand new goal must start unpaused.
  gm_client.send_goal(goal_ahead());
  spin();

  ASSERT_EQ(gm_client.get_state(), ClientState::ACCEPTED_AND_NAVIGATING);
  ASSERT_FALSE(gm_server_.is_paused());
  ASSERT_FALSE(told_paused());

  gm_client.pause();
  spin();
  ASSERT_TRUE(gm_server_.is_paused());

  // Finishing a paused navigation must also clear the pause flag.
  gm_server_.set_finished();
  spin();

  ASSERT_EQ(gm_server_.get_state(), ServerState::IDLE);
  ASSERT_FALSE(gm_server_.is_paused());
  ASSERT_FALSE(told_paused());
}

TEST_F(GoalManagerTestCase, FinalInfoPublishedWhenMissionEnds)
{
  // Info is throttled while navigating, but the end of the mission is always published.
  auto goal = goal_at(1.0, 0.0);
  goal.header.stamp = now();
  pose_pub_.set(goal);

  spin();
  ASSERT_EQ(gm_server_.get_state(), ServerState::ACTIVE);
  ASSERT_FALSE(infos_.empty());
  ASSERT_EQ(infos_.back().status, kActive);

  // Arrival: last info is IDLE, no goals, last distance.
  set_robot(0.99, 0.0);

  spin();
  ASSERT_EQ(gm_server_.get_state(), ServerState::IDLE);
  ASSERT_EQ(infos_.back().status, kIdle);
  ASSERT_TRUE(infos_.back().goals.goals.empty());
  ASSERT_NEAR(infos_.back().position_distance, 0.01, 1e-6);

  // Same when the mission ends outside update().
  goal.header.stamp = now();
  goal.pose.position.x = 1000.0;
  pose_pub_.set(goal);
  spin();
  ASSERT_EQ(infos_.back().status, kActive);

  gm_server_.set_error("aborted");
  spin();
  ASSERT_EQ(infos_.back().status, kIdle);
}

// GoalManagerInfo across mission ends, sequences and multi-goal missions.
class GoalManagerInfoTest : public GoalManagerTestCase
{
protected:
  GoalManagerInfoTest() {set_robot(0.0, 0.0);}

  GoalManagerClient & gm_client_ {gm_client1_};
};

TEST_F(GoalManagerInfoTest, NothingPublishedWhileIdle)
{
  spin();
  EXPECT_TRUE(infos_.empty());
}

TEST_F(GoalManagerInfoTest, FinalInfoOnClientCancel)
{
  gm_client_.send_goal(goal_at(100.0, 0.0));
  spin();
  ASSERT_EQ(gm_server_.get_state(), ServerState::ACTIVE);
  ASSERT_FALSE(infos_.empty());
  ASSERT_EQ(infos_.back().status, kActive);

  gm_client_.cancel();
  spin();
  ASSERT_EQ(gm_server_.get_state(), ServerState::IDLE);
  EXPECT_EQ(infos_.back().status, kIdle);
  EXPECT_TRUE(infos_.back().goals.goals.empty());
}

TEST_F(GoalManagerInfoTest, FinalInfoOnFailure)
{
  gm_client_.send_goal(goal_at(100.0, 0.0));
  spin();
  ASSERT_FALSE(infos_.empty());
  ASSERT_EQ(infos_.back().status, kActive);

  gm_server_.set_failed("no way");
  spin();
  EXPECT_EQ(infos_.back().status, kIdle);
}

TEST_F(GoalManagerInfoTest, MultiGoalMissionStaysActiveUntilTheLastGoal)
{
  Goals goals;
  goals.header.frame_id = "map";
  goals.goals = {goal_at(1.0, 0.0), goal_at(2.0, 0.0)};
  gm_client_.send_goals(goals);
  spin();
  ASSERT_FALSE(infos_.empty());
  ASSERT_EQ(infos_.back().goals.goals.size(), 2u);

  // First goal reached: still active, one goal left.
  set_robot(1.0, 0.0);
  spin();
  ASSERT_EQ(gm_server_.get_state(), ServerState::ACTIVE);
  EXPECT_EQ(infos_.back().status, kActive);
  EXPECT_EQ(infos_.back().goals.goals.size(), 1u);
  EXPECT_EQ(count(kIdle), 0);
  ASSERT_EQ(told_goals().goals.size(), 1u) << "the planner sees the goal that is left";
  EXPECT_DOUBLE_EQ(told_goals().goals[0].pose.position.x, 2.0);

  // Last goal reached.
  set_robot(2.0, 0.0);
  spin();
  ASSERT_EQ(gm_server_.get_state(), ServerState::IDLE);
  EXPECT_EQ(infos_.back().status, kIdle);
  EXPECT_TRUE(infos_.back().goals.goals.empty());
  EXPECT_NEAR(infos_.back().position_distance, 0.0, 1e-6);
}

TEST_F(GoalManagerInfoTest, FinalInfoPublishedOnlyOnce)
{
  gm_client_.send_goal(goal_at(1.0, 0.0));
  spin();
  set_robot(1.0, 0.0);
  spin(1000);  // Many idle cycles after the end.

  EXPECT_EQ(count(kIdle), 1);
  ASSERT_FALSE(infos_.empty());
  EXPECT_EQ(infos_.back().status, kIdle);
}

TEST_F(GoalManagerInfoTest, ConsecutiveMissionsEachEndIdle)
{
  for (int mission = 1; mission <= 3; ++mission) {
    const double x = static_cast<double>(mission);
    gm_client_.reset();  // The client must be reset after a finished mission.
    gm_client_.send_goal(goal_at(x, 0.0));
    spin();
    ASSERT_FALSE(infos_.empty());
    ASSERT_EQ(infos_.back().status, kActive) << "mission " << mission;

    set_robot(x, 0.0);
    spin();
    ASSERT_EQ(infos_.back().status, kIdle) << "mission " << mission;
    EXPECT_EQ(count(kIdle), mission);
  }
}

TEST_F(GoalManagerInfoTest, MissionFinishedOnItsFirstCycleEndsIdle)
{
  // Goal where the robot already is: finished before any ACTIVE info.
  gm_client_.send_goal(goal_at(0.0, 0.0));
  spin();

  ASSERT_EQ(gm_server_.get_state(), ServerState::IDLE);
  ASSERT_FALSE(infos_.empty());
  EXPECT_EQ(infos_.back().status, kIdle);
  EXPECT_EQ(count(kIdle), 1);
  EXPECT_EQ(count(kActive), 0);
  EXPECT_NEAR(infos_.back().position_distance, 0.0, 1e-6);
}

TEST_F(GoalManagerInfoTest, MissionCancelledBeforeAnyCycleEndsIdle)
{
  // Request and cancel between two updates: the manager attends both in the same one, so
  // the mission never sees the part of update() that follows it. A GoalManagerClient
  // only cancels what it knows accepted, so the messages are written as they are.
  Control request;
  request.type = Control::REQUEST;
  request.user_id = "impatient_client";
  request.goals.header.frame_id = "map";
  request.goals.goals = {goal_at(100.0, 0.0)};
  Control cancel;
  cancel.type = Control::CANCEL;
  cancel.user_id = request.user_id;
  cancel.seq = 2;
  const std::uint64_t before = gm_server_.get_goals_revision();
  control_pub_.set(request);
  control_pub_.set(cancel);

  spin(1);
  ASSERT_EQ(gm_server_.get_state(), ServerState::IDLE);
  EXPECT_TRUE(server_is(ServerState::IDLE));
  EXPECT_TRUE(told_goals().goals.empty()) << "a mission nobody saw leaves no goals";
  ASSERT_NE(gm_server_.get_goals_revision(), before) << "the request was accepted";
  ASSERT_TRUE(received(Control::ACCEPT));
  ASSERT_TRUE(received(Control::CANCELLED));
  ASSERT_FALSE(received(Control::FEEDBACK));

  spin();
  ASSERT_FALSE(infos_.empty());
  EXPECT_EQ(infos_.back().status, kIdle);
  EXPECT_EQ(count(kActive), 0);
  EXPECT_EQ(count(kIdle), 1);
}

// The goals revision changes once per change of the goals, whatever their stamps.
TEST_F(GoalManagerInfoTest, GoalsRevisionIgnoresStamps)
{
  const std::uint64_t idle = gm_server_.get_goals_revision();
  spin();
  EXPECT_EQ(gm_server_.get_goals_revision(), idle) << "idle cycles change nothing";

  const crom::Time now = client_node1_.now();
  const std::vector<std::pair<std::string, crom::Time>> stamps = {
    {"a day ahead", now + std::chrono::hours(24)},
    {"zero", crom::Time()},
    {"in the past", now - std::chrono::seconds(1)}};
  double x = 0.0;
  for (const auto & [name, at] : stamps) {
    const auto stamp = easynav::to_stamp(at);
    x += 1.0;
    gm_client_.reset();
    Goals goals;
    goals.header.frame_id = "map";
    goals.header.stamp = stamp;
    goals.goals = {goal_at(x + 100.0, 0.0)};
    goals.goals.front().header.stamp = stamp;
    const std::uint64_t before = gm_server_.get_goals_revision();
    gm_client_.send_goals(goals);
    spin();
    ASSERT_EQ(gm_server_.get_state(), ServerState::ACTIVE) << name;
    const std::uint64_t accepted = gm_server_.get_goals_revision();
    EXPECT_NE(accepted, before) << name;
    spin();
    EXPECT_EQ(gm_server_.get_goals_revision(), accepted) << name << ": steady while navigating";

    gm_client_.cancel();
    spin();
    ASSERT_EQ(gm_server_.get_state(), ServerState::IDLE) << name;
    const std::uint64_t cancelled = gm_server_.get_goals_revision();
    EXPECT_NE(cancelled, accepted) << name << ": a cancel changes the goals";
    spin();
    EXPECT_EQ(gm_server_.get_goals_revision(), cancelled) << name << ": steady when idle";
  }
}

TEST_F(GoalManagerInfoTest, GoalsRevisionFollowsWaypoints)
{
  Goals goals;
  goals.header.frame_id = "map";
  goals.goals = {goal_at(1.0, 0.0), goal_at(2.0, 0.0)};
  gm_client_.send_goals(goals);
  spin();
  const std::uint64_t accepted = gm_server_.get_goals_revision();

  // First goal reached: the next one is a new target
  set_robot(1.0, 0.0);
  spin();
  ASSERT_EQ(gm_server_.get_state(), ServerState::ACTIVE);
  const std::uint64_t next = gm_server_.get_goals_revision();
  EXPECT_NE(next, accepted);
  spin();
  EXPECT_EQ(gm_server_.get_goals_revision(), next);

  // Last goal reached: no goals
  set_robot(2.0, 0.0);
  spin();
  ASSERT_EQ(gm_server_.get_state(), ServerState::IDLE);
  const std::uint64_t done = gm_server_.get_goals_revision();
  EXPECT_NE(done, next);
  spin();
  EXPECT_EQ(gm_server_.get_goals_revision(), done);
}

TEST_F(GoalManagerInfoTest, GoalsRevisionChangesOnFailure)
{
  gm_client_.send_goal(goal_at(100.0, 0.0));
  spin();
  const std::uint64_t accepted = gm_server_.get_goals_revision();
  gm_server_.set_failed("no way");
  spin();
  const std::uint64_t failed = gm_server_.get_goals_revision();
  EXPECT_NE(failed, accepted);
  spin();
  EXPECT_EQ(gm_server_.get_goals_revision(), failed);
}

// Height tolerance: readable default that ignores height, and a configured one that does not.
class GoalManagerHeightTest : public GoalManagerTestCase
{
protected:
  explicit GoalManagerHeightTest(const Parameters & parameters = Parameters())
  : GoalManagerTestCase(parameters)
  {
    set_robot(0.0, 0.0, 0.0);
  }

  // Sends a goal above the robot (same x/y) and runs a few cycles.
  bool reaches_goal_at_height(double goal_z)
  {
    PoseStamped goal;
    goal.header.frame_id = "map";
    goal.header.stamp = now();
    goal.pose.position.z = goal_z;
    goal.pose.orientation.w = 1.0;
    controls_.clear();
    pose_pub_.set(goal);

    // The manager takes the goal and checks it.
    spin(5);
    if (!received(Control::ACCEPT)) {
      ADD_FAILURE() << "goal at z = " << goal_z << " was not accepted";
      return false;
    }
    return gm_server_.get_state() == ServerState::IDLE;
  }
};

// The same with a "height_tolerance" of half a metre.
class GoalManagerLimitedHeightTest : public GoalManagerHeightTest
{
protected:
  GoalManagerLimitedHeightTest()
  : GoalManagerHeightTest(Parameters().set("height_tolerance", 0.5)) {}
};

TEST_F(GoalManagerHeightTest, DefaultIsReadableInNavState)
{
  ASSERT_DOUBLE_EQ(told().get<double>("goal_tolerance.height"), 10000.0);

  // Its line in the NavState dump stays short (DBL_MAX printed 300+ digits).
  std::istringstream lines(told().debug_string());
  std::string line;
  bool found = false;
  while (std::getline(lines, line)) {
    if (line.rfind("goal_tolerance.height", 0) == 0) {
      found = true;
      EXPECT_LT(line.size(), 80u) << line;
    }
  }
  EXPECT_TRUE(found);
}

TEST_F(GoalManagerHeightTest, DefaultIgnoresHeight)
{
  EXPECT_TRUE(reaches_goal_at_height(0.0));
  EXPECT_TRUE(reaches_goal_at_height(3.0));
  EXPECT_TRUE(reaches_goal_at_height(-50.0));
}

TEST_F(GoalManagerLimitedHeightTest, ConfiguredToleranceLimitsHeight)
{
  ASSERT_DOUBLE_EQ(told().get<double>("goal_tolerance.height"), 0.5);

  EXPECT_FALSE(reaches_goal_at_height(3.0)) << "3 m above, tolerance 0.5 m";
}

TEST_F(GoalManagerLimitedHeightTest, ConfiguredToleranceAcceptsCloseHeights)
{
  EXPECT_TRUE(reaches_goal_at_height(0.3));
}

TEST_F(GoalManagerTestCase, ProgressHoldIsOffByDefaultAndToggles)
{
  EXPECT_FALSE(gm_server_.is_progress_held());
  gm_server_.set_progress_held(true);
  gm_server_.set_progress_held(true);  // Idempotent
  EXPECT_TRUE(gm_server_.is_progress_held());
  gm_server_.set_progress_held(false);
  EXPECT_FALSE(gm_server_.is_progress_held());
  gm_server_.set_progress_held(false);
  EXPECT_FALSE(gm_server_.is_progress_held());
}

TEST_F(GoalManagerTestCase, HeldProgressDoesNotFinishGoal)
{
  // A recovery is handling a problem (e.g. AMCL diverged): the robot pose, which happens to be
  // on the goal, cannot be trusted, so the goal must not be taken as reached.
  set_robot(0.0, 0.0);
  gm_server_.set_progress_held(true);
  ASSERT_TRUE(gm_server_.is_progress_held());

  PoseStamped goal;
  goal.header.frame_id = "map";
  goal.header.stamp = now();
  goal.pose.orientation.w = 1.0;  // Exactly where the robot is.
  pose_pub_.set(goal);

  spin();
  ASSERT_EQ(gm_server_.get_state(), ServerState::ACTIVE);
  // Feedback keeps flowing while held.
  EXPECT_TRUE(received(Control::FEEDBACK));
  EXPECT_FALSE(received(Control::FINISHED));
  // And the rest of the navigation keeps seeing the mission.
  EXPECT_TRUE(server_is(ServerState::ACTIVE));
  EXPECT_EQ(told_goals().goals.size(), 1u);

  // The recovery gives up and aborts the mission: the client gets ERROR, never FINISHED.
  gm_server_.set_error("localization diverged");
  spin();
  ASSERT_EQ(gm_server_.get_state(), ServerState::IDLE);
  ASSERT_TRUE(received(Control::ERROR));
  ASSERT_FALSE(received(Control::FINISHED));

  // The hold outlives the mission; once released, the same goal is reached.
  goal.header.stamp = now();
  pose_pub_.set(goal);
  spin();
  ASSERT_EQ(gm_server_.get_state(), ServerState::ACTIVE);

  gm_server_.set_progress_held(false);
  spin();
  ASSERT_EQ(gm_server_.get_state(), ServerState::IDLE);
  ASSERT_EQ(controls_.back().type, Control::FINISHED);
}

TEST_F(GoalManagerTestCase, HeldProgressCanBeCancelled)
{
  set_robot(0.0, 0.0);
  gm_server_.set_progress_held(true);

  PoseStamped goal;
  goal.header.frame_id = "map";
  goal.pose.orientation.w = 1.0;
  Goals goals;
  goals.goals.push_back(goal);
  gm_client1_.send_goals(goals);

  spin();
  ASSERT_EQ(gm_server_.get_state(), ServerState::ACTIVE);

  gm_client1_.cancel();
  spin();
  EXPECT_EQ(gm_server_.get_state(), ServerState::IDLE);
  EXPECT_EQ(gm_client1_.get_state(), ClientState::NAVIGATION_CANCELLED);
}

// Control messages are events: what several clients say between two updates of the manager
// is attended, all of it and in order, and so is what it answers between two of a client.
TEST_F(GoalManagerTestCase, NoControlMessageIsLostBetweenUpdates)
{
  const int n = 40;
  Control pause_msg;
  pause_msg.type = Control::PAUSE;
  pause_msg.user_id = "some_client";
  for (int i = 0; i < n; ++i) {
    pause_msg.seq = 10 * i;
    control_pub_.set(pause_msg);
  }
  gm_client1_.send_goal(goal_ahead());

  // One update of the manager, and nobody listens meanwhile.
  in_cycles(system_node_, [&](crom::Cycle & cycle) {update(cycle);});
  listen();

  std::vector<std::int64_t> rejected;
  for (const auto & msg : controls_) {
    if (msg.user_id == "easynav_system" && msg.type == Control::REJECT) {
      rejected.push_back(msg.seq);
    }
  }
  ASSERT_EQ(rejected.size(), static_cast<std::size_t>(n));
  for (int i = 0; i < n; ++i) {
    EXPECT_EQ(rejected[i], 10 * i + 1) << "in the order they were asked";
  }
  // The client got its acceptance and then the first feedback, in that order.
  EXPECT_EQ(gm_client1_.get_state(), ClientState::ACCEPTED_AND_NAVIGATING);
  EXPECT_EQ(gm_client1_.get_last_control().type, Control::FEEDBACK);
}

// More goals than a control message holds: nothing is asked, the client is told and both
// sides keep working.
TEST_F(GoalManagerTestCase, MoreGoalsThanAMessageHoldsAreRefusedAndNothingBreaks)
{
  Goals many;
  many.header.frame_id = "map";
  many.goals.assign(5000, goal_ahead());
  EXPECT_THROW(gm_client1_.send_goals(many), crom::Error);
  EXPECT_EQ(gm_client1_.get_state(), ClientState::IDLE);
  spin();
  EXPECT_TRUE(server_is(ServerState::IDLE));

  gm_client1_.send_goal(goal_ahead());
  spin();
  EXPECT_TRUE(server_is(ServerState::ACTIVE));
  EXPECT_EQ(gm_client1_.get_state(), ClientState::ACCEPTED_AND_NAVIGATING);

  // Neither while a mission goes on: it is the one that keeps going.
  EXPECT_THROW(gm_client1_.send_goals(many), crom::Error);
  EXPECT_EQ(gm_client1_.get_state(), ClientState::ACCEPTED_AND_NAVIGATING);
  spin();
  EXPECT_TRUE(server_is(ServerState::ACTIVE));
  EXPECT_EQ(gm_server_.get_goals().goals.size(), 1u);
}

// is_connected() tells whether somebody else reads the control topic.
TEST(GoalManagerClientTest, IsConnectedOnceAManagerReads)
{
  easynav::testing::Domain domain;
  crom::Component client_node("client_node", "/", Parameters().arguments());
  GoalManagerClient gm_client(client_node);
  gm_client.update();
  EXPECT_FALSE(gm_client.is_connected());
  EXPECT_EQ(gm_client.get_state(), ClientState::IDLE);

  crom::Component system_node("system_node", "/", Parameters().arguments());
  NavState nav_state;
  GoalManager gm_server(nav_state, system_node);
  gm_client.update();
  EXPECT_TRUE(gm_client.is_connected());
}
