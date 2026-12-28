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
/// \brief A plugin of each kind for the tests of the system: each does what a test asks of it
/// in the navigation state, and leaves there what it found of the others.
///
/// What a test asks (it writes these keys with a view of its own):
///  - "test.robot_pose" (Odometry): where the robot is. The localizer leaves it as "robot_pose".
///  - "test.command" (TwistStamped): what the controller commands.
///  - "test.localizer.silent" (bool): the localizer stops leaving the pose.
///  - "test.controller.block_ms" (int): the controller blocks its cycle that long.
/// What each plugin says it found ("test.<kind>.*"): see each class.

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <thread>

#include "crom/geometry_msgs/msg/twist_stamped.hpp"
#include "crom/nav_msgs/msg/goals.hpp"
#include "crom/nav_msgs/msg/odometry.hpp"
#include "crom/nav_msgs/msg/path.hpp"

#include "easynav_common/TFInfo.hpp"
#include "easynav_common/Time.hpp"
#include "easynav_core/ControllerMethodBase.hpp"
#include "easynav_core/LocalizerMethodBase.hpp"
#include "easynav_core/MapsManagerBase.hpp"
#include "easynav_core/PlannerMethodBase.hpp"
#include "easynav_core/RecoveryManagerBase.hpp"
#include "easynav_sensors/types/PointPerception.hpp"
#include "easynav_system/GoalManager.hpp"

namespace easynav_system_tests
{

using easynav::NavState;
using crom::geometry_msgs::msg::TwistStamped;
using crom::nav_msgs::msg::Goals;
using crom::nav_msgs::msg::Odometry;
using crom::nav_msgs::msg::Path;

namespace
{
// Built once: the real-time updates allocate nothing.
const std::string kRobotPose {"robot_pose"};  // NOLINT(runtime/string)
const std::string kAskedPose {"test.robot_pose"};  // NOLINT(runtime/string)
const std::string kAskedCommand {"test.command"};  // NOLINT(runtime/string)
const std::string kCmdVel {"cmd_vel"};  // NOLINT(runtime/string)
const std::string kPath {"path"};  // NOLINT(runtime/string)
const std::string kGoals {"goals"};  // NOLINT(runtime/string)
const std::string kMapsUpdates {"test.maps.updates"};  // NOLINT(runtime/string)
}  // namespace

/// Leaves "robot_pose" in every real-time update: the pose the test asks for, or (".x",
/// ".y") while it asks for none, stamped with the time of the cycle (unless ".restamp" is
/// false: then with the stamp the test gave). With ".write" false it leaves nothing, and
/// neither while "test.localizer.silent" (bool) is true: a localizer that stops.
/// With ".slow" true it is the update that is not real-time the one that leaves it.
class Localizer : public easynav::LocalizerMethodBase
{
public:
  void on_initialize() override
  {
    pose_ = Odometry();
    pose_.header.frame_id = easynav::get_tf_info().map_frame;
    pose_.pose.pose.position.x = parameter("x", 0.0);
    pose_.pose.pose.position.y = parameter("y", 0.0);
    pose_.pose.pose.orientation.w = 1.0;
    write_ = parameter("write", true);
    restamp_ = parameter("restamp", true);
    slow_ = parameter("slow", false);
  }

protected:
  void update_rt(NavState & nav_state) override
  {
    if (!slow_) {leave(nav_state);}
  }

  void update(NavState & nav_state) override
  {
    if (slow_) {leave(nav_state);}
  }

private:
  void leave(NavState & nav_state)
  {
    static const std::string silent = "test.localizer.silent";
    if (!write_ || (nav_state.has(silent) && nav_state.get<bool>(silent))) {return;}
    const bool asked = nav_state.has(kAskedPose);
    if (asked) {
      pose_ = nav_state.get<Odometry>(kAskedPose);
    }
    if (restamp_ || !asked) {
      pose_.header.stamp = easynav::to_stamp(cycle().now());
    }
    nav_state.set(kRobotPose, pose_);
  }

  Odometry pose_;
  bool write_ {true};
  bool restamp_ {true};
  bool slow_ {false};
};

/// Counts its updates in "test.maps.updates" (int), and says where it found the robot in
/// "test.maps.robot_x" (double), once it has a pose.
class MapsManager : public easynav::MapsManagerBase
{
public:
  void on_initialize() override
  {
    declare<int>(kMapsUpdates);
    declare<double>("test.maps.robot_x");
  }

protected:
  void update(NavState & nav_state) override
  {
    static const std::string robot_x = "test.maps.robot_x";
    nav_state.set(kMapsUpdates, ++updates_);
    if (nav_state.has(kRobotPose)) {
      nav_state.set(robot_x, nav_state.get<Odometry>(kRobotPose).pose.pose.position.x);
    }
  }

private:
  int updates_ {0};
};

/// Leaves "path" in every update: from the robot straight to each goal, or empty without a
/// pose or without goals. Counts its updates in "test.planner.updates" (int), and says the
/// update of the maps manager it found in "test.planner.maps_updates" (int).
class Planner : public easynav::PlannerMethodBase
{
public:
  void on_initialize() override
  {
    declare<int>("test.planner.updates");
    declare<int>("test.planner.maps_updates");
  }

protected:
  void update(NavState & nav_state) override
  {
    static const std::string updates = "test.planner.updates";
    static const std::string maps_updates = "test.planner.maps_updates";
    nav_state.set(updates, ++updates_);
    if (nav_state.has(kMapsUpdates)) {
      nav_state.set(maps_updates, nav_state.get<int>(kMapsUpdates));
    }

    Path path;
    path.header.frame_id = easynav::get_tf_info().map_frame;
    path.header.stamp = easynav::to_stamp(cycle().now());
    if (nav_state.has(kRobotPose) && nav_state.has(kGoals)) {
      const Goals & goals = nav_state.get<Goals>(kGoals);
      if (!goals.goals.empty()) {
        path.poses.resize(goals.goals.size() + 1);
        path.poses[0].header = path.header;
        path.poses[0].pose = nav_state.get<Odometry>(kRobotPose).pose.pose;
        for (std::size_t i = 0; i < goals.goals.size(); ++i) {
          path.poses[i + 1].header = path.header;
          path.poses[i + 1].pose = goals.goals[i].pose;
        }
      }
    }
    nav_state.set(kPath, path);
  }

private:
  int updates_ {0};
};

/// Leaves "cmd_vel" in every update, stamped with the time of the cycle: the command the
/// test asks for, or (".linear", ".angular") while it asks for none. It says what it found:
/// "test.controller.updates" (int), "test.controller.path_end_x" (double: where the path it
/// found ends, once there is one with poses), "test.controller.perceptions" (int: the valid
/// point perceptions it found), "test.controller.max_linear_vel" (double: the top speed of
/// the robot limits it was configured with), "test.controller.keys_moved" (bool: whether the
/// keys of the navigation state changed since its first update). With ".undeclared" true it
/// also leaves "test.controller.undeclared" (int), a key it never declared. While
/// "test.controller.block_ms" (int) is more
/// than zero, every update first blocks its cycle for that long: a controller that overruns.
/// While "test.controller.allocate" (int) is, every update allocates memory that many times.
class Controller : public easynav::ControllerMethodBase
{
public:
  void on_initialize() override
  {
    cmd_vel_ = TwistStamped();
    cmd_vel_.header.frame_id = easynav::get_tf_info().robot_footprint_frame;
    cmd_vel_.twist.linear.x = parameter("linear", 0.0);
    cmd_vel_.twist.angular.z = parameter("angular", 0.0);
    declare<int>("test.controller.updates");
    declare<double>("test.controller.path_end_x");
    declare<int>("test.controller.perceptions");
    declare<double>("test.controller.max_linear_vel");
    declare<bool>("test.controller.keys_moved");
    keys_version_.reset();
    undeclared_ = parameter("undeclared", false);
  }

protected:
  void update_rt(NavState & nav_state) override
  {
    static const std::string updates = "test.controller.updates";
    static const std::string path_end_x = "test.controller.path_end_x";
    static const std::string perceptions = "test.controller.perceptions";
    static const std::string max_linear_vel = "test.controller.max_linear_vel";
    static const std::string block_ms = "test.controller.block_ms";
    if (nav_state.has(block_ms) && nav_state.get<int>(block_ms) > 0) {
      std::this_thread::sleep_for(std::chrono::milliseconds(nav_state.get<int>(block_ms)));
    }
    static const std::string allocate = "test.controller.allocate";
    for (int i = nav_state.has(allocate) ? nav_state.get<int>(allocate) : 0; i > 0; --i) {
      allocated_ = std::make_unique<int>(i);
    }
    nav_state.set(updates, ++updates_);
    if (nav_state.has(kPath)) {
      const Path & path = nav_state.get<Path>(kPath);
      if (!path.poses.empty()) {
        nav_state.set(path_end_x, path.poses.back().pose.position.x);
      }
    }
    int valid = 0;
    for (const auto & perception : points_.read(nav_state)) {
      valid += perception->valid ? 1 : 0;
    }
    nav_state.set(perceptions, valid);
    if (!max_linear_vel_) {
      // Once: the limits are of the configuration this plugin was made for.
      max_linear_vel_ = get_robot_limits().max_linear_vel;
    }
    nav_state.set(max_linear_vel, *max_linear_vel_);
    static const std::string keys_moved = "test.controller.keys_moved";
    if (!keys_version_) {keys_version_ = nav_state.keys_version();}
    nav_state.set(keys_moved, nav_state.keys_version() != *keys_version_);
    if (undeclared_) {
      static const std::string undeclared = "test.controller.undeclared";
      nav_state.set(undeclared, updates_);
    }

    if (nav_state.has(kAskedCommand)) {
      cmd_vel_.twist = nav_state.get<TwistStamped>(kAskedCommand).twist;
    }
    cmd_vel_.header.stamp = easynav::to_stamp(cycle().now());
    nav_state.set(kCmdVel, cmd_vel_);
  }

private:
  TwistStamped cmd_vel_;
  easynav::PointPerceptionsReader points_;
  std::optional<double> max_linear_vel_;
  std::optional<std::uint64_t> keys_version_;
  bool undeclared_ {false};
  std::unique_ptr<int> allocated_;
  int updates_ {0};
};

/// Says what it found in every update that is not real-time: "test.recovery.updates" (int),
/// "test.recovery.command_x" (double: the command of the controller), "test.recovery.path_poses"
/// (int: the poses of the path) and "test.recovery.navigating" (bool: whether there is a
/// mission), each once there is something to say; and "test.recovery.instance" (int): which
/// recovery manager it is, counting those EasyNav made before it.
///
/// It asks EasyNav what the test asks of it: with "test.speed" (double), to be reconfigured
/// with that top speed of the robot; with each new value of "test.restore" (int), to restore
/// what was changed. What it already asked is remembered in the navigation state
/// ("test.recovery.speed_asked", "test.recovery.restore_asked"): the state outlives a
/// reconfiguration, the plugin does not. And what EasyNav answered (bool:
/// "test.recovery.speed_accepted", "test.recovery.restore_accepted").
class RecoveryManager : public easynav::RecoveryManagerBase
{
public:
  void on_initialize() override
  {
    for (const char * key : {"test.recovery.updates", "test.recovery.instance",
        "test.recovery.path_poses", "test.recovery.restore_asked"})
    {
      declare<int>(key);
    }
    declare<double>("test.recovery.command_x");
    declare<double>("test.recovery.speed_asked");
    for (const char * key : {"test.recovery.navigating", "test.recovery.speed_accepted",
        "test.recovery.restore_accepted"})
    {
      declare<bool>(key);
    }
  }

protected:
  void update(NavState & nav_state) override
  {
    static const std::string updates = "test.recovery.updates";
    static const std::string command_x = "test.recovery.command_x";
    static const std::string path_poses = "test.recovery.path_poses";
    static const std::string navigating = "test.recovery.navigating";
    static const std::string navigation_state = "navigation_state";
    static const std::string instance = "test.recovery.instance";
    if (updates_ == 0) {
      nav_state.set(instance, nav_state.has(instance) ? nav_state.get<int>(instance) + 1 : 1);
    }
    nav_state.set(updates, ++updates_);
    ask(nav_state);
    if (nav_state.has(kCmdVel)) {
      nav_state.set(command_x, nav_state.get<TwistStamped>(kCmdVel).twist.linear.x);
    }
    if (nav_state.has(kPath)) {
      nav_state.set(path_poses, static_cast<int>(nav_state.get<Path>(kPath).poses.size()));
    }
    if (nav_state.has(navigation_state)) {
      using State = easynav::GoalManager::State;
      nav_state.set(navigating, nav_state.get<State>(navigation_state) == State::ACTIVE);
    }
  }

private:
  void ask(NavState & nav_state)
  {
    static const std::string speed = "test.speed";
    static const std::string speed_asked = "test.recovery.speed_asked";
    static const std::string restore = "test.restore";
    static const std::string restore_asked = "test.recovery.restore_asked";
    static const std::string speed_accepted = "test.recovery.speed_accepted";
    static const std::string restore_accepted = "test.recovery.restore_accepted";
    if (nav_state.has(speed)) {
      const double wanted = nav_state.get<double>(speed);
      if (!nav_state.has(speed_asked) || nav_state.get<double>(speed_asked) != wanted) {
        nav_state.set(speed_asked, wanted);
        nav_state.set(
          speed_accepted, request_reconfigure(
            {{"controller_node", {"robot_limits.max_linear_vel", wanted}}}, "the test asked"));
        return;
      }
    }
    if (nav_state.has(restore)) {
      const int wanted = nav_state.get<int>(restore);
      if (!nav_state.has(restore_asked) || nav_state.get<int>(restore_asked) != wanted) {
        nav_state.set(restore_asked, wanted);
        nav_state.set(restore_accepted, request_restore_parameters("the test asked"));
      }
    }
  }

  int updates_ {0};
};

}  // namespace easynav_system_tests

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(easynav_system_tests::Localizer, easynav::LocalizerMethodBase)
PLUGINLIB_EXPORT_CLASS(easynav_system_tests::MapsManager, easynav::MapsManagerBase)
PLUGINLIB_EXPORT_CLASS(easynav_system_tests::Planner, easynav::PlannerMethodBase)
PLUGINLIB_EXPORT_CLASS(easynav_system_tests::Controller, easynav::ControllerMethodBase)
PLUGINLIB_EXPORT_CLASS(easynav_system_tests::RecoveryManager, easynav::RecoveryManagerBase)
