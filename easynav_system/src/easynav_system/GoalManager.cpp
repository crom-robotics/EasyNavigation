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

/// \file
/// \brief Implementation of the GoalManager class.

#include <chrono>
#include <cmath>
#include <cstdint>
#include <sstream>
#include <string>

#include "builtin_interfaces/msg/duration.hpp"
#include "nav_msgs/msg/odometry.hpp"

#include "easynav_common/Time.hpp"
#include "easynav_common/Transforms.hpp"
#include "easynav_system/GoalManager.hpp"

namespace easynav
{

/** Internal utility functions */
/**
  * @brief Get the x/y distance between two poses
  *
  * @param pose1 First pose
  * @param pose2 Second pose
  */
double calculate_distance_xy(
  const geometry_msgs::msg::Pose & pose1,
  const geometry_msgs::msg::Pose & pose2)
{
  const double dx = pose1.position.x - pose2.position.x;
  const double dy = pose1.position.y - pose2.position.y;
  return std::hypot(dx, dy);
}

/** Angle normalization to [-pi, pi) range (in radians) */
constexpr double norm_angle(const double angle)
{
  double out_angle = std::fmod(angle + M_PI, 2 * M_PI);
  if (out_angle < 0.0) {
    out_angle += 2 * M_PI;
  }
  return out_angle - M_PI;
}

/**
  * @brief Get the (absolute) yaw angle difference between two poses
  *
  * @param pose1 First pose
  * @param pose2 Second pose
  */
double calculate_angle(
  const geometry_msgs::msg::Pose & pose1,
  const geometry_msgs::msg::Pose & pose2)
{
  const double yaw1 = get_yaw(pose1.orientation);
  const double yaw2 = get_yaw(pose2.orientation);
  return norm_angle(yaw1 - yaw2);
}

namespace
{

/// @brief A span of time as messages carry it.
builtin_interfaces::msg::Duration to_duration(std::int64_t ns)
{
  const auto stamp = to_stamp(ns);
  builtin_interfaces::msg::Duration duration;
  duration.sec = stamp.sec;
  duration.nanosec = stamp.nanosec;
  return duration;
}

/// @brief Control messages are events: the output keeps them for readers that drain it.
crom::Options event_options()
{
  crom::Options options;
  options.history = 100;
  return options;
}

}  // namespace

GoalManager::GoalManager(NavState & nav_state, crom::Component & component)
: component_(component),
  control_out_(component.connect_out<easynav_interfaces::msg::NavigationControl>(
      "easynav_control", event_options())),
  control_in_(component.connect<easynav_interfaces::msg::NavigationControl>("easynav_control")),
  goal_pose_in_(component.connect<geometry_msgs::msg::PoseStamped>("goal_pose")),
  info_out_(component.connect_out<easynav_interfaces::msg::GoalManagerInfo>(
      "easynav_manager_info")),
  goals_out_(component.connect_out<nav_msgs::msg::Goals>("/goals")),
  robot_pose_in_(component.connect<nav_msgs::msg::Odometry>("/odometry/filtered")),
  navigation_state_out_(component.connect_out<easynav_interfaces::msg::NavigationState>(
      "/navigation_state"))
{
  // No goals yet: what a previous instance left on /goals is not followed any more.
  publish_goals();

  read_parameters(nav_state);
  publish_navigation_state(component_.now_ns());

  id_ = "easynav_system";

  NavState::register_printer<State>(
    [](const State & state) {
      std::ostringstream ret;
      if (state == State::IDLE) {
        ret << "State IDLE\n";
      } else {
        ret << "State ACTIVE\n";
      }
      return ret.str();
    });
}

void
GoalManager::read_parameters(NavState & nav_state)
{
  const GoalTolerance defaults;
  allow_preempt_goal_ = component_.param("allow_preempt_goal", true).get();
  goal_tolerance_.position = component_.param("position_tolerance", defaults.position).get();
  goal_tolerance_.height = component_.param("height_tolerance", defaults.height).get();
  goal_tolerance_.yaw = component_.param("angle_tolerance", defaults.yaw).get();
  update_frequency_ = component_.param("update_frequency", 20.0).get();
  if (update_frequency_ <= 0.0) {
    component_.warn(
      "Parameter 'update_frequency' must be > 0.0 (got %.3f); falling back to 20.0",
      update_frequency_);
    update_frequency_ = 20.0;
  }
  update_period_ = from_seconds(1.0 / update_frequency_);
  (void)nav_state;
}

void
GoalManager::accept_request(
  const easynav_interfaces::msg::NavigationControl & msg,
  easynav_interfaces::msg::NavigationControl & response, std::int64_t now_ns)
{
  nav_start_time_ = now_ns;

  component_.debug("Accepted navigation request");

  goals_ = msg.goals;
  ++goals_revision_;
  paused_ = false;

  current_client_id_ = msg.user_id;
  // A new mission: its end will be published, however it ends.
  info_ = easynav_interfaces::msg::GoalManagerInfo();
  info_final_pending_ = true;
  response.status_message = "Goal accepted";
  response.type = easynav_interfaces::msg::NavigationControl::ACCEPT;
  response.nav_current_user_id = current_client_id_;
  state_ = State::ACTIVE;
}

void
GoalManager::handle_control(
  const easynav_interfaces::msg::NavigationControl & msg, std::int64_t now_ns)
{
  if (msg.user_id == id_) {return;}  // Avoid self messages

  component_.debug("Managing navigation control message received");

  easynav_interfaces::msg::NavigationControl response;
  response = msg;
  response.header.stamp = to_stamp(now_ns);
  response.seq = msg.seq + 1;
  response.user_id = id_;

  switch (msg.type) {
    case easynav_interfaces::msg::NavigationControl::REQUEST:
      component_.debug("Navigation request");
      if (msg.goals.goals.empty()) {
        component_.debug("Rejected navigation request (empty goals)");

        response.status_message = "Goals are empty";
        response.type = easynav_interfaces::msg::NavigationControl::REJECT;
        response.nav_current_user_id = msg.user_id;
      } else {
        if (state_ == State::IDLE) {
          accept_request(msg, response, now_ns);
        } else {
          if (allow_preempt_goal_) {
            if (msg.user_id != current_client_id_) {
              set_preempted(now_ns);
            }
            accept_request(msg, response, now_ns);
          } else {
            component_.debug("Rejected navigation request (unable to preempt)");

            response.status_message = "Goal rejected; unable to preempt current active goal";
            response.type = easynav_interfaces::msg::NavigationControl::REJECT;
            response.nav_current_user_id = msg.user_id;
          }
        }
      }
      break;
    case easynav_interfaces::msg::NavigationControl::CANCEL:
      component_.debug("Navigation cancelation requested");

      if (current_client_id_ != msg.user_id) {
        component_.debug("Navigation cancelation rejected (not yours)");
        response.status_message = "Trying to cancel a navigation not commanded by you";
        response.type = easynav_interfaces::msg::NavigationControl::REJECT;
        response.nav_current_user_id = msg.user_id;
      } else {
        if (state_ == State::IDLE) {
          component_.debug("Navigation cancelation rejected (not navigating)");
          response.status_message = "Nothing to cancel; easynav is idle";
          response.type = easynav_interfaces::msg::NavigationControl::ERROR;
          response.nav_current_user_id = msg.user_id;
        } else {
          component_.debug("Navigation cancelation accepted");
          goals_.goals.clear();
          ++goals_revision_;
          response.status_message = "Goal cancelled";
          response.type = easynav_interfaces::msg::NavigationControl::CANCELLED;
          response.nav_current_user_id = current_client_id_;
          state_ = State::IDLE;
          paused_ = false;
        }
      }
      break;
    case easynav_interfaces::msg::NavigationControl::PAUSE:
      component_.debug("Navigation pause requested");

      // Unlike CANCEL, pausing is not restricted to the goal's owner: any
      // GoalManagerClient (an operator tool, a fleet-level conflict monitor...)
      // may pause/resume whatever navigation is currently active.
      if (state_ == State::IDLE) {
        component_.debug("Navigation pause rejected (not navigating)");
        response.status_message = "Nothing to pause; easynav is idle";
        response.type = easynav_interfaces::msg::NavigationControl::REJECT;
      } else {
        component_.debug("Navigation pause accepted");
        paused_ = true;
        response.status_message = "Navigation paused";
        response.type = easynav_interfaces::msg::NavigationControl::PAUSED;
      }
      response.nav_current_user_id = msg.user_id;
      break;
    case easynav_interfaces::msg::NavigationControl::RESUME:
      component_.debug("Navigation resume requested");

      if (state_ == State::IDLE) {
        component_.debug("Navigation resume rejected (not navigating)");
        response.status_message = "Nothing to resume; easynav is idle";
        response.type = easynav_interfaces::msg::NavigationControl::REJECT;
      } else {
        component_.debug("Navigation resume accepted");
        paused_ = false;
        response.status_message = "Navigation resumed";
        response.type = easynav_interfaces::msg::NavigationControl::RESUMED;
      }
      response.nav_current_user_id = msg.user_id;
      break;
    default:
      component_.warn("Received erroneous control message %d", msg.type);
      response.status_message = "Unable to process message";
      response.type = easynav_interfaces::msg::NavigationControl::ERROR;
      response.nav_current_user_id = msg.user_id;
      break;
  }

  tell(response);
  last_control_ = msg;
}

void
GoalManager::set_preempted(std::int64_t now_ns)
{
  goals_.goals.clear();
  ++goals_revision_;

  easynav_interfaces::msg::NavigationControl response;
  response = last_control_;
  response.header.stamp = to_stamp(now_ns);
  response.seq = last_control_.seq + 1;
  response.user_id = id_;
  response.type = easynav_interfaces::msg::NavigationControl::CANCELLED;
  response.nav_current_user_id = current_client_id_;
  response.status_message = "Navigation preempted by others";

  tell(response);
}

void
GoalManager::end_mission(uint8_t type, const std::string & status_message, std::int64_t now_ns)
{
  state_ = State::IDLE;
  goals_ = nav_msgs::msg::Goals();
  ++goals_revision_;
  paused_ = false;

  easynav_interfaces::msg::NavigationControl response;
  response = last_control_;
  response.header.stamp = to_stamp(now_ns);
  response.seq = last_control_.seq + 1;
  response.user_id = id_;
  response.type = type;
  response.nav_current_user_id = current_client_id_;
  response.status_message = status_message;

  tell(response);
}

void
GoalManager::set_finished()
{
  end_mission(
    easynav_interfaces::msg::NavigationControl::FINISHED, "Navigation succesfully finished",
    component_.now_ns());
}

void
GoalManager::set_progress_held(bool held)
{
  if (progress_held_.exchange(held) == held) {return;}

  if (held) {
    component_.warn("Mission progress held by recovery: no goal will be taken as reached");
  } else {
    component_.info("Mission progress released by recovery");
  }
}

void
GoalManager::set_error(const std::string & reason)
{
  end_mission(easynav_interfaces::msg::NavigationControl::ERROR, reason, component_.now_ns());
}

void
GoalManager::set_failed(const std::string & reason)
{
  end_mission(easynav_interfaces::msg::NavigationControl::FAILED, reason, component_.now_ns());
}

void
GoalManager::handle_goal_pose(const geometry_msgs::msg::PoseStamped & msg, std::int64_t now_ns)
{
  easynav_interfaces::msg::NavigationControl command;
  command.header = msg.header;
  command.seq = last_control_.seq + 1;
  command.user_id = id_ + "_initpose";
  command.type = easynav_interfaces::msg::NavigationControl::REQUEST;
  command.goals.header = msg.header;
  command.goals.goals.push_back(msg);

  handle_control(command, now_ns);
}

void
GoalManager::tell(const easynav_interfaces::msg::NavigationControl & msg)
{
  try {
    control_out_.set(msg);
  } catch (const crom::Error & e) {
    // E.g. more goals than a message holds: the mission goes on, its clients are not told
    component_.error("Navigation control message %d not sent: %s", msg.type, e.what());
  }
}

void
GoalManager::update(crom::Cycle & cycle, NavState & nav_state)
{
  attend(cycle, nav_state);
  // Whatever this update decided, the planner and the controller see it in this cycle.
  publish_goals();
  publish_navigation_state(cycle.now_ns());
}

void
GoalManager::publish_navigation_state(std::int64_t now_ns)
{
  using easynav_interfaces::msg::NavigationState;
  NavigationState msg;
  msg.state = state_ == State::IDLE ? NavigationState::IDLE : NavigationState::ACTIVE;
  msg.paused = paused_;
  msg.position_tolerance = goal_tolerance_.position;
  msg.height_tolerance = goal_tolerance_.height;
  msg.angle_tolerance = goal_tolerance_.yaw;
  if (published_navigation_state_) {
    auto last = *published_navigation_state_;
    last.header = msg.header;
    if (last == msg) {return;}
  }
  msg.header.stamp = to_stamp(now_ns);
  navigation_state_out_.set(msg);
  published_navigation_state_ = msg;
}

void
GoalManager::publish_goals()
{
  if (published_goals_revision_ == goals_revision_) {return;}
  try {
    goals_out_.set(goals_);
  } catch (const crom::Error & e) {
    // Cannot happen with goals that came in a control message; if it did, no goals rather
    // than the previous ones.
    component_.error("Goals not published on /goals (%s): none instead", e.what());
    goals_out_.set(nav_msgs::msg::Goals());
  }
  published_goals_revision_ = goals_revision_;
}

void
GoalManager::attend(crom::Cycle & cycle, NavState & nav_state)
{
  // The same instant for everything this update does.
  const std::int64_t now = cycle.now_ns();

  // What arrived since the last update, every message of it, oldest first.
  try {
    control_in_.drain(
      [&](const easynav_interfaces::msg::NavigationControl & msg, const crom::SampleInfo &) {
        handle_control(msg, now);
      });
    goal_pose_in_.drain(
      [&](const geometry_msgs::msg::PoseStamped & msg, const crom::SampleInfo &) {
        handle_goal_pose(msg, now);
      });
  } catch (const crom::Error & e) {
    // A message nobody can read is not attended; the rest of the update goes on
    static crom::Throttle rarely(std::chrono::seconds(1));
    if (rarely()) {component_.error("Unreadable navigation message: %s", e.what());}
  }

  if (state_ == State::IDLE) {
    // The mission may have ended outside update() (set_error()) or on a CANCEL.
    publish_final_info();
    if (!goals_.goals.empty()) {
      goals_ = nav_msgs::msg::Goals();
      ++goals_revision_;
    }
    return;
  }

  const nav_msgs::msg::Odometry * told_pose = robot_pose_in_.get();
  if (told_pose == nullptr) {
    static crom::Throttle rarely(std::chrono::seconds(1));
    if (rarely()) {component_.warn("No robot pose on /odometry/filtered yet");}
    return;
  }

  const auto odom = *told_pose;
  const auto & robot_pose = odom.pose.pose;

  easynav_interfaces::msg::NavigationControl feedback;
  feedback.type = easynav_interfaces::msg::NavigationControl::FEEDBACK;
  feedback.header.stamp = to_stamp(now);
  feedback.seq = last_control_.seq + 1;
  feedback.user_id = id_;
  feedback.nav_current_user_id = current_client_id_;

  feedback.goals = goals_;
  feedback.current_pose.header = odom.header;
  feedback.current_pose.pose = odom.pose.pose;
  feedback.navigation_time = to_duration(now - nav_start_time_);

  // Copy (not reference): check_goals() below may erase the front goal, which would
  // otherwise leave this dangling.
  const auto first_goal = goals_.goals.front().pose;
  feedback.distance_to_goal = calculate_distance_xy(robot_pose, first_goal);

  // ToDo[@fmrico]: Complete feedback info: estimated_time_remaining and distance_covered

  // Throttle only the periodic FEEDBACK / GoalManagerInfo publishing so these topics
  // aren't saturated. The goals themselves are published on /goals in every update that
  // changes them (update()), never throttled: the planner reacts to them in this cycle.
  const bool should_publish = first_update_ || (now - last_update_time_) >= update_period_;

  if (should_publish) {
    component_.debug("Sending navigation feedback");
    tell(feedback);
    last_control_ = feedback;
    first_update_ = false;
    last_update_time_ = now;
  }

  info_.position_tolerance = goal_tolerance_.position;
  info_.angle_tolerance = goal_tolerance_.yaw;
  info_.position_distance = feedback.distance_to_goal;
  info_.angle_distance = calculate_angle(robot_pose, first_goal);

  if (!progress_held_) {
    check_goals(robot_pose, goal_tolerance_);
  }

  if (goals_.goals.empty()) {
    end_mission(
      easynav_interfaces::msg::NavigationControl::FINISHED, "Navigation succesfully finished",
      now);
  }

  if (state_ == State::IDLE) {
    publish_final_info();
  } else if (should_publish && info_out_.readers() > 0) {
    info_.status = easynav_interfaces::msg::GoalManagerInfo::ACTIVE;
    info_.goals = goals_;
    info_out_.set(info_);
  }
}

void
GoalManager::publish_final_info()
{
  if (!info_final_pending_) {return;}
  info_final_pending_ = false;

  info_.status = easynav_interfaces::msg::GoalManagerInfo::IDLE;
  info_.goals = goals_;
  if (info_out_.readers() > 0) {
    info_out_.set(info_);
  }
}

void
GoalManager::check_goals(
  const geometry_msgs::msg::Pose & current_pose,
  const GoalTolerance & goal_tolerance)
{
  if (goals_.goals.empty()) {return;}

  const auto & first_goal = goals_.goals.front().pose;

  const double distance_xy = calculate_distance_xy(current_pose, first_goal);
  const double distance_z = std::abs(current_pose.position.z - first_goal.position.z);

  if (distance_xy > goal_tolerance.position || distance_z > goal_tolerance.height) {
    return;
  }

  const double angle_diff = calculate_angle(current_pose, first_goal);

  if (std::fabs(angle_diff) <= goal_tolerance.yaw) {
    goals_.goals.erase(goals_.goals.begin());
    ++goals_revision_;
  }
}

}  // namespace easynav
