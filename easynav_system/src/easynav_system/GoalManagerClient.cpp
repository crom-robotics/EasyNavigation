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
/// \brief Implementation of the GoalManagerClient class.

#include <string>

#include "crom/easynav_interfaces/msg/navigation_control.hpp"
#include "crom/geometry_msgs/msg/pose_stamped.hpp"
#include "crom/nav_msgs/msg/goals.hpp"

#include "easynav_system/GoalManagerClient.hpp"

namespace easynav
{

namespace
{

/// @brief Control messages are events: the output keeps them for readers that drain it. A
/// mission has a known ceiling: what 64 KiB hold, reserved whole (D-85).
crom::Options event_options()
{
  crom::Options options = crom::Options::with_capacity(64 * 1024).as_fixed();
  options.history = 100;
  return options;
}

}  // namespace

GoalManagerClient::GoalManagerClient(crom::Component & component)
: component_(component),
  control_out_(component.connect_out<crom::easynav_interfaces::msg::NavigationControl>(
      "easynav_control", event_options())),
  control_in_(component.connect_in<crom::easynav_interfaces::msg::NavigationControl>(
    "easynav_control")),
  id_(component.name() + "_goal_manager_client")
{
}

void
GoalManagerClient::update()
{
  control_in_.drain(
    [this](const crom::easynav_interfaces::msg::NavigationControl & msg, const crom::SampleInfo &) {
      handle_control(msg);
    });
}

void
GoalManagerClient::handle_control(const crom::easynav_interfaces::msg::NavigationControl & msg)
{
  if (msg.user_id == id_) {return;}  // Avoid self messages
  if (msg.nav_current_user_id != id_) {return;}  // Avoid messages to others

  component_.debug("Received a navigation %d msg with user_id %s",
    msg.type, msg.user_id.c_str());

  // Unlike goal ownership (SENT_GOAL/ACCEPTED_AND_NAVIGATING/...), pause/resume
  // confirmations can legitimately arrive while this client is IDLE: any
  // GoalManagerClient may pause/resume whatever navigation is currently active,
  // not just the one it commanded itself. Handled here, independent of state_.
  switch (msg.type) {
    case crom::easynav_interfaces::msg::NavigationControl::PAUSED:
      component_.debug("Navigation paused");
      paused_ = true;
      last_control_ = msg;
      return;
    case crom::easynav_interfaces::msg::NavigationControl::RESUMED:
      component_.debug("Navigation resumed");
      paused_ = false;
      last_control_ = msg;
      return;
    default:
      break;
  }

  switch (state_) {
    case State::IDLE:
    case State::NAVIGATION_FINISHED:
    case State::NAVIGATION_FAILED:
    case State::NAVIGATION_CANCELLED:
    case State::ERROR:
      break;
    case State::SENT_GOAL:
      switch (msg.type) {
        case crom::easynav_interfaces::msg::NavigationControl::ACCEPT:
          component_.debug("Goal accepted. Navigating");
          state_ = State::ACCEPTED_AND_NAVIGATING;
          break;
        case crom::easynav_interfaces::msg::NavigationControl::REJECT:
          component_.error("Rejected navigation goal");
          state_ = State::NAVIGATION_FAILED;
          break;
        case crom::easynav_interfaces::msg::NavigationControl::ERROR:
          component_.error("Error in navigation");
          state_ = State::ERROR;
          break;
        default:
          component_.error("State SENT_GOAL; Unexpected message : %d: %s",
            msg.type, msg.status_message.c_str());
          state_ = State::ERROR;
      }
      break;
    case State::SENT_PREEMPT:
      switch (msg.type) {
        case crom::easynav_interfaces::msg::NavigationControl::FEEDBACK:
          component_.debug("Getting navigation feedback");
          last_feedback_ = msg;
          break;
        case crom::easynav_interfaces::msg::NavigationControl::ACCEPT:
          component_.debug("Goal preemption accepted. Navigating");
          state_ = State::ACCEPTED_AND_NAVIGATING;
          break;
        case crom::easynav_interfaces::msg::NavigationControl::REJECT:
          component_.error("Rejected navigation preempt goal");
          state_ = State::ACCEPTED_AND_NAVIGATING;
          break;
        case crom::easynav_interfaces::msg::NavigationControl::ERROR:
          component_.error("Error in preempting navigation");
          state_ = State::ERROR;
          break;
        default:
          component_.error("State SENT_PREEMPT; Unexpected message: %d: %s",
            msg.type, msg.status_message.c_str());
          state_ = State::ERROR;
      }
      break;
    case State::ACCEPTED_AND_NAVIGATING:
      switch (msg.type) {
        case crom::easynav_interfaces::msg::NavigationControl::FEEDBACK:
          component_.debug("Getting navigation feedback");
          last_feedback_ = msg;
          break;
        case crom::easynav_interfaces::msg::NavigationControl::FINISHED:
          component_.info("Navigation succesfully finished");
          last_result_ = msg;
          state_ = State::NAVIGATION_FINISHED;
          paused_ = false;
          break;
        case crom::easynav_interfaces::msg::NavigationControl::FAILED:
          component_.error("Navigation with error finished: %s",
            msg.status_message.c_str());
          last_result_ = msg;
          state_ = State::NAVIGATION_FAILED;
          paused_ = false;
          break;
        case crom::easynav_interfaces::msg::NavigationControl::CANCELLED:
          component_.info("Navigation cancelled");
          last_result_ = msg;
          state_ = State::NAVIGATION_CANCELLED;
          paused_ = false;
          break;
        default:
          component_.error("State ACCEPTED_AND_NAVIGATING; Unexpected message: %d: %s",
            msg.type, msg.status_message.c_str());
          last_result_ = msg;
          state_ = State::ERROR;
      }
      break;
    default:
      component_.error("State not managed: %d:",
        static_cast<int>(state_));
      state_ = State::ERROR;
  }

  last_control_ = msg;
}

const crom::easynav_interfaces::msg::NavigationControl &
GoalManagerClient::get_last_control() const
{
  return last_control_;
}

const crom::easynav_interfaces::msg::NavigationControl &
GoalManagerClient::get_feedback() const
{
  return last_feedback_;
}

const crom::easynav_interfaces::msg::NavigationControl &
GoalManagerClient::get_result() const
{
  return last_result_;
}

void
GoalManagerClient::send_goal(const crom::geometry_msgs::msg::PoseStamped & goal)
{
  component_.debug("Sending navigation goal");

  crom::nav_msgs::msg::Goals msg;
  msg.header = goal.header;
  msg.goals.push_back(goal);

  send_goals(msg);
}

void
GoalManagerClient::send_goals(const crom::nav_msgs::msg::Goals & goals)
{
  if (goals.goals.empty()) {
    component_.error("Trying to command empty goals");
    return;
  }

  crom::easynav_interfaces::msg::NavigationControl msg;
  const State before = state_;

  switch (state_) {
    case State::IDLE:
      state_ = State::SENT_GOAL;
      msg.type = crom::easynav_interfaces::msg::NavigationControl::REQUEST;
      break;
    case State::ACCEPTED_AND_NAVIGATING:
      state_ = State::SENT_PREEMPT;
      msg.type = crom::easynav_interfaces::msg::NavigationControl::REQUEST;
      break;
    default:
      component_.error("Trying to send new goals in state %d. Ignoring",
        static_cast<int>(state_));
      return;
  }

  msg.header = goals.header;
  msg.user_id = id_;
  msg.seq = last_control_.seq + 1;
  msg.goals = goals;

  try {
    control_out_.set(msg);
  } catch (...) {
    // Nothing was asked (e.g. more goals than a message holds): the caller is told
    state_ = before;
    throw;
  }
}

void
GoalManagerClient::cancel()
{
  component_.debug("Sending nevigation cancelation");

  if (state_ != State::ACCEPTED_AND_NAVIGATING) {
    component_.error("Triying to cancel a non-active navigation (state %d)",
      static_cast<int>(state_));
    return;
  }

  crom::easynav_interfaces::msg::NavigationControl msg;
  msg.type = crom::easynav_interfaces::msg::NavigationControl::CANCEL;
  msg.header = last_control_.header;
  msg.user_id = id_;
  msg.seq = last_control_.seq + 1;


  component_.debug("Navigation cancelation sent");
  control_out_.set(msg);
}

void
GoalManagerClient::pause()
{
  component_.debug("Sending navigation pause");

  // Unlike cancel(), pause()/resume() are not restricted to a goal this
  // client itself commanded: any GoalManagerClient may pause/resume whatever
  // navigation is currently active (e.g. an operator tool or a fleet-level
  // conflict monitor pausing a robot it doesn't own).
  crom::easynav_interfaces::msg::NavigationControl msg;
  msg.type = crom::easynav_interfaces::msg::NavigationControl::PAUSE;
  msg.header = last_control_.header;
  msg.user_id = id_;
  msg.seq = last_control_.seq + 1;

  component_.debug("Navigation pause sent");
  control_out_.set(msg);
}

void
GoalManagerClient::resume()
{
  component_.debug("Sending navigation resume");

  crom::easynav_interfaces::msg::NavigationControl msg;
  msg.type = crom::easynav_interfaces::msg::NavigationControl::RESUME;
  msg.header = last_control_.header;
  msg.user_id = id_;
  msg.seq = last_control_.seq + 1;

  component_.debug("Navigation resume sent");
  control_out_.set(msg);
}

void
GoalManagerClient::reset()
{
  if (state_ == State::NAVIGATION_FINISHED || state_ == State::NAVIGATION_REJECTED ||
    state_ == State::NAVIGATION_FAILED || state_ == State::NAVIGATION_CANCELLED ||
    state_ == State::ERROR)
  {
    state_ = State::IDLE;
  } else {
    component_.error("Triying to reset navigation in a a non-finished navigation state %d",
      static_cast<int>(state_));
  }
}

}  // namespace easynav
