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
/// \brief Declaration of the GoalManagerClient class.

#ifndef EASYNAV_SYSTEM__GOALMANAGERCLIENT_HPP_
#define EASYNAV_SYSTEM__GOALMANAGERCLIENT_HPP_

#include <string>

#include "crom/crom.hpp"

#include "crom/easynav_interfaces/msg/navigation_control.hpp"
#include "crom/geometry_msgs/msg/pose_stamped.hpp"
#include "crom/nav_msgs/msg/goals.hpp"

namespace easynav
{

/**
 * @class GoalManagerClient
 * @brief Client-side interface for interacting with GoalManager.
 *
 * Sends navigation goals and follows them: update(), which the user calls in its cycle or
 * loop, takes in the acceptances, feedback and results that arrived since the last call, and
 * the state and the getters tell what they said. Nothing changes between two calls of it.
 */
class GoalManagerClient
{
public:
  /**
   * @enum State
   * @brief Internal state of the client-side goal manager.
   */
  enum class State
  {
    IDLE,
    SENT_GOAL,
    SENT_PREEMPT,
    ACCEPTED_AND_NAVIGATING,
    NAVIGATION_FINISHED,
    NAVIGATION_REJECTED,
    NAVIGATION_FAILED,
    NAVIGATION_CANCELLED,
    ERROR
  };

  /**
   * @brief Constructor.
   * @param component Component of the user: its topics and log are the ones used. It must
   * outlive the client. Its name tells the client apart among those of a GoalManager.
   */
  explicit GoalManagerClient(crom::Component & component);

  /**
   * @brief Takes in what the GoalManager said since the last call, every message of it.
   *
   * Call it in every cycle or turn of the loop of the user, before looking at the state.
   */
  void update();

  /**
   * @brief Send a single goal to the GoalManager.
   * @param goal PoseStamped representing the goal.
   */
  void send_goal(const crom::geometry_msgs::msg::PoseStamped & goal);

  /**
   * @brief Send a list of goals to the GoalManager.
   * @param goals List of goals to navigate.
   * @throws crom::Error if they cannot be sent (e.g. more goals than a message holds):
   * nothing was asked then.
   */
  void send_goals(const crom::nav_msgs::msg::Goals & goals);

  /**
   * @brief Cancel the current goal.
   */
  void cancel();

  /**
   * @brief Pause the currently active EasyNav navigation.
   *
   * This request is not restricted to the current goal owner (e.g. operator
   * tools may pause/resume navigation). EasyNav keeps running its full cycle,
   * but publishes zero velocity until @ref resume is called.
   */
  void pause();

  /**
   * @brief Resume a previously paused goal.
   */
  void resume();

  /**
   * @brief Whether the currently navigating goal is paused.
   * @return True if paused.
   */
  [[nodiscard]] bool is_paused() const {return paused_;}

  /**
   * @brief Reset internal client state.
   */
  void reset();

  /**
   * @brief Get the current internal state.
   * @return Current State.
   */
  [[nodiscard]] State get_state() const {return state_;}

  /**
  * @brief Check whether another reader besides the client is present on the control topic.
  * @return True if at least one additional control-topic reader is detected.
  */
  [[nodiscard]] bool is_connected() const
  {
    return control_out_.readers() > 1;
  }

  /**
   * @brief Get the last control message sent or received.
   * @return Reference to the last control message.
   */
  [[nodiscard]] const crom::easynav_interfaces::msg::NavigationControl & get_last_control() const;

  /**
   * @brief Get the most recent feedback received.
   * @return Reference to the last feedback message.
   */
  [[nodiscard]] const crom::easynav_interfaces::msg::NavigationControl & get_feedback() const;

  /**
   * @brief Get the last result message received.
   * @return Reference to the last result message.
   */
  [[nodiscard]] const crom::easynav_interfaces::msg::NavigationControl & get_result() const;

private:
  /// @brief Component of the user (outlives the client).
  crom::Component & component_;

  /// @brief Control commands (events: it keeps its last messages for whoever drains).
  crom::Out<crom::easynav_interfaces::msg::NavigationControl> control_out_;

  /// @brief Control responses, feedback, and results.
  crom::In<crom::easynav_interfaces::msg::NavigationControl> control_in_;

  /// @brief Last received control message.
  crom::easynav_interfaces::msg::NavigationControl last_control_;

  /// @brief Last feedback message.
  crom::easynav_interfaces::msg::NavigationControl last_feedback_;

  /// @brief Last result message.
  crom::easynav_interfaces::msg::NavigationControl last_result_;

  /// @brief My ID.
  std::string id_;

  /// @brief Internal state of the client.
  State state_ {State::IDLE};

  /// @brief Whether the currently navigating goal is paused.
  bool paused_ {false};

  /// @brief Attends a control message that arrived.
  void handle_control(const crom::easynav_interfaces::msg::NavigationControl & msg);
};

}  // namespace easynav

#endif  // EASYNAV_SYSTEM__GOALMANAGERCLIENT_HPP_
