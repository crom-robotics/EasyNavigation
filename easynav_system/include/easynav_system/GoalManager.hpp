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
/// \brief Declaration of the GoalManager class.

#ifndef EASYNAV_SYSTEM__GOALMANAGER_HPP_
#define EASYNAV_SYSTEM__GOALMANAGER_HPP_

#include <atomic>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>

#include "crom/crom.hpp"

#include "crom/easynav_interfaces/msg/navigation_control.hpp"
#include "crom/easynav_interfaces/msg/goal_manager_info.hpp"
#include "crom/geometry_msgs/msg/pose_stamped.hpp"
#include "crom/nav_msgs/msg/goals.hpp"

#include "easynav_common/types/NavState.hpp"

namespace easynav
{

/**
 * @class GoalManager
 * @brief Handles navigation goals, their lifecycle, and command interface.
 *
 * It is the server side of the navigation control protocol ("easynav_control"): update(),
 * called in every cycle of the system, attends the control messages and the goal poses
 * ("goal_pose") that arrived since the last one, follows the progress of the mission against
 * the robot pose (NavState key "robot_pose"), and tells about it: feedback and the end of the
 * mission on "easynav_control", and a summary on "easynav_manager_info".
 *
 * What the rest of the navigation needs of the mission is in the NavState, written by the
 * manager alone: "goals" (nav_msgs Goals), "navigation_state" (State), "navigation_paused"
 * (bool) and "goal_tolerance.position", "goal_tolerance.height", "goal_tolerance.yaw" (double).
 * Every view it is given must be of the same state and the same owner.
 */
class GoalManager
{
public:
  /**
   * @enum State
   * @brief Current internal goal state.
   */
  enum class State
  {
    IDLE,   ///< No active goal.
    ACTIVE  ///< A goal is currently being pursued.
  };

  /**
   * @struct GoalTolerance
   * @brief A structure to represent the goal tolerances.
   */
  struct GoalTolerance
  {
    /// Positional tolerance for x/y in meters.
    double position {0.03};
    /// Positional tolerance for z axis in meters. Large default: height ignored.
    double height {10000.0};
    /// Angular tolerance in radians for the yaw angle.
    double yaw {0.01};
  };

  /**
   * @brief Constructor.
   * @param nav_state Navigation state: its keys are set from the start (no mission, no goals).
   * @param component Component of the system: its parameters, topics, clock and log are the
   * ones used. It must outlive the manager.
   */
  GoalManager(NavState & nav_state, crom::Component & component);

  /**
   * @brief Get current goals.
   * @return Goals message.
   */
  [[nodiscard]] inline crom::nav_msgs::msg::Goals get_goals() const {return goals_;}

  /**
   * @brief Revision of the goals: it changes whenever they do (new request, goal reached,
   * cancel, end of the mission), whatever their stamps.
   */
  [[nodiscard]] inline uint64_t get_goals_revision() const {return goals_revision_;}

  /**
   * @brief Get current internal goal state.
   * @return GoalManager::State value.
   */
  [[nodiscard]] inline State get_state() const {return state_;}

  /**
   * @brief Whether the current navigation (if any) is currently paused.
   * @return True if paused.
   */
  [[nodiscard]] inline bool is_paused() const {return paused_;}

  /**
   * @brief Mark the current goal as successfully completed.
   */
  void set_finished();

  /**
   * @brief Mark the current goal as failed.
   * @param reason Textual explanation.
   */
  void set_failed(const std::string & reason);

  /**
   * @brief Mark the system as in error state.
   * @param reason Textual explanation.
   */
  void set_error(const std::string & reason);

  /**
   * @brief Holds or releases the mission's progress.
   *
   * While held, update() keeps publishing feedback but takes no goal as reached: the robot pose
   * cannot be trusted (see SystemActions::hold_mission_progress()).
   */
  void set_progress_held(bool held);

  /// @brief Whether the mission's progress is held (see set_progress_held()).
  [[nodiscard]] bool is_progress_held() const {return progress_held_;}

  /**
   * @brief Attends the control messages and goal poses that arrived since the last call, and
   * then updates the mission: feedback, goals reached and its end.
   * @param cycle Cycle it is called in: its time is the time of the whole update.
   * @param nav_state View of that cycle: the robot pose is read from it, and whatever the
   * update decides is left in it before it returns.
   */
  void update(crom::Cycle & cycle, NavState & nav_state);

  /// @brief Its outputs, which the activity that runs update() names (CROM D-161: in a
  /// component with several activities, the one that writes an output owns it).
  crom::Out<crom::easynav_interfaces::msg::NavigationControl> & control_output()
  {
    return control_out_;
  }
  crom::Out<crom::easynav_interfaces::msg::GoalManagerInfo> & info_output() {return info_out_;}

  /// @brief (Re)reads the parameters (on every configure: the GoalManager outlives cleanup)
  /// and leaves the tolerances in the NavState.
  void read_parameters(NavState & nav_state);

  /**
   * @brief Check if the robot is currently at the first goal.
   *
   * Compares the current pose against the first target in the list using
   * positional and angular tolerances.
   *
   * @param current_pose Current pose of the robot.
   * @param goal_tolerance Maximum allowed error for the goal position and orientation.
   */
  void check_goals(
    const crom::geometry_msgs::msg::Pose & current_pose,
    const GoalTolerance & goal_tolerance
  );

private:
  /// @brief Sends a control message; one that cannot be sent is told in the log.
  void tell(const crom::easynav_interfaces::msg::NavigationControl & msg);

  /// @brief Component of the system (outlives the manager).
  crom::Component & component_;

  /// @brief Goal tolerance (translation and rotation).
  GoalTolerance goal_tolerance_ {};

  /// @brief Currently active goals.
  crom::nav_msgs::msg::Goals goals_;

  /// @brief Incremented on every change of goals_ (see get_goals_revision()).
  uint64_t goals_revision_ {0};

  /// @brief Control responses (events: it keeps its last messages for whoever drains).
  crom::Out<crom::easynav_interfaces::msg::NavigationControl> control_out_;

  /// @brief External goal control commands.
  crom::In<crom::easynav_interfaces::msg::NavigationControl> control_in_;

  /// @brief Pose-stamped goals (GUI or RViz).
  crom::In<crom::geometry_msgs::msg::PoseStamped> goal_pose_in_;

  /// @brief Internal info.
  crom::Out<crom::easynav_interfaces::msg::GoalManagerInfo> info_out_;

  /// @brief Last navigation control message received, or feedback sent.
  crom::easynav_interfaces::msg::NavigationControl last_control_;

  /// @brief My ID.
  std::string id_;

  /// @brief ID of the client who sent the current goal.
  std::string current_client_id_;

  /// @brief Whether goal preemption is allowed.
  bool allow_preempt_goal_ {true};

  /// @brief When the current navigation started.
  crom::Time nav_start_time_;

  /// @brief Maximum frequency (Hz) at which FEEDBACK / GoalManagerInfo is published.
  double update_frequency_ {20.0};

  /// @brief Minimum period between consecutive FEEDBACK / GoalManagerInfo publications.
  crom::Duration update_period_;

  /// @brief When FEEDBACK / GoalManagerInfo were last published.
  crom::Time last_update_time_;

  /// @brief Whether feedback/info has been published at least once.
  bool first_update_ {true};

  /// @brief Handle new goal request and populate the response.
  void accept_request(
    const crom::easynav_interfaces::msg::NavigationControl & msg,
    crom::easynav_interfaces::msg::NavigationControl & response, crom::Time now);

  /// @brief Attends a control message that arrived.
  void handle_control(const crom::easynav_interfaces::msg::NavigationControl & msg, crom::Time now);

  /// @brief Attends a goal pose that arrived: a request of its own.
  void handle_goal_pose(const crom::geometry_msgs::msg::PoseStamped & msg, crom::Time now);

  /// @brief Mark current goal as preempted.
  void set_preempted(crom::Time now);

  /// @brief Ends the mission (IDLE, no goals) and tells its client how it ended.
  void end_mission(uint8_t type, const std::string & status_message, crom::Time now);

  /// @brief Internal goal state.
  State state_ {State::IDLE};

  /// @brief Whether the current navigation is paused: EasyNav still runs its
  /// full cycle, but SystemNode publishes zero velocity while this is true.
  bool paused_ {false};

  /// @brief Atomic: also released from a transition (recovery system unloaded).
  std::atomic<bool> progress_held_ {false};

  /// @brief State last left in NavState "navigation_state"; none yet at first.
  std::optional<State> synced_state_;

  /// @brief Pause last left in NavState "navigation_paused"; none yet at first.
  std::optional<bool> synced_paused_;

  /// @brief Revision of goals_ last left in NavState "goals"; none yet at first.
  std::optional<uint64_t> synced_goals_revision_;

  /// @brief Leaves state, pause and goals in the NavState, each one only if it changed.
  void sync(NavState & nav_state);

  /// @brief What update() does before the NavState is told.
  void attend(crom::Cycle & cycle, const NavState & nav_state);

  /// @brief Latest GoalManagerInfo, updated every active cycle (published throttled).
  crom::easynav_interfaces::msg::GoalManagerInfo info_;

  /// @brief A mission was accepted and its end (IDLE info) not yet published.
  bool info_final_pending_ {false};

  /// @brief Publishes the final (IDLE) info once the mission ends, unthrottled.
  void publish_final_info();
};

}  // namespace easynav

#endif  // EASYNAV_SYSTEM__GOALMANAGER_HPP_
