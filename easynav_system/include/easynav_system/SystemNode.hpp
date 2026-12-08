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
/// \brief Declaration of the SystemNode class, which puts EasyNav together and runs it.

#ifndef EASYNAV_SYSTEM__SYSTEMNODE_HPP_
#define EASYNAV_SYSTEM__SYSTEMNODE_HPP_

#include <atomic>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "std_msgs/msg/string.hpp"

#include "easynav_common/types/NavState.hpp"
#include "easynav_controller/ControllerNode.hpp"
#include "easynav_core/NodeBase.hpp"
#include "easynav_core/SystemActions.hpp"
#include "easynav_localizer/LocalizerNode.hpp"
#include "easynav_maps_manager/MapsManagerNode.hpp"
#include "easynav_planner/PlannerNode.hpp"
#include "easynav_recovery/RecoveryManagerNode.hpp"
#include "easynav_sensors/SensorsNode.hpp"
#include "easynav_system/GoalManager.hpp"

namespace easynav
{

/**
 * @class SystemNode
 * @brief EasyNav as a whole: the component "system_node", the six nodes it puts together,
 * and the two loops that run them.
 *
 * **One life cycle.** EasyNav is configured, activated, deactivated and shut down as one:
 * the life cycle is the one of "system_node" (`crom lifecycle set /system_node ...`), and
 * the components of the other nodes follow it. This node runs the code for each transition:
 * it takes every node through it, in order, and if one of them cannot, none stays half way.
 *
 * **Two loops, with the schedule in sight.** run() builds two sequences of stages, each
 * stage a kind of cycles of one of the components, at its own rate. CROM keeps the rates
 * without drift, counts every cycle that ran, was late or was skipped, and traces when each
 * stage ran: `crom ps` and `crom trace` show the schedule EasyNav really keeps.
 *
 *     real time, in its thread, "rt_freq" times per second ("use_real_time"):
 *       /sensors_node:rt         every cycle     the sensors are read
 *       /localizer_node:rt       <loc>.rt_freq   where the robot is
 *       /controller_node:rt      <ctrl>.rt_freq  the command is computed
 *       /recovery_node:rt        <rec>.rt_freq   the recovery system has its say
 *       /controller_node:cmd_vel every cycle     the command is selected, smoothed, sent
 *
 *     the rest, "freq" times per second:
 *       /system_node             every cycle     life cycle, supervision
 *       /sensors_node            every cycle     groups of sensors, points for whoever looks
 *       /localizer_node          <loc>.freq      localization that is not real-time
 *       /maps_manager_node       <map>.freq      the maps
 *       /system_node:goals       every cycle     goals: requests, progress, arrival
 *       /planner_node            <plan>.freq     the path to the goals
 *       /recovery_node           <rec>.freq      the recovery system looks at it all
 *
 * A stage works on what the stages before it left in this very cycle (the NavState, and
 * for inputs and transforms the picture of when its step began). Nothing runs because a
 * message arrived: every stage runs when the schedule says.
 *
 * It is also what the recovery system asks things of (SystemActions).
 */
class SystemNode : public NodeBase, public SystemActions
{
public:
  /// @brief The name of the cycles of this node that attend the goals.
  static constexpr char kGoalsCycle[] = "goals";

  /// @brief How a run of EasyNav ended.
  struct Result
  {
    /// Whether it ended in order: asked to stop, or after the cycles it was given.
    bool ok {true};
    /// Why it ended otherwise.
    std::string reason;
    /// What each loop did: the sequence as a whole and each of its stages, in order.
    crom::SequenceReport rt;
    crom::SequenceReport nort;
  };

  /// @param arguments The command line every component of EasyNav takes its parameters
  /// from; none: the one of the process.
  explicit SystemNode(const NodeArguments & arguments = std::nullopt);
  ~SystemNode() override;

  /**
   * @brief Runs EasyNav: configures it, activates it and runs its two loops until it is
   * told to stop (SIGINT, SIGTERM, a shutdown of its life cycle, a request of the recovery
   * system), and then leaves the robot stopped.
   * @param max_cycles For tests: ends after this many cycles of the loop that is not
   * real-time.
   */
  Result run(std::optional<std::uint64_t> max_cycles = std::nullopt);

  /**
   * @brief The code of EasyNav for a transition of its life cycle: every node is taken
   * through it, in order. Called by the life cycle of "system_node".
   * @return Whether EasyNav made the transition; if not, it stays where it was.
   */
  bool on_transition(crom::Transition transition);

  /// @brief The NavState every node works on.
  [[nodiscard]] std::shared_ptr<NavState> get_nav_state() const {return nav_state_;}

  /// @brief Whether a shutdown was requested (see request_shutdown()).
  [[nodiscard]] bool is_shutdown_requested() const {return shutdown_requested_;}

  /// @brief Reason of the shutdown request; empty if none.
  [[nodiscard]] std::string get_shutdown_reason() const;

  /// @brief Aborts the active mission, if any (SystemActions).
  void abort_mission(const std::string & reason) override;

  /// @brief Holds or releases the mission's progress (SystemActions).
  void hold_mission_progress(bool hold) override;

  /// @brief Requests EasyNav to terminate (SystemActions). The reason is kept, and
  /// run() ends with it.
  void request_shutdown(const std::string & reason) override;

  ControllerNode & controller_node() {return *controller_node_;}
  LocalizerNode & localizer_node() {return *localizer_node_;}
  MapsManagerNode & maps_manager_node() {return *maps_manager_node_;}
  PlannerNode & planner_node() {return *planner_node_;}
  SensorsNode & sensors_node() {return *sensors_node_;}
  RecoveryManagerNode & recovery_node() {return *recovery_node_;}

protected:
  bool on_configure() override;
  bool on_activate() override;
  bool on_deactivate() override;
  bool on_cleanup() override;
  void on_shutdown() override;

private:
  // The nodes, in the order they are taken through a transition.
  std::vector<NodeBase *> nodes();

  // Reads "robot_geometry.*" and sets RobotGeometryRegistry.
  void configure_robot_geometry();

  // Checks the parameters of this node; reports every invalid one.
  bool check_system_parameters();

  // A stage cannot run more often than its loop: reports every rate that would.
  bool check_stage_rates();

  // The step of the main cycles of this node: supervision.
  void supervise(crom::Cycle & cycle);

  crom::SequenceReport run_rt(bool realtime);

  // Declared first: the nodes below are destroyed before it.
  std::shared_ptr<NavState> nav_state_;

  std::unique_ptr<ControllerNode> controller_node_;
  std::unique_ptr<LocalizerNode> localizer_node_;
  std::unique_ptr<MapsManagerNode> maps_manager_node_;
  std::unique_ptr<PlannerNode> planner_node_;
  std::unique_ptr<SensorsNode> sensors_node_;
  std::unique_ptr<RecoveryManagerNode> recovery_node_;

  // Kept across cleanup and configure: the mission is not lost.
  std::unique_ptr<GoalManager> goal_manager_;

  // What the recovery system asks things of: this node, for as long as it lives.
  std::shared_ptr<SystemActions> actions_;

  double rt_freq_ {200.0};
  double freq_ {200.0};

  // Set by request_shutdown(): the loops end, and the reason is told.
  std::atomic<bool> shutdown_requested_ {false};
  std::string shutdown_reason_;
  mutable std::mutex shutdown_reason_mutex_;

  // Tells the real-time loop to end when the other one did.
  std::atomic<bool> stop_ {false};

  // The whole NavState as text, for whoever looks ("easynav_navstate").
  crom::Out<std_msgs::msg::String> navstate_pub_;
};

}  // namespace easynav

#endif  // EASYNAV_SYSTEM__SYSTEMNODE_HPP_
