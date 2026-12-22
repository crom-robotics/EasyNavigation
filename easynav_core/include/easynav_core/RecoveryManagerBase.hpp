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
/// \brief Declaration of RecoveryManagerBase, the interface of a recovery system.

#ifndef EASYNAV_CORE__RECOVERYMANAGERBASE_HPP_
#define EASYNAV_CORE__RECOVERYMANAGERBASE_HPP_

#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "crom/geometry_msgs/msg/twist_stamped.hpp"

#include "easynav_core/MethodBase.hpp"
#include "easynav_core/SystemActions.hpp"

namespace easynav
{

/**
 * @class RecoveryManagerBase
 * @brief A whole recovery system, as a plugin: the only recovery code EasyNav depends on.
 *
 * RecoveryManagerNode loads one implementation ("recovery_manager.plugin"), so the recovery
 * system can be replaced without touching the rest of EasyNav. An implementation decides how to
 * detect and handle problems (the default one, easynav_recovery/DefaultRecoveryManager, uses
 * evaluator, mitigation and safety reflex plugins); EasyNav only offers it:
 *
 * Inputs:
 * - update(): every cycle that is not real-time (at "<plugin>.freq"), after the rest of
 *   EasyNav (sensors, localization, maps, goals, planning) has run, reading what they publish.
 * - update_rt(): every real-time cycle (at "<plugin>.rt_freq"), after the controller proposed
 *   its command and before the velocity command is published.
 * - on_activate()/on_deactivate(): EasyNav's activation and deactivation.
 *
 * Outputs:
 * - command_velocity(): take over the robot's motion (preferred over the controller's command,
 *   smoothed within the robot limits).
 * - override_velocity(): emergency override (highest priority, published as is).
 * - abort_mission(), hold_mission_progress(), request_shutdown(), request_reconfigure() and
 *   request_restore_parameters(): see SystemActions.
 * - Anything it publishes for others to read (e.g. on "diagnostics").
 */
class RecoveryManagerBase : public MethodBase
{
public:
  RecoveryManagerBase() = default;
  virtual ~RecoveryManagerBase() = default;

  /// @brief Runs update() without letting it escape or crash the process.
  void internal_update(crom::Cycle & cycle);

  /**
   * @brief Runs update_rt() without letting it escape the RT thread.
   * @return True if the recovery system commanded the robot this cycle. If update_rt() throws,
   * the robot is stopped (emergency override) as a fail-safe and it returns true.
   */
  bool internal_update_rt(crom::Cycle & cycle);

  /// @brief Called when EasyNav is activated.
  virtual void on_activate() {}

  /// @brief Called when EasyNav is deactivated.
  virtual void on_deactivate() {}

  /// @brief Also opens where it proposes velocity commands: here, never in a cycle.
  void initialize(crom::Component & component, const std::string & plugin_name) override;

  /// @brief Set by the node that hosts this plugin (see SystemActions).
  void set_system_actions(std::weak_ptr<SystemActions> actions) {system_actions_ = actions;}

protected:
  /// @brief One cycle that is not real-time: diagnose, decide, act.
  virtual void update(crom::Cycle & cycle) = 0;

  /**
   * @brief One RT cycle, right before the velocity command is published.
   * @return True if it commanded the robot (command_velocity()/override_velocity()).
   */
  virtual bool update_rt(
    [[maybe_unused]] crom::Cycle & cycle) {return false;}

  /// @brief Takes over the robot's motion this RT cycle (preferred over the controller): on
  /// "cmd_vel_takeover". Only from update_rt().
  void command_velocity(const crom::geometry_msgs::msg::TwistStamped & cmd);

  /// @brief Emergency override this RT cycle: highest priority, published without smoothing,
  /// on "cmd_vel_override". Only from update_rt().
  void override_velocity(const crom::geometry_msgs::msg::TwistStamped & cmd);

  /// @brief Aborts the active mission (see SystemActions::abort_mission()).
  void abort_mission(const std::string & reason);

  /// @brief Holds or releases the mission's progress (see SystemActions::hold_mission_progress()).
  void hold_mission_progress(bool hold);

  /// @brief Asks EasyNav to terminate (see SystemActions::request_shutdown()).
  void request_shutdown(const std::string & reason);

  /// @brief Asks EasyNav to change parameters and reconfigure (see
  /// SystemActions::request_reconfigure()). Only from update().
  /// @return false if rejected, or without a system.
  bool request_reconfigure(
    const std::vector<ParameterChange> & changes,
    const std::string & reason);

  /// @brief Asks EasyNav to restore the parameters it changed (see
  /// SystemActions::request_restore_parameters()). Only from update().
  /// @return false if rejected, or without a system.
  bool request_restore_parameters(const std::string & reason);

  /// @brief The parameters changed and not restored yet, as "<node>/<parameter>" (see
  /// SystemActions::get_reconfigured_parameters()). Only from update().
  [[nodiscard]] std::vector<std::string> get_reconfigured_parameters() const;

private:
  std::weak_ptr<SystemActions> system_actions_;
  std::optional<crom::Out<crom::geometry_msgs::msg::TwistStamped>> takeover_out_;
  std::optional<crom::Out<crom::geometry_msgs::msg::TwistStamped>> override_out_;
};

}  // namespace easynav

#endif  // EASYNAV_CORE__RECOVERYMANAGERBASE_HPP_
