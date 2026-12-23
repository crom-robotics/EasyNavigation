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
/// \brief Actions a recovery system may take on the navigation system as a whole.

#ifndef EASYNAV_CORE__SYSTEMACTIONS_HPP_
#define EASYNAV_CORE__SYSTEMACTIONS_HPP_

#include <string>
#include <vector>

#include "crom/crom.hpp"


namespace easynav
{

/// @brief A parameter of a node of EasyNav to change (see SystemActions::request_reconfigure()):
/// `{"controller_node", {"robot_limits.max_linear_vel", 0.1}}`.
struct ParameterChange
{
  /// The name of the node: "system_node", "controller_node", "planner_node"...
  std::string node;
  /// The parameter and its new value, of any type a parameter has.
  crom::ParamSetting setting;
};

/**
 * @class SystemActions
 * @brief What a recovery system can ask of EasyNav beyond commanding velocity.
 *
 * Implemented by SystemNode and handed to the recovery manager (RecoveryManagerBase), so a
 * recovery system acts on the mission and on EasyNav's lifecycle through this interface instead
 * of through signals that other components would have to know about.
 */
class SystemActions
{
public:
  virtual ~SystemActions() = default;

  /**
   * @brief Aborts the active mission, if any, telling its client why.
   * @param reason Human-readable cause, sent to the client.
   */
  virtual void abort_mission(const std::string & reason) = 0;

  /**
   * @brief Holds (or releases) the mission's progress.
   *
   * While held, the mission stays active and its feedback keeps flowing, but no goal is taken
   * as reached: the recovery system is handling a problem (e.g. localization diverged), so the
   * robot pose cannot be trusted to decide that the robot arrived. The hold lasts until
   * released, across missions.
   *
   * @param hold True to hold the mission's progress, false to release it.
   */
  virtual void hold_mission_progress(bool hold) = 0;

  /**
   * @brief Asks EasyNav to terminate because of an unrecoverable problem.
   *
   * EasyNav stops the robot, leaves Active through the lifecycle's error path
   * (ErrorProcessing -> Finalized) and exits, reporting \p reason.
   *
   * @param reason Human-readable cause, reported on termination.
   */
  virtual void request_shutdown(const std::string & reason) = 0;

  /**
   * @brief Asks EasyNav to change parameters and reconfigure to apply them.
   *
   * Applied once the cycles in progress end, not during the call: EasyNav goes active ->
   * inactive -> unconfigured, sets the parameters, and goes back to active. The mission
   * goes on, and the robot only stops during the transitions. The recovery system is
   * reloaded too (a new instance): what it must remember is in
   * get_reconfigured_parameters(). If the new values do not apply, the previous ones are
   * restored. If EasyNav is not active, it waits until it is. A newer request replaces a
   * pending one. Only from the update of the recovery system that is not real-time.
   *
   * @param changes Parameters to change.
   * @param reason Human-readable cause, logged.
   * @return false if rejected, and then nothing changes: a node that is not of EasyNav, or a
   * parameter its node does not have (a system that cannot reconfigure rejects every request).
   */
  virtual bool request_reconfigure(
    [[maybe_unused]] const std::vector<ParameterChange> & changes,
    [[maybe_unused]] const std::string & reason) {return false;}

  /**
   * @brief Asks EasyNav to restore every parameter changed by request_reconfigure() to its
   * value before the first change, and reconfigure to apply them. Nothing to do if none
   * changed.
   * @param reason Human-readable cause, logged.
   * @return false if rejected.
   */
  virtual bool request_restore_parameters([[maybe_unused]] const std::string & reason)
  {
    return false;
  }

  /// @brief The parameters changed by request_reconfigure() and not restored yet, as
  /// "<node>/<parameter>".
  [[nodiscard]] virtual std::vector<std::string> get_reconfigured_parameters() const {return {};}
};

}  // namespace easynav

#endif  // EASYNAV_CORE__SYSTEMACTIONS_HPP_
