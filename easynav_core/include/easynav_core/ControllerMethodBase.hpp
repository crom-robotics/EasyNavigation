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
/// \brief Abstract base class for control methods in Easy Navigation.

#ifndef EASYNAV_CORE__CONTROLLERMETHODBASE_HPP_
#define EASYNAV_CORE__CONTROLLERMETHODBASE_HPP_

#include <optional>
#include <string>

#include "geometry_msgs/msg/twist_stamped.hpp"

#include "easynav_common/types/NavState.hpp"
#include "easynav_core/MethodBase.hpp"
#include "easynav_core/RobotLimits.hpp"

namespace easynav
{

/**
 * @class ControllerMethodBase
 * @brief Base class for control methods: they compute the velocity command of each
 * real-time cycle ("cmd_vel" in the NavState), at "<plugin>.rt_freq".
 */
class ControllerMethodBase : public MethodBase
{
public:
  ControllerMethodBase() = default;
  virtual ~ControllerMethodBase() = default;

  /**
   * @brief Runs the control method: what the controller node calls in every cycle of the
   * plugin. A method that throws does not bring EasyNav down: the robot is stopped instead of
   * being sent the last command again.
   */
  /// @return The command it gave (set_command()); a stop if update_rt() failed; nothing if
  /// it gave none.
  std::optional<geometry_msgs::msg::TwistStamped> internal_update_rt(
    crom::Cycle & cycle, NavState & nav_state);

  /// @brief Who owns the robot limits: the controller node. Null: the defaults.
  void set_robot_limits_provider(RobotLimitsProvider * provider) {limits_provider_ = provider;}

  /**
   * @brief The robot limits ("controller_node.robot_limits.*").
   * @param legacy This plugin's deprecated parameters for each limit, relative to its name:
   * applied, with a warning, unless "robot_limits" configures that limit.
   */
  RobotLimits get_robot_limits(const LegacyRobotLimitNames & legacy = {});

protected:
  /// @brief The velocity command of this update: what the node proposes to its mux. Only from
  /// update_rt().
  void set_command(const geometry_msgs::msg::TwistStamped & cmd) {command_ = cmd;}

  /**
   * @brief Reads a deprecated parameter of this plugin, if it was given, and warns.
   * @param name Its name, relative to the plugin.
   * @param replacement What to configure instead, for the warning.
   * @param value Takes its value, if it was given.
   * @return Whether it was given.
   */
  bool get_deprecated_parameter(
    const std::string & name, const std::string & replacement, double & value);

  /**
   * @brief The control law: writes "cmd_vel" (a geometry_msgs/TwistStamped) in the NavState.
   * @param cycle The cycle it runs in: its time, and its trace.
   */
  virtual void update_rt(
    [[maybe_unused]] crom::Cycle & cycle, [[maybe_unused]] NavState & nav_state) {}

private:
  bool read_deprecated_parameter(const std::string & name, double & value);

  RobotLimitsProvider * limits_provider_ {nullptr};
  std::optional<geometry_msgs::msg::TwistStamped> command_;
};

}  // namespace easynav

#endif  // EASYNAV_CORE__CONTROLLERMETHODBASE_HPP_
