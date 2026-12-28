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

#include <string>

#include "crom/geometry_msgs/msg/twist_stamped.hpp"

#include "easynav_common/types/NavState.hpp"
#include "easynav_core/MethodBase.hpp"
#include "easynav_core/RobotLimits.hpp"

namespace easynav
{

/**
 * @class ControllerMethodBase
 * @brief Base class for control methods: they compute the velocity command of each
 * real-time cycle, at "<plugin>.rt_freq", and leave it in the navigation state as "cmd_vel"
 * (geometry_msgs/TwistStamped).
 */
class ControllerMethodBase : public MethodBase
{
public:
  ControllerMethodBase() = default;
  virtual ~ControllerMethodBase() = default;

protected:
  /// @brief The rates it counts and tells.
  [[nodiscard]] CountedRates counted_rates() const override {return {true, false};}

public:
  /// @brief Runs update_rt() in `cycle`: called by the node, in its real-time stage. If
  /// the plugin fails, the command left in the navigation state ("cmd_vel") is a stop.
  void internal_update_rt(crom::Cycle & cycle, NavState & nav_state);

  /// @brief Who owns the robot limits: the controller node. Null: the defaults.
  void set_robot_limits_provider(RobotLimitsProvider * provider) {limits_provider_ = provider;}

  /**
   * @brief The robot limits ("controller_node.robot_limits.*").
   * @param legacy This plugin's deprecated parameters for each limit, relative to its name:
   * applied, with a warning, unless "robot_limits" configures that limit.
   */
  RobotLimits get_robot_limits(const LegacyRobotLimitNames & legacy = {});

protected:
  /**
   * @brief Reads a deprecated parameter of this plugin, if it was given, and warns.
   * @param name Its name, relative to the plugin.
   * @param replacement What to configure instead, for the warning.
   * @param value Takes its value, if it was given.
   * @return Whether it was given.
   */
  bool get_deprecated_parameter(
    const std::string & name, const std::string & replacement, double & value);

  /// @brief Computes the command with what the navigation state has (path, pose,
  /// perceptions) and leaves it there as "cmd_vel" (geometry_msgs/TwistStamped).
  virtual void update_rt([[maybe_unused]] NavState & nav_state) {}

private:
  bool read_deprecated_parameter(const std::string & name, double & value);

  RobotLimitsProvider * limits_provider_ {nullptr};
};

}  // namespace easynav

#endif  // EASYNAV_CORE__CONTROLLERMETHODBASE_HPP_
