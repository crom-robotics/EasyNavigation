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

#include <chrono>
#include <exception>
#include <string>

#include "crom/geometry_msgs/msg/twist_stamped.hpp"

#include "easynav_common/Cycles.hpp"
#include "easynav_common/TFInfo.hpp"
#include "easynav_common/Time.hpp"
#include "easynav_core/ControllerMethodBase.hpp"

namespace easynav
{

using namespace std::chrono_literals;

RobotLimits
ControllerMethodBase::get_robot_limits(const LegacyRobotLimitNames & legacy)
{
  auto * provider = limits_provider_;
  RobotLimits limits = provider ? provider->get_robot_limits() : RobotLimits{};

  // The field as a literal: no string is made for a limit without a deprecated name.
  auto apply = [&](const std::string & name, const char * field, double & value) {
      if (name.empty()) {
        return;
      }
      const auto replacement = std::string("controller_node.robot_limits.") + field;
      if (provider && provider->is_robot_limit_configured(field)) {
        double ignored = value;
        if (read_deprecated_parameter(name, ignored)) {
          get_component().warn(
            "[%s] '%s.%s' is deprecated and ignored: '%s' takes precedence",
            get_plugin_name().c_str(), get_plugin_name().c_str(), name.c_str(),
            replacement.c_str());
        }
        return;
      }
      get_deprecated_parameter(name, replacement, value);
    };

  apply(legacy.max_linear_vel, "max_linear_vel", limits.max_linear_vel);
  apply(legacy.min_linear_vel, "min_linear_vel", limits.min_linear_vel);
  apply(legacy.max_angular_vel, "max_angular_vel", limits.max_angular_vel);
  apply(legacy.max_linear_acc, "max_linear_acc", limits.max_linear_acc);
  apply(legacy.max_linear_decel, "max_linear_decel", limits.max_linear_decel);
  apply(legacy.max_angular_acc, "max_angular_acc", limits.max_angular_acc);
  apply(legacy.max_angular_decel, "max_angular_decel", limits.max_angular_decel);

  if (provider) {
    // A deprecated linear limit applies to the lateral one too, unless that is configured.
    default_lateral_limits(
      limits, [provider](const std::string & field) {
        return provider->is_robot_limit_configured(field);
      });
    provider->set_robot_limits(limits);  // What the smoother enforces too.
  }
  return limits;
}

bool
ControllerMethodBase::get_deprecated_parameter(
  const std::string & name, const std::string & replacement, double & value)
{
  if (!read_deprecated_parameter(name, value)) {
    return false;
  }
  get_component().warn(
    "[%s] '%s.%s' is deprecated: configure '%s' instead. It will stop working soon.",
    get_plugin_name().c_str(), get_plugin_name().c_str(), name.c_str(), replacement.c_str());
  return true;
}

bool
ControllerMethodBase::read_deprecated_parameter(const std::string & name, double & value)
{
  // Configured: given in the parameters (files or command line).
  if (!get_component().param_given(get_plugin_name() + "." + name)) {
    return false;
  }
  value = parameter(name, value);
  return true;
}

void
ControllerMethodBase::internal_update_rt(crom::Cycle & cycle, NavState & nav_state)
{
  bool failed = false;
  const CycleInProgress in_progress(cycle);
  // Asked for outside the try: a plugin that was not initialized is always an error.
  const crom::SpanName & span = update_rt_span();
  count_rt_run(cycle.now(), nav_state);
  try {
    auto traced = cycle.span(span);
    update_rt(nav_state);
  } catch (const std::exception & e) {
    // A faulty plugin must not bring down EasyNav.
    static crom::Throttle rarely(1s);
    if (rarely()) {
      get_component().error(
        "Exception in update_rt() of controller [%s]: %s", get_plugin_name().c_str(), e.what());
    }
    failed = true;
  } catch (...) {
    static crom::Throttle rarely(1s);
    if (rarely()) {
      get_component().error(
        "Unknown exception in update_rt() of controller [%s]", get_plugin_name().c_str());
    }
    failed = true;
  }
  if (failed) {
    // No valid command: stop the robot rather than leave what the plugin wrote, or the last.
    crom::geometry_msgs::msg::TwistStamped zero_speed;
    zero_speed.header.stamp = to_stamp(cycle.now());
    zero_speed.header.frame_id = get_tf_info().robot_frame;
    try {
      nav_state.set("cmd_vel", zero_speed);
    } catch (const std::exception & refused) {
      // Failing safe must not fail: said, and the node's own timeout stops the robot.
      static crom::Throttle seldom(1s);
      if (seldom()) {
        get_component().error(
          "Controller [%s] could not leave a stop command: %s", get_plugin_name().c_str(),
          refused.what());
      }
    }
  }
}

}  // namespace easynav
