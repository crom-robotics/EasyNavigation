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
/// \brief Implementation of RecoveryManagerBase.

#include <chrono>
#include <exception>
#include <memory>
#include <string>
#include <vector>

#include "easynav_common/Cycles.hpp"
#include "easynav_common/TFInfo.hpp"
#include "easynav_common/Time.hpp"
#include "easynav_core/RecoveryManagerBase.hpp"
#include "easynav_core/VelocityCommand.hpp"

namespace easynav
{

using namespace std::chrono_literals;

void
RecoveryManagerBase::internal_update(crom::Cycle & cycle, NavState & nav_state)
{
  const CycleInProgress in_progress(cycle);
  // Asked for outside the try: a plugin that was not initialized is always an error.
  const crom::SpanName & span = update_span();
  try {
    auto traced = cycle.span(span);
    update(nav_state);
  } catch (const std::exception & e) {
    static crom::Throttle rarely(1s);
    if (rarely()) {
      get_component().error(
        "Exception in update() of recovery manager [%s]: %s", get_plugin_name().c_str(),
        e.what());
    }
  }
}

bool
RecoveryManagerBase::internal_update_rt(crom::Cycle & cycle, NavState & nav_state)
{
  const CycleInProgress in_progress(cycle);
  // Asked for outside the try: a plugin that was not initialized is always an error.
  const crom::SpanName & span = update_rt_span();
  try {
    auto traced = cycle.span(span);
    return update_rt(nav_state);
  } catch (const std::exception & e) {
    static crom::Throttle rarely(1s);
    if (rarely()) {
      get_component().error(
        "Exception in update_rt() of recovery manager [%s]: %s -- failing safe (stopping)",
        get_plugin_name().c_str(), e.what());
    }
    crom::geometry_msgs::msg::TwistStamped stop;
    stop.header.stamp = to_stamp(cycle.now());
    stop.header.frame_id = get_tf_info().robot_frame;
    try {
      override_velocity(nav_state, stop);
    } catch (const std::exception & failed) {
      // Failing safe must not fail: said, and the controller's own timeout stops the robot.
      static crom::Throttle seldom(1s);
      if (seldom()) {
        get_component().error(
          "Recovery manager [%s] could not override the command: %s",
          get_plugin_name().c_str(), failed.what());
      }
    }
    return true;
  }
}

void
RecoveryManagerBase::command_velocity(
  NavState & nav_state, const crom::geometry_msgs::msg::TwistStamped & cmd)
{
  velocity_command::propose(nav_state, VelocitySource::TAKEOVER, cmd);
}

void
RecoveryManagerBase::override_velocity(
  NavState & nav_state, const crom::geometry_msgs::msg::TwistStamped & cmd)
{
  velocity_command::propose(nav_state, VelocitySource::OVERRIDE, cmd);
}

void
RecoveryManagerBase::abort_mission(const std::string & reason)
{
  if (auto actions = system_actions_.lock()) {
    actions->abort_mission(reason);
  } else {
    get_component().warn(
      "Recovery manager [%s] cannot abort the mission (%s): no system",
      get_plugin_name().c_str(), reason.c_str());
  }
}

void
RecoveryManagerBase::hold_mission_progress(bool hold)
{
  if (auto actions = system_actions_.lock()) {
    actions->hold_mission_progress(hold);
  } else {
    get_component().warn(
      "Recovery manager [%s] cannot %s the mission progress: no system",
      get_plugin_name().c_str(), hold ? "hold" : "release");
  }
}

void
RecoveryManagerBase::request_shutdown(const std::string & reason)
{
  if (auto actions = system_actions_.lock()) {
    actions->request_shutdown(reason);
  } else {
    get_component().warn(
      "Recovery manager [%s] cannot request a shutdown (%s): no system",
      get_plugin_name().c_str(), reason.c_str());
  }
}

bool
RecoveryManagerBase::request_reconfigure(
  const std::vector<ParameterChange> & changes, const std::string & reason)
{
  if (auto actions = system_actions_.lock()) {
    return actions->request_reconfigure(changes, reason);
  }
  get_component().warn(
    "Recovery manager [%s] cannot reconfigure EasyNav (%s): no system",
    get_plugin_name().c_str(), reason.c_str());
  return false;
}

bool
RecoveryManagerBase::request_restore_parameters(const std::string & reason)
{
  if (auto actions = system_actions_.lock()) {
    return actions->request_restore_parameters(reason);
  }
  get_component().warn(
    "Recovery manager [%s] cannot restore the parameters of EasyNav (%s): no system",
    get_plugin_name().c_str(), reason.c_str());
  return false;
}

std::vector<std::string>
RecoveryManagerBase::get_reconfigured_parameters() const
{
  if (auto actions = system_actions_.lock()) {
    return actions->get_reconfigured_parameters();
  }
  return {};
}

}  // namespace easynav
