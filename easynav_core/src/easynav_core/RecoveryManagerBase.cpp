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

#include <exception>
#include <memory>
#include <stdexcept>
#include <string>

#include "easynav_common/TFInfo.hpp"
#include "easynav_common/Time.hpp"
#include "easynav_core/RecoveryManagerBase.hpp"
#include "easynav_core/VelocityCommand.hpp"

namespace easynav
{

using namespace std::chrono_literals;

void
RecoveryManagerBase::initialize(crom::Component & component, const std::string & plugin_name)
{
  takeover_out_.emplace(
    component.connect_out<geometry_msgs::msg::TwistStamped>(kTakeoverVelocityTopic));
  override_out_.emplace(
    component.connect_out<geometry_msgs::msg::TwistStamped>(kOverrideVelocityTopic));
  MethodBase::initialize(component, plugin_name);
}

void
RecoveryManagerBase::internal_update(crom::Cycle & cycle, NavState & nav_state)
{
  try {
    update(cycle, nav_state);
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
  try {
    return update_rt(cycle, nav_state);
  } catch (const std::exception & e) {
    static crom::Throttle rarely(1s);
    if (rarely()) {
      get_component().error(
        "Exception in update_rt() of recovery manager [%s]: %s -- failing safe (stopping)",
        get_plugin_name().c_str(), e.what());
    }
    geometry_msgs::msg::TwistStamped stop;
    stop.header.stamp = to_stamp(cycle.now_ns());
    stop.header.frame_id = get_tf_info().robot_frame;
    override_velocity(nav_state, stop);
    return true;
  }
}

void
RecoveryManagerBase::command_velocity(
  [[maybe_unused]] NavState & nav_state, const geometry_msgs::msg::TwistStamped & cmd)
{
  if (!takeover_out_) {throw std::runtime_error("the recovery manager was not initialized");}
  takeover_out_->set(cmd);
}

void
RecoveryManagerBase::override_velocity(
  [[maybe_unused]] NavState & nav_state, const geometry_msgs::msg::TwistStamped & cmd)
{
  if (!override_out_) {throw std::runtime_error("the recovery manager was not initialized");}
  override_out_->set(cmd);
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

}  // namespace easynav
