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
/// \brief Implementation of the FaultyController class.

#include <chrono>
#include <cmath>
#include <map>
#include <stdexcept>
#include <string>
#include <thread>

#include "easynav_common/TFInfo.hpp"
#include "easynav_common/Time.hpp"
#include "easynav_controller/fault_injection/FaultyController.hpp"

namespace easynav
{

namespace
{
const std::string kCmdVel = "cmd_vel";  // NOLINT(runtime/string)
}  // namespace

void
FaultyController::on_initialize()
{
  const auto & name = get_plugin_name();

  fault_ = parameter("fault", fault_);
  fault_after_ = parameter("fault_after", fault_after_);
  linear_vel_ = parameter("linear_vel", linear_vel_);
  angular_vel_ = parameter("angular_vel", angular_vel_);
  hang_time_ = parameter("hang_time", hang_time_);

  static const std::map<std::string, Fault> faults {
    {"none", Fault::None}, {"throw", Fault::Throw}, {"hang", Fault::Hang},
    {"stop_proposing", Fault::StopProposing}, {"freeze", Fault::Freeze},
    {"max_velocity", Fault::MaxVelocity}, {"nan", Fault::NaN}};
  const auto found = faults.find(fault_);
  if (found == faults.end()) {
    throw std::invalid_argument("[" + name + "] unknown fault: " + fault_);
  }
  kind_ = found->second;
  updates_ = 0;
  cmd_vel_ = crom::geometry_msgs::msg::TwistStamped();
}

void
FaultyController::update_rt(NavState & nav_state)
{
  if (updates_++ < fault_after_ || kind_ == Fault::None) {
    command(nav_state, linear_vel_, angular_vel_);
    return;
  }
  switch (kind_) {
    case Fault::Throw:
      throw std::runtime_error("injected fault");
    case Fault::Hang:
      std::this_thread::sleep_for(std::chrono::duration<double>(hang_time_));
      command(nav_state, linear_vel_, angular_vel_);
      break;
    case Fault::Freeze:
      nav_state.set(kCmdVel, cmd_vel_);  // Same command, same stamp.
      break;
    case Fault::MaxVelocity:
      command(nav_state, 1e3, 1e3);
      break;
    case Fault::NaN:
      command(nav_state, std::nan(""), std::nan(""));
      break;
    case Fault::StopProposing:  // Nothing written.
    case Fault::None:
      break;
  }
}

void
FaultyController::command(NavState & nav_state, double linear, double angular)
{
  cmd_vel_.header.stamp = to_stamp(cycle().now());
  cmd_vel_.header.frame_id = get_tf_info().robot_frame;
  cmd_vel_.twist.linear.x = linear;
  cmd_vel_.twist.angular.z = angular;
  nav_state.set(kCmdVel, cmd_vel_);
}

}  // namespace easynav

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(easynav::FaultyController, easynav::ControllerMethodBase)
