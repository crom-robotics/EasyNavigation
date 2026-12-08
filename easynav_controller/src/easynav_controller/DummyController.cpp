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
/// \brief Implementation of the DummyController class.

#include <chrono>

#include "geometry_msgs/msg/twist_stamped.hpp"

#include "easynav_common/TFInfo.hpp"
#include "easynav_common/Time.hpp"
#include "easynav_controller/DummyController.hpp"

namespace easynav
{

void DummyController::on_initialize()
{
  cycle_time_rt_ = parameter("cycle_time_rt", 0.0);
}

void DummyController::update_rt(crom::Cycle & cycle, [[maybe_unused]] NavState & nav_state)
{
  namespace chr = std::chrono;
  auto start = chr::steady_clock::now();

  // Compute the current command: none. It commands nothing, so it writes no "cmd_vel".
  cmd_vel_.header.stamp = to_stamp(cycle.now_ns());
  cmd_vel_.header.frame_id = get_tf_info().robot_footprint_frame;
  cmd_vel_.twist = geometry_msgs::msg::Twist();

  // Busy wait to simulate processing time
  while (chr::duration<double>(chr::steady_clock::now() - start).count() < cycle_time_rt_) {}
}

}  // namespace easynav

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(easynav::DummyController, easynav::ControllerMethodBase)
