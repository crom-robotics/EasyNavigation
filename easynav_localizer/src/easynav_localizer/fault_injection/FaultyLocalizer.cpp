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
/// \brief Implementation of the FaultyLocalizer class.

#include <chrono>
#include <cmath>
#include <map>
#include <stdexcept>
#include <string>
#include <thread>

#include "easynav_common/TFInfo.hpp"
#include "easynav_common/Time.hpp"
#include "easynav_localizer/fault_injection/FaultyLocalizer.hpp"

namespace easynav
{

namespace
{
const std::string kRobotPose = "robot_pose";  // NOLINT(runtime/string)
}  // namespace

void
FaultyLocalizer::on_initialize()
{
  const auto & name = get_plugin_name();

  fault_ = parameter("fault", fault_);
  fault_after_ = parameter("fault_after", fault_after_);
  x_ = parameter("x", x_);
  y_ = parameter("y", y_);
  yaw_ = parameter("yaw", yaw_);
  hang_time_ = parameter("hang_time", hang_time_);
  jump_distance_ = parameter("jump_distance", jump_distance_);

  static const std::map<std::string, Fault> faults {
    {"none", Fault::None}, {"throw", Fault::Throw}, {"hang", Fault::Hang},
    {"freeze", Fault::Freeze}, {"stop_publishing", Fault::StopPublishing},
    {"nan", Fault::NaN}, {"jump", Fault::Jump}};
  const auto found = faults.find(fault_);
  if (found == faults.end()) {
    throw std::invalid_argument("[" + name + "] unknown fault: " + fault_);
  }
  kind_ = found->second;
  updates_ = 0;
  pose_ = crom::nav_msgs::msg::Odometry();
}

void
FaultyLocalizer::update_rt(NavState & nav_state)
{
  if (updates_++ < fault_after_ || kind_ == Fault::None) {
    publish(nav_state, x_, y_, yaw_);
    return;
  }
  switch (kind_) {
    case Fault::Throw:
      throw std::runtime_error("injected fault");
    case Fault::Hang:
      std::this_thread::sleep_for(std::chrono::duration<double>(hang_time_));
      publish(nav_state, x_, y_, yaw_);
      break;
    case Fault::Freeze:
      nav_state.set(kRobotPose, pose_);  // Same pose, same stamp.
      break;
    case Fault::NaN:
      publish(nav_state, std::nan(""), std::nan(""), std::nan(""));
      break;
    case Fault::Jump:
      publish(nav_state, x_ + jump_distance_, y_, yaw_);
      break;
    case Fault::StopPublishing:  // Nothing written.
    case Fault::None:
      break;
  }
}

void
FaultyLocalizer::publish(NavState & nav_state, double x, double y, double yaw)
{
  const auto & tf_info = get_tf_info();
  pose_.header.stamp = to_stamp(cycle().now());
  pose_.header.frame_id = tf_info.map_frame;
  pose_.child_frame_id = tf_info.robot_footprint_frame;
  pose_.pose.pose.position.x = x;
  pose_.pose.pose.position.y = y;
  pose_.pose.pose.orientation.z = std::sin(yaw / 2.0);
  pose_.pose.pose.orientation.w = std::cos(yaw / 2.0);
  nav_state.set(kRobotPose, pose_);
}

}  // namespace easynav

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(easynav::FaultyLocalizer, easynav::LocalizerMethodBase)
