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


#include <stdexcept>
#include <string>

#include "nav_msgs/msg/odometry.hpp"

#include "easynav_sensors/types/OdometryPerception.hpp"

namespace easynav
{

void OdometryPerceptionHandler::on_initialize()
{
  // Create the perception data instance
  perception_data_ = std::make_shared<OdometryPerception>();

  const std::string topic = parameter("topic", "");
  const std::string msg_type = parameter("type", "");
  odom_ns_key_ = parameter("nav_state_key", get_sensor_name());

  if (msg_type != "nav_msgs/msg/Odometry") {
    throw std::runtime_error("Unsupported message type for OdometryPerceptionHandler: " + msg_type);
  }
  if (topic.empty()) {
    throw std::runtime_error("Sensor [" + get_sensor_name() + "] has no 'topic'");
  }

  // Read in the real-time cycle: nothing happens when a message arrives.
  odom_in_.emplace(get_component().connect<nav_msgs::msg::Odometry>(topic));
}

void OdometryPerceptionHandler::cycle_rt(
  [[maybe_unused]] crom::Cycle & cycle, NavState & nav_state)
{
  // What arrived since the last cycle, if anything: the latest one.
  if (odom_in_->updated()) {
    if (const auto * msg = odom_in_->get()) {
      perception_data_->stamp = to_ns(msg->header.stamp);
      perception_data_->frame_id = msg->header.frame_id;
      perception_data_->data = *msg;
      perception_data_->valid = true;
    }
  }
  perception_data_->new_data = false;

  // Store the data in the NavState
  // NOTE: We store the actual Odometry message, not the Perception object.
  //       This is so this handler can be a replacement of the localizer plugin.
  nav_state.set(odom_ns_key_, perception_data_->data);
}

std::int64_t get_latest_odometry_perceptions_stamp(const OdometryPerceptions & perceptions)
{
  std::int64_t latest_stamp = 0;
  bool inited = false;
  for (const auto & perception : perceptions) {
    if (!perception) {
      continue;
    }
    if (!inited || perception->stamp > latest_stamp) {
      latest_stamp = perception->stamp;
      inited = true;
    }
  }
  return latest_stamp;
}

}  // namespace easynav

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(easynav::OdometryPerceptionHandler, easynav::PerceptionHandler)
