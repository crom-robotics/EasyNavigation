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

#include <cmath>
#include <exception>

#include "nav_msgs/msg/odometry.hpp"

#include "easynav_common/TFInfo.hpp"
#include "easynav_core/LocalizerMethodBase.hpp"

namespace easynav
{

using namespace std::chrono_literals;

void
LocalizerMethodBase::check_last_known_pose(const NavState & nav_state)
{
  std::call_once(
    last_known_pose_once_, [&]() {
      if (!nav_state.has("robot_pose")) {
        return;
      }
      try {
        const auto odom = nav_state.get_safe<nav_msgs::msg::Odometry>("robot_pose");
        const auto & p = odom.pose.pose.position;
        const auto & q = odom.pose.pose.orientation;
        const bool valid = std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z) &&
        std::isfinite(q.x) && std::isfinite(q.y) && std::isfinite(q.z) && std::isfinite(q.w) &&
        (q.x != 0.0 || q.y != 0.0 || q.z != 0.0 || q.w != 0.0) &&
        odom.header.frame_id == get_tf_info().map_frame;
        if (!valid) {
          return;
        }
        geometry_msgs::msg::PoseWithCovarianceStamped pose;
        pose.header = odom.header;
        pose.pose = odom.pose;
        on_last_known_pose(pose);
      } catch (const std::exception & e) {
        get_component().warn(
          "Localizer [%s] could not reuse the last known pose: %s", get_plugin_name().c_str(),
          e.what());
      } catch (...) {
        get_component().warn(
          "Localizer [%s] could not reuse the last known pose", get_plugin_name().c_str());
      }
    });
}

void
LocalizerMethodBase::internal_update_rt(crom::Cycle & cycle, NavState & nav_state)
{
  check_last_known_pose(nav_state);
  try {
    update_rt(cycle, nav_state);
  } catch (const std::exception & e) {
    // A faulty plugin must not bring down EasyNav.
    static crom::Throttle rarely(1s);
    if (rarely()) {
      get_component().error(
        "Exception in update_rt() of localizer [%s]: %s", get_plugin_name().c_str(), e.what());
    }
  } catch (...) {
    static crom::Throttle rarely(1s);
    if (rarely()) {
      get_component().error(
        "Unknown exception in update_rt() of localizer [%s]", get_plugin_name().c_str());
    }
  }
}

void
LocalizerMethodBase::internal_update(crom::Cycle & cycle, NavState & nav_state)
{
  check_last_known_pose(nav_state);
  try {
    update(cycle, nav_state);
  } catch (const std::exception & e) {
    // A faulty plugin must not bring down EasyNav.
    static crom::Throttle rarely(1s);
    if (rarely()) {
      get_component().error(
        "Exception in update() of localizer [%s]: %s", get_plugin_name().c_str(), e.what());
    }
  } catch (...) {
    static crom::Throttle rarely(1s);
    if (rarely()) {
      get_component().error(
        "Unknown exception in update() of localizer [%s]", get_plugin_name().c_str());
    }
  }
}

}  // namespace easynav
