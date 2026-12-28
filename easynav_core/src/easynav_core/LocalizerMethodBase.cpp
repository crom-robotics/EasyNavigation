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
#include <cmath>
#include <exception>

#include "easynav_common/Cycles.hpp"
#include "easynav_common/TFInfo.hpp"
#include "easynav_core/LocalizerMethodBase.hpp"

namespace easynav
{

using namespace std::chrono_literals;

std::size_t
LocalizerMethodBase::one_transform_bytes(const std::string & parent, const std::string & child)
{
  // Aligned as CDR does, from the end of its 4-byte header.
  const auto align = [](std::size_t at, std::size_t to) {return (at + to - 1) / to * to;};
  std::size_t at = 4 + 8;                              // transforms, stamp
  at = align(at + 4 + parent.size() + 1, 4);           // frame_id
  at = align(at + 4 + child.size() + 1, 8);            // child_frame_id
  return 4 + at + 7 * sizeof(double);                  // header, translation, rotation
}

crom::TfBroadcaster
LocalizerMethodBase::map_to_odom_broadcaster()
{
  const auto & tf_info = get_tf_info();
  return get_component().tf_broadcaster(
    crom::Options::with_capacity(one_transform_bytes(tf_info.map_frame, tf_info.odom_frame))
    .as_fixed());
}

bool
LocalizerMethodBase::is_valid_pose(const crom::nav_msgs::msg::Odometry & pose)
{
  const auto & p = pose.pose.pose.position;
  const auto & q = pose.pose.pose.orientation;
  return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z) &&
         std::isfinite(q.x) && std::isfinite(q.y) && std::isfinite(q.z) && std::isfinite(q.w) &&
         (q.x != 0.0 || q.y != 0.0 || q.z != 0.0 || q.w != 0.0) &&
         pose.header.frame_id == get_tf_info().map_frame;
}

void
LocalizerMethodBase::check_last_known_pose(const NavState & nav_state)
{
  std::call_once(
    last_known_pose_once_, [&]() {
      try {
        // What a localizer before this one left: the state outlives a reconfiguration.
        if (!nav_state.has("robot_pose")) {
          return;
        }
        const auto odom = nav_state.get_safe<crom::nav_msgs::msg::Odometry>("robot_pose");
        if (!is_valid_pose(odom)) {
          return;
        }
        crom::geometry_msgs::msg::PoseWithCovarianceStamped pose;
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
  // Asked for outside the try: a plugin that was not initialized is always an error.
  const crom::SpanName & span = update_rt_span();
  const CycleInProgress in_progress(cycle);
  count_rt_run(cycle.now(), nav_state);
  check_last_known_pose(nav_state);
  try {
    auto traced = cycle.span(span);
    update_rt(nav_state);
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
  // Asked for outside the try: a plugin that was not initialized is always an error.
  const crom::SpanName & span = update_span();
  const CycleInProgress in_progress(cycle);
  count_run(cycle.now(), nav_state);
  check_last_known_pose(nav_state);
  try {
    auto traced = cycle.span(span);
    update(nav_state);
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
