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
#include <stdexcept>

#include "crom/nav_msgs/msg/odometry.hpp"

#include "easynav_common/TFInfo.hpp"
#include "easynav_core/LocalizerMethodBase.hpp"

namespace easynav
{

namespace
{

// Where set_pose() leaves the pose: the update running in this thread, if any.
thread_local std::optional<crom::nav_msgs::msg::Odometry> * given_pose = nullptr;

// Points given_pose at `pose` while it lives, whatever way the update ends.
class GivenPose
{
public:
  explicit GivenPose(std::optional<crom::nav_msgs::msg::Odometry> & pose) {given_pose = &pose;}
  ~GivenPose() {given_pose = nullptr;}
  GivenPose(const GivenPose &) = delete;
  GivenPose & operator=(const GivenPose &) = delete;
};

}  // namespace

using namespace std::chrono_literals;

void
LocalizerMethodBase::set_pose(const crom::nav_msgs::msg::Odometry & pose)
{
  if (given_pose == nullptr) {
    throw std::logic_error("set_pose() is only for update() and update_rt()");
  }
  *given_pose = pose;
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
LocalizerMethodBase::initialize(crom::Component & component, const std::string & plugin_name)
{
  // Connecting takes the component, which a cycle of it may hold: so not from an update.
  last_pose_in_.emplace(component.connect_in<crom::nav_msgs::msg::Odometry>("odometry/filtered"));
  MethodBase::initialize(component, plugin_name);
}

void
LocalizerMethodBase::check_last_known_pose()
{
  std::call_once(
    last_known_pose_once_, [&]() {
      try {
        // What was last published, by this node or before it was configured again.
        const crom::nav_msgs::msg::Odometry * known =
        last_pose_in_ ? last_pose_in_->get() : nullptr;
        if (known == nullptr) {
          return;
        }
        const auto odom = *known;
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

std::optional<crom::nav_msgs::msg::Odometry>
LocalizerMethodBase::internal_update_rt(crom::Cycle & cycle)
{
  check_last_known_pose();
  std::optional<crom::nav_msgs::msg::Odometry> pose;
  const GivenPose giving(pose);
  try {
    auto traced = cycle.span(update_rt_span());
    update_rt(cycle);
  } catch (const std::exception & e) {
    // A faulty plugin must not bring down EasyNav; what it gave in this update is dropped.
    pose.reset();
    static crom::Throttle rarely(1s);
    if (rarely()) {
      get_component().error(
        "Exception in update_rt() of localizer [%s]: %s", get_plugin_name().c_str(), e.what());
    }
  } catch (...) {
    pose.reset();
    static crom::Throttle rarely(1s);
    if (rarely()) {
      get_component().error(
        "Unknown exception in update_rt() of localizer [%s]", get_plugin_name().c_str());
    }
  }
  return pose;
}

std::optional<crom::nav_msgs::msg::Odometry>
LocalizerMethodBase::internal_update(crom::Cycle & cycle)
{
  check_last_known_pose();
  std::optional<crom::nav_msgs::msg::Odometry> pose;
  const GivenPose giving(pose);
  try {
    auto traced = cycle.span(update_span());
    update(cycle);
  } catch (const std::exception & e) {
    // A faulty plugin must not bring down EasyNav; what it gave in this update is dropped.
    pose.reset();
    static crom::Throttle rarely(1s);
    if (rarely()) {
      get_component().error(
        "Exception in update() of localizer [%s]: %s", get_plugin_name().c_str(), e.what());
    }
  } catch (...) {
    pose.reset();
    static crom::Throttle rarely(1s);
    if (rarely()) {
      get_component().error(
        "Unknown exception in update() of localizer [%s]", get_plugin_name().c_str());
    }
  }
  return pose;
}

}  // namespace easynav
