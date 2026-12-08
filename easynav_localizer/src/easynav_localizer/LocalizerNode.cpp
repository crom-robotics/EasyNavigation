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
#include <iomanip>
#include <optional>
#include <sstream>

#include "nav_msgs/msg/odometry.hpp"

#include "easynav_common/Time.hpp"
#include "easynav_common/Transforms.hpp"
#include "easynav_localizer/LocalizerNode.hpp"

namespace easynav
{

LocalizerNode::LocalizerNode(const NodeArguments & arguments)
: NodeBase("localizer_node", arguments),
  localizer_(component(), "easynav_core", "easynav::LocalizerMethodBase", "localizer_types"),
  pose_rt_out_(component().connect_out<nav_msgs::msg::Odometry>("/odometry/filtered")),
  pose_out_(component().connect_out<nav_msgs::msg::Odometry>("/odometry/filtered"))
{
  NavState::register_printer<nav_msgs::msg::Odometry>(
    [](const nav_msgs::msg::Odometry & odom) {
      const auto & p = odom.pose.pose.position;
      std::ostringstream ret;
      ret << std::fixed << std::setprecision(3);
      ret << "{" << to_seconds(to_ns(odom.header.stamp)) << " } Odometry with pose: (x: " <<
        p.x << ", y: " << p.y << ", z: " << p.z << ", yaw: " <<
        get_yaw(odom.pose.pose.orientation) << ")";
      return ret.str();
    });
}

LocalizerNode::~LocalizerNode()
{
  localizer_.release();
}

bool
LocalizerNode::on_configure()
{
  return localizer_.configure();
}

bool
LocalizerNode::on_cleanup()
{
  localizer_.release();
  return true;
}

void
LocalizerNode::cycle_rt(crom::Cycle & cycle, NavState & nav_state)
{
  // get() returns a copy, so the plugin stays alive for this call even if
  // it is released meanwhile.
  auto localizer_method = localizer_.get();
  if (localizer_method == nullptr) {return;}

  if (const auto pose = localizer_method->internal_update_rt(cycle, nav_state)) {
    give(*pose, true);
  }
}

void
LocalizerNode::cycle(crom::Cycle & cycle, NavState & nav_state)
{
  auto localizer_method = localizer_.get();
  if (localizer_method == nullptr) {return;}

  if (const auto pose = localizer_method->internal_update(cycle, nav_state)) {
    give(*pose, false);
  }
}

void
LocalizerNode::give(const nav_msgs::msg::Odometry & pose, bool realtime)
{
  auto & out = realtime ? pose_rt_out_ : pose_out_;
  if (!LocalizerMethodBase::is_valid_pose(pose)) {
    // A pose that is not one is not given as the robot's: the last one ages, and who needs
    // a fresh one knows.
    static crom::Throttle rarely(std::chrono::seconds(1));
    if (rarely()) {
      component().error(
        "The localizer gave a pose that is not valid (frame '%s'): not published",
        pose.header.frame_id.c_str());
    }
    return;
  }
  try {
    out.set(pose);
  } catch (const crom::Error & e) {
    static crom::Throttle rarely(std::chrono::seconds(1));
    if (rarely()) {component().error("Pose not published on /odometry/filtered: %s", e.what());}
  }
}

}  // namespace easynav
