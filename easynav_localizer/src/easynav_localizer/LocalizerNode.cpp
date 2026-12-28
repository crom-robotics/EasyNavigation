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

#include <iomanip>
#include <sstream>

#include "crom/nav_msgs/msg/odometry.hpp"

#include "easynav_common/Time.hpp"
#include "easynav_common/Transforms.hpp"
#include "easynav_localizer/LocalizerNode.hpp"

namespace easynav
{
LocalizerNode::LocalizerNode(const NodeArguments & arguments)
: crom::Component(make_component("localizer_node", arguments)),
  localizer_(*this, "easynav_core", "easynav::LocalizerMethodBase", "localizer_types")
{
  // How the pose of the robot ("robot_pose") is shown in the navigation state.
  NavState::register_printer<crom::nav_msgs::msg::Odometry>(
    [](const crom::nav_msgs::msg::Odometry & odom) {
      const auto & position = odom.pose.pose.position;
      std::ostringstream ret;
      ret << std::fixed << std::setprecision(3);
      ret << "{" << to_time(odom.header.stamp).seconds() << " } Odometry with pose: (x: " <<
        position.x << ", y: " << position.y << ", z: " << position.z << ", yaw: " <<
        get_yaw(odom.pose.pose.orientation) << ")";
      return ret.str();
    });
}

LocalizerNode::~LocalizerNode()
{
  localizer_.release();
}

bool
LocalizerNode::on_transition(crom::Transition transition)
{
  switch (transition) {
    case crom::Transition::Configure:
      return configure_or_undo([this] {return on_configure();}, [this] {on_cleanup();});
    case crom::Transition::Activate:
      localizer_.reset_rate_monitors();  // The time inactive is not slowness.
      return true;
    case crom::Transition::Deactivate: return true;
    case crom::Transition::Cleanup: return on_cleanup();
    // The error processing of ROS 2 (a fault): what was configured goes, as a cleanup.
    case crom::Transition::Error: return on_cleanup();
    case crom::Transition::Shutdown:
      on_cleanup();
      return true;
  }
  return false;
}

bool
LocalizerNode::on_configure()
{
  // The pose of the robot, of any localizer: made before anything runs.
  nav_state_.main().declare<crom::nav_msgs::msg::Odometry>("robot_pose");
  return localizer_.configure(nav_state_.main());
}

bool
LocalizerNode::on_cleanup()
{
  // The pose stays in the navigation state: the next localizer starts from it.
  localizer_.release();
  return true;
}

void
LocalizerNode::cycle_rt(crom::Cycle & cycle)
{
  NavState & nav_state = nav_state_.begin_rt();
  // get() returns a copy, so the plugin stays alive for this call even if
  // it is released meanwhile.
  auto localizer_method = localizer_.get();
  if (localizer_method == nullptr) {return;}

  localizer_method->internal_update_rt(cycle, nav_state);
}

void
LocalizerNode::cycle(crom::Cycle & cycle)
{
  NavState & nav_state = nav_state_.begin();
  auto localizer_method = localizer_.get();
  if (localizer_method == nullptr) {return;}

  localizer_method->internal_update(cycle, nav_state);
}
}  // namespace easynav
