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

#include "crom/nav_msgs/msg/odometry.hpp"

#include "easynav_common/Time.hpp"
#include "easynav_common/Transforms.hpp"
#include "easynav_localizer/LocalizerNode.hpp"

namespace easynav
{
LocalizerNode::LocalizerNode(const NodeArguments & arguments)
: crom::Component(make_component("localizer_node", arguments)),
  localizer_(*this, "easynav_core", "easynav::LocalizerMethodBase", "localizer_types"),
  pose_rt_out_(connect_out<crom::nav_msgs::msg::Odometry>("odometry/filtered")),
  pose_out_(connect_out<crom::nav_msgs::msg::Odometry>("odometry/filtered"))
{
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
    case crom::Transition::Activate: return true;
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
  return localizer_.configure();
}

bool
LocalizerNode::on_cleanup()
{
  localizer_.release();
  last_rt_stamp_.reset();
  last_stamp_.reset();
  return true;
}

void
LocalizerNode::cycle_rt(crom::Cycle & cycle)
{
  // The time started again (a simulator, a recording): the last stamp is of another time.
  if (cycle.time_reset()) {last_rt_stamp_.reset();}
  // get() returns a copy, so the plugin stays alive for this call even if
  // it is released meanwhile.
  auto localizer_method = localizer_.get();
  if (localizer_method == nullptr) {return;}

  if (const auto pose = localizer_method->internal_update_rt(cycle)) {
    give(*pose, true);
  }
}

void
LocalizerNode::cycle(crom::Cycle & cycle)
{
  if (cycle.time_reset()) {last_stamp_.reset();}
  auto localizer_method = localizer_.get();
  if (localizer_method == nullptr) {return;}

  if (const auto pose = localizer_method->internal_update(cycle)) {
    give(*pose, false);
  }
}

void
LocalizerNode::give(const crom::nav_msgs::msg::Odometry & pose, bool realtime)
{
  auto & out = realtime ? pose_rt_out_ : pose_out_;
  if (!LocalizerMethodBase::is_valid_pose(pose)) {
    // A pose that is not one is not given as the robot's: the last one ages, and who needs
    // a fresh one knows.
    static crom::Throttle rarely(std::chrono::seconds(1));
    if (rarely()) {
      error(
        "The localizer gave a pose that is not valid (frame '%s'): not published",
        pose.header.frame_id.c_str());
    }
    return;
  }
  // Only what is new: a pose with the stamp already published says nothing more, and
  // publishing it again would make stale data look fresh.
  auto & last = realtime ? last_rt_stamp_ : last_stamp_;
  const crom::Time stamp = to_time(pose.header.stamp);
  if (last && stamp <= *last) {
    return;
  }
  try {
    out.set(pose);
    last = stamp;
  } catch (const crom::Error & e) {
    static crom::Throttle rarely(std::chrono::seconds(1));
    if (rarely()) {error("Pose not published on /odometry/filtered: %s", e.what());}
  }
}
}  // namespace easynav
