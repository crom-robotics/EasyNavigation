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
/// \brief A localizer for the tests: it leaves a pose it counts in the navigation state.

#include <stdexcept>
#include <string>

#include "crom/nav_msgs/msg/odometry.hpp"

#include "easynav_common/TFInfo.hpp"
#include "easynav_common/Time.hpp"
#include "easynav_common/Transforms.hpp"
#include "easynav_core/LocalizerMethodBase.hpp"

namespace easynav_localizer_tests
{

/// Each update_rt() moves the pose one metre in x, each update() one metre in y, from
/// (".x", ".y") or from the last pose the navigation state had.
class PoseLocalizer : public easynav::LocalizerMethodBase
{
public:
  void on_initialize() override
  {
    pose_.header.frame_id = parameter("frame", easynav::get_tf_info().map_frame);
    pose_.pose.pose.position.x = parameter("x", 0.0);
    pose_.pose.pose.position.y = parameter("y", 0.0);
    pose_.pose.pose.orientation = easynav::quaternion_from_yaw(parameter("yaw", 0.0));
    fail_rt_ = parameter("fail_rt", false);
    fail_ = parameter("fail", false);
    write_rt_ = parameter("write_rt", true);
    write_ = parameter("write", true);
  }

protected:
  void update_rt(easynav::NavState & nav_state) override
  {
    if (fail_rt_) {throw std::runtime_error("update_rt fails");}
    if (!write_rt_) {return;}
    pose_.pose.pose.position.x += 1.0;
    leave(nav_state);
  }

  void update(easynav::NavState & nav_state) override
  {
    if (fail_) {throw std::runtime_error("update fails");}
    if (!write_) {return;}
    pose_.pose.pose.position.y += 1.0;
    leave(nav_state);
  }

  void on_last_known_pose(
    const crom::geometry_msgs::msg::PoseWithCovarianceStamped & pose) override
  {
    pose_.pose = pose.pose;
  }

private:
  void leave(easynav::NavState & nav_state)
  {
    static const std::string key = "robot_pose";
    pose_.header.stamp = easynav::to_stamp(cycle().now());
    nav_state.set(key, pose_);
  }

  // The tests run the two updates one after the other: no lock.
  crom::nav_msgs::msg::Odometry pose_;
  bool fail_rt_ {false};
  bool fail_ {false};
  bool write_rt_ {true};
  bool write_ {true};
};

}  // namespace easynav_localizer_tests

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(easynav_localizer_tests::PoseLocalizer, easynav::LocalizerMethodBase)
