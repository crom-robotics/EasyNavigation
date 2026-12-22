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
/// \brief A planner for the tests: it leaves a path it counts in the navigation state.

#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>

#include "crom/nav_msgs/msg/path.hpp"

#include "easynav_common/Time.hpp"
#include "easynav_core/PlannerMethodBase.hpp"

namespace easynav_planner_tests
{

/// Each update() leaves "path", by value or by pointer (".by_pointer"): ".poses" poses in
/// the frame "map" at the time of the cycle, pose i at x = (number of the update) + i, y = i.
///  - In the updates ".bad_from" to ".bad_until" (0: never / for ever) the field ".bad_field"
///    ("position.x" ... "orientation.w") of the pose ".bad_pose" is ".bad_value" ("nan",
///    "inf", "-inf").
///  - In the updates ".fail_from" to ".fail_until" it throws before leaving anything.
///  - From the update ".quiet_from" on it leaves nothing.
class PathPlanner : public easynav::PlannerMethodBase
{
public:
  using Path = crom::nav_msgs::msg::Path;

  void on_initialize() override
  {
    path_.header.frame_id = "map";
    path_.poses.resize(static_cast<std::size_t>(parameter("poses", 3)));
    by_pointer_ = parameter("by_pointer", false);
    bad_field_ = parameter("bad_field", "position.x");
    const std::string bad_value = parameter("bad_value", "nan");
    if (bad_value == "inf") {
      bad_value_ = std::numeric_limits<double>::infinity();
    } else if (bad_value == "-inf") {
      bad_value_ = -std::numeric_limits<double>::infinity();
    }
    bad_pose_ = static_cast<std::size_t>(parameter("bad_pose", 0));
    bad_from_ = parameter("bad_from", 0);
    bad_until_ = parameter("bad_until", 0);
    fail_from_ = parameter("fail_from", 0);
    fail_until_ = parameter("fail_until", 0);
    quiet_from_ = parameter("quiet_from", 0);
  }

protected:
  void update(easynav::NavState & nav_state) override
  {
    static const std::string key = "path";
    ++updates_;
    if (in(fail_from_, fail_until_)) {throw std::runtime_error("update fails");}
    if (quiet_from_ > 0 && updates_ >= quiet_from_) {return;}

    path_.header.stamp = easynav::to_stamp(cycle().now());
    for (std::size_t i = 0; i < path_.poses.size(); ++i) {
      auto & pose = path_.poses[i];
      pose.header = path_.header;
      pose.pose = crom::geometry_msgs::msg::Pose();
      pose.pose.position.x = static_cast<double>(updates_) + static_cast<double>(i);
      pose.pose.position.y = static_cast<double>(i);
      pose.pose.orientation.w = 1.0;
    }
    if (in(bad_from_, bad_until_) && bad_pose_ < path_.poses.size()) {
      field(path_.poses[bad_pose_].pose) = bad_value_;
    }

    if (by_pointer_) {
      // A new object each time: what the navigation state has is never changed.
      nav_state.set(key, std::make_shared<Path>(path_));
    } else {
      nav_state.set(key, path_);
    }
  }

private:
  // Whether this update is one of those from `from` to `until` (0: never / for ever).
  [[nodiscard]] bool in(std::int64_t from, std::int64_t until) const
  {
    return from > 0 && updates_ >= from && (until == 0 || updates_ <= until);
  }

  double & field(crom::geometry_msgs::msg::Pose & pose) const
  {
    if (bad_field_ == "position.x") {return pose.position.x;}
    if (bad_field_ == "position.y") {return pose.position.y;}
    if (bad_field_ == "position.z") {return pose.position.z;}
    if (bad_field_ == "orientation.x") {return pose.orientation.x;}
    if (bad_field_ == "orientation.y") {return pose.orientation.y;}
    if (bad_field_ == "orientation.z") {return pose.orientation.z;}
    if (bad_field_ == "orientation.w") {return pose.orientation.w;}
    throw std::runtime_error("no such field: " + bad_field_);
  }

  Path path_;
  bool by_pointer_ {false};
  std::string bad_field_;
  double bad_value_ {std::numeric_limits<double>::quiet_NaN()};
  std::size_t bad_pose_ {0};
  std::int64_t bad_from_ {0};
  std::int64_t bad_until_ {0};
  std::int64_t fail_from_ {0};
  std::int64_t fail_until_ {0};
  std::int64_t quiet_from_ {0};
  std::int64_t updates_ {0};
};

}  // namespace easynav_planner_tests

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(easynav_planner_tests::PathPlanner, easynav::PlannerMethodBase)
