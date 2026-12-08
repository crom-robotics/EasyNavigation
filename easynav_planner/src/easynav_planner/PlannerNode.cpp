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

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iterator>
#include <utility>

#include "diagnostic_msgs/msg/diagnostic_status.hpp"
#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "nav_msgs/msg/path.hpp"

#include "easynav_common/Time.hpp"
#include "easynav_planner/PlannerNode.hpp"

namespace easynav
{

PlannerNode::PlannerNode(const NodeArguments & arguments)
: NodeBase("planner_node", arguments),
  planner_(component(), "easynav_core", "easynav::PlannerMethodBase", "planner_types")
{
}

PlannerNode::~PlannerNode()
{
  planner_.release();
}

bool
PlannerNode::on_configure()
{
  if (!planner_.configure()) {return false;}
  diagnostics_.emplace(
    component().connect_out<diagnostic_msgs::msg::DiagnosticArray>("/diagnostics"));
  plan_.emplace(
    component().connect_out<nav_msgs::msg::Path>("/plan",
      crom::Options::with_capacity(kPlanCapacity)));
  return true;
}

bool
PlannerNode::on_cleanup()
{
  plan_.reset();
  diagnostics_.reset();
  planner_.release();
  return true;
}

void
PlannerNode::cycle(crom::Cycle & cycle, NavState & nav_state)
{
  auto planner_method = planner_.get();
  if (planner_method == nullptr) {return;}

  planner_method->internal_update(cycle, nav_state);
  if (auto path = planner_method->take_path()) {
    give(std::move(*path), nav_state);
  }
}

void
PlannerNode::give(nav_msgs::msg::Path path, NavState & nav_state)
{
  check_path(path, nav_state);
  publish(path);
}

void
PlannerNode::publish(const nav_msgs::msg::Path & path)
{
  if (!plan_) {return;}
  try {
    plan_->set(path);
  } catch (const crom::Error & e) {
    // The previous path must not stay as if it were current: nothing to follow.
    static crom::Throttle rarely(std::chrono::seconds(1));
    if (rarely()) {
      component().error(
        "Path of %zu poses not published on /plan (%s): controllers stop", path.poses.size(),
          e.what());
    }
    nav_msgs::msg::Path empty;
    empty.header = path.header;
    plan_->set(empty);
  }
}

void
PlannerNode::check_path(nav_msgs::msg::Path & path, NavState & nav_state)
{
  using diagnostic_msgs::msg::DiagnosticStatus;
  const bool finite = std::all_of(
    path.poses.begin(), path.poses.end(), [](const geometry_msgs::msg::PoseStamped & p) {
      const auto & q = p.pose;
      const double values[] = {q.position.x, q.position.y, q.position.z, q.orientation.x,
        q.orientation.y, q.orientation.z, q.orientation.w};
      const auto is_finite = [](double v) {return std::isfinite(v);};
      return std::all_of(std::begin(values), std::end(values), is_finite);
    });
  if (!finite) {
    path.poses.clear();  // Nothing to follow: controllers stop.
  }

  // Nothing to report until something goes wrong; then, only changes.
  if (last_path_finite_ ? *last_path_finite_ == finite : finite) {return;}
  last_path_finite_ = finite;

  DiagnosticStatus status;
  status.name = "path";
  status.hardware_id = "planner";
  if (finite) {
    status.level = DiagnosticStatus::OK;
    status.message = "Path finite";
  } else {
    status.level = DiagnosticStatus::ERROR;
    status.message = "The planner produced a non-finite path: discarded";
    component().error(status.message);
  }
  (void)nav_state;
  if (diagnostics_) {
    diagnostic_msgs::msg::DiagnosticArray array;
    array.header.stamp = to_stamp(component().now_ns());
    array.status.push_back(status);
    diagnostics_->set(array);
  }
}

}  // namespace easynav
