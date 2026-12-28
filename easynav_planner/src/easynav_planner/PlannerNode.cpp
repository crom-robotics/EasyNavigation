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
#include <cmath>
#include <iterator>
#include <string>

#include "crom/diagnostic_msgs/msg/diagnostic_status.hpp"
#include "crom/nav_msgs/msg/path.hpp"

#include "easynav_common/types/NavState.hpp"
#include "easynav_planner/PlannerNode.hpp"

namespace easynav
{

PlannerNode::PlannerNode(const NodeArguments & arguments)
: crom::Component(make_component("planner_node", arguments)),
  planner_(*this, "easynav_core", "easynav::PlannerMethodBase", "planner_types")
{
}

PlannerNode::~PlannerNode()
{
  planner_.release();
}

bool
PlannerNode::on_transition(crom::Transition transition)
{
  switch (transition) {
    case crom::Transition::Configure:
      return configure_or_undo([this] {return on_configure();}, [this] {on_cleanup();});
    case crom::Transition::Activate:
      planner_.reset_rate_monitors();  // The time inactive is not slowness.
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

namespace
{
const std::string kPathKey = "path";  // NOLINT(runtime/string)
const std::string kDiagnosticKey = "diagnostics.path";  // NOLINT(runtime/string)
}  // namespace

bool
PlannerNode::on_configure()
{
  // Its keys, made before anything runs: the path (of any planner) and what it says of it.
  NavState & nav_state = nav_state_.main();
  nav_state.declare<crom::nav_msgs::msg::Path>(kPathKey);
  nav_state.declare<crom::diagnostic_msgs::msg::DiagnosticStatus>(kDiagnosticKey);
  nav_state.add_to_group("diagnostics", kDiagnosticKey);
  if (!planner_.configure(nav_state)) {return false;}
  diagnostics_.emplace(*this);
  return true;
}

bool
PlannerNode::on_cleanup()
{
  // The path stays in the navigation state: who reads it keeps the last one.
  diagnostics_.reset();
  planner_.release();
  return true;
}

void
PlannerNode::cycle(crom::Cycle & cycle)
{
  NavState & nav_state = nav_state_.begin();
  auto planner_method = planner_.get();
  if (planner_method == nullptr) {return;}

  planner_method->internal_update(cycle, nav_state);
  check_path(nav_state, cycle.now());
  if (diagnostics_) {
    // Again every second, for who arrives later.
    diagnostics_->publish(cycle.now());
  }
}

void
PlannerNode::check_path(NavState & nav_state, crom::Time now)
{
  using crom::diagnostic_msgs::msg::DiagnosticStatus;
  using crom::nav_msgs::msg::Path;
  if (!nav_state.has(kPathKey)) {return;}

  const Path & path = nav_state.get<Path>(kPathKey);
  const bool finite = std::all_of(
    path.poses.begin(), path.poses.end(), [](const crom::geometry_msgs::msg::PoseStamped & p) {
      const auto & q = p.pose;
      const double values[] = {q.position.x, q.position.y, q.position.z, q.orientation.x,
        q.orientation.y, q.orientation.z, q.orientation.w};
      const auto is_finite = [](double v) {return std::isfinite(v);};
      return std::all_of(std::begin(values), std::end(values), is_finite);
    });
  if (!finite) {
    // Nothing to follow: controllers stop. A new value: the one set is never changed.
    Path empty;
    empty.header = path.header;
    nav_state.set(kPathKey, empty);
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
    error(status.message);
  }
  nav_state.set(kDiagnosticKey, status);
  if (diagnostics_) {
    diagnostics_->report(status);
    diagnostics_->publish(now);
  }
}

}  // namespace easynav
