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

#include <exception>
#include <utility>

#include "easynav_core/PlannerMethodBase.hpp"

namespace easynav
{

using namespace std::chrono_literals;

void
PlannerMethodBase::internal_update(crom::Cycle & cycle)
{
  // A path is only for the update that gave it.
  path_.reset();
  try {
    auto traced = cycle.span(update_span());
    update(cycle);
  } catch (const std::exception & e) {
    // A faulty plugin must not bring down EasyNav; what it gave in this update is dropped.
    path_.reset();
    static crom::Throttle rarely(1s);
    if (rarely()) {
      get_component().error(
        "Exception in update() of planner [%s]: %s", get_plugin_name().c_str(), e.what());
    }
  } catch (...) {
    path_.reset();
    static crom::Throttle rarely(1s);
    if (rarely()) {
      get_component().error(
        "Unknown exception in update() of planner [%s]", get_plugin_name().c_str());
    }
  }
}

std::optional<crom::nav_msgs::msg::Path>
PlannerMethodBase::take_path()
{
  auto path = std::move(path_);
  path_.reset();
  return path;
}

}  // namespace easynav
