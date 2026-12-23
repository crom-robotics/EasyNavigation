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
#include <exception>

#include "easynav_common/Cycles.hpp"
#include "easynav_core/MapsManagerBase.hpp"

namespace easynav
{

using namespace std::chrono_literals;

void
MapsManagerBase::internal_update(crom::Cycle & cycle, NavState & nav_state)
{
  const CycleInProgress in_progress(cycle);
  // Asked for outside the try: a plugin that was not initialized is always an error.
  const crom::SpanName & span = update_span();
  count_run(cycle.now(), nav_state);
  try {
    auto traced = cycle.span(span);
    update(nav_state);
  } catch (const std::exception & e) {
    // A faulty plugin must not bring down EasyNav.
    static crom::Throttle rarely(1s);
    if (rarely()) {
      get_component().error(
        "Exception in update() of maps manager [%s]: %s", get_plugin_name().c_str(), e.what());
    }
  } catch (...) {
    static crom::Throttle rarely(1s);
    if (rarely()) {
      get_component().error(
        "Unknown exception in update() of maps manager [%s]", get_plugin_name().c_str());
    }
  }
}

}  // namespace easynav
