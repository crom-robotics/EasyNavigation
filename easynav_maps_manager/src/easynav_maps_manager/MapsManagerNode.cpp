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

#include "easynav_maps_manager/MapsManagerNode.hpp"

namespace easynav
{

MapsManagerNode::MapsManagerNode(const NodeArguments & arguments)
: crom::Component(make_component("maps_manager_node", arguments)),
  maps_managers_(*this, "easynav_core", "easynav::MapsManagerBase", "map_types", 0)
{
}

MapsManagerNode::~MapsManagerNode()
{
  maps_managers_.release();
}

bool
MapsManagerNode::on_transition(crom::Transition transition)
{
  switch (transition) {
    case crom::Transition::Configure:
      return configure_or_undo([this] {return on_configure();}, [this] {on_cleanup();});
    case crom::Transition::Activate:
      maps_managers_.reset_rate_monitors();  // The time inactive is not slowness.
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
MapsManagerNode::on_configure()
{
  return maps_managers_.configure(nav_state_.main());
}

bool
MapsManagerNode::on_cleanup()
{
  // The maps stay in the navigation state: who reads them keeps the last ones.
  maps_managers_.release();
  return true;
}

void
MapsManagerNode::cycle(crom::Cycle & cycle)
{
  NavState & nav_state = nav_state_.begin();
  // get_all() returns a copy, so the plugins stay alive for the whole cycle.
  for (auto & map_manager : maps_managers_.get_all()) {
    map_manager->internal_update(cycle, nav_state);
  }
}

}  // namespace easynav
