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
: NodeBase("maps_manager_node", arguments),
  maps_managers_(component(), "easynav_core", "easynav::MapsManagerBase", "map_types", 0)
{
}

MapsManagerNode::~MapsManagerNode()
{
  maps_managers_.release();
}

bool
MapsManagerNode::on_configure()
{
  return maps_managers_.configure();
}

bool
MapsManagerNode::on_cleanup()
{
  maps_managers_.release();
  return true;
}

void
MapsManagerNode::cycle(crom::Cycle & cycle, NavState & nav_state)
{
  // get_all() returns a copy, so the plugins stay alive for the whole cycle.
  for (auto & map_manager : maps_managers_.get_all()) {
    map_manager->internal_update(cycle, nav_state);
  }
}

}  // namespace easynav
