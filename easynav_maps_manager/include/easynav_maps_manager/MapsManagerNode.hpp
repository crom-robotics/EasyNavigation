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

/// \file
/// \brief Declaration of the MapsManagerNode class, the node that keeps the maps.

#ifndef EASYNAV_MAPS_MANAGER__MAPSMANAGERNODE_HPP_
#define EASYNAV_MAPS_MANAGER__MAPSMANAGERNODE_HPP_

#include "easynav_common/NodeNavState.hpp"
#include "easynav_common/types/NavState.hpp"
#include "easynav_core/MapsManagerBase.hpp"
#include "easynav_core/Transitions.hpp"
#include "easynav_core/PluginSwitcher.hpp"

namespace easynav
{

/**
 * @class MapsManagerNode
 * @brief The node of EasyNav that keeps the maps: the component "maps_manager_node".
 *
 * It loads the maps manager plugins "map_types" names ("<name>.plugin" is the class of each)
 * and runs every one of them, in that order, in each cycle of its stage. The rate of the
 * stage is the highest "<name>.freq" of them. The plugins leave their maps in the navigation
 * state: "map", and others of their own.
 */
class MapsManagerNode : public crom::Component
{
public:
  explicit MapsManagerNode(const NodeArguments & arguments = std::nullopt);

  MapsManagerNode(const MapsManagerNode &) = delete;
  MapsManagerNode & operator=(const MapsManagerNode &) = delete;

  /// @brief Its code for the transitions of EasyNav's life cycle, which it follows (the
  /// system node leads it): CROM runs it in order, and never during a step.
  bool on_transition(crom::Transition transition);
  ~MapsManagerNode();

  /// @brief How often the maps are updated: the highest rate of its plugins, "<name>.freq"
  /// (Hz). Known from the parameters before the plugins are loaded: the rate of its stage.
  [[nodiscard]] double get_frequency() const {return maps_managers_.frequency("freq");}

  /// @brief Makes `state` the navigation state it works on: the one of the whole system.
  /// Before it is configured.
  void use_nav_state(const NavState & state) {nav_state_.use(state);}

  /// @brief Its views of the navigation state: one per cycle, written as "maps_manager_node".
  [[nodiscard]] NodeNavState & nav_state() {return nav_state_;}

  /// @brief One cycle: every maps manager updates its maps.
  void cycle(crom::Cycle & cycle);

protected:
  bool on_configure();
  bool on_cleanup();

private:
  PluginSwitcher<MapsManagerBase> maps_managers_;

  // Outlives the plugins: the maps are there after a configure again.
  NodeNavState nav_state_ {"maps_manager_node"};
};

}  // namespace easynav

#endif  // EASYNAV_MAPS_MANAGER__MAPSMANAGERNODE_HPP_
