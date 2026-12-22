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
/// \brief Declaration of the PlannerNode class, the node that plans the path to the goals.

#ifndef EASYNAV_PLANNER__PLANNERNODE_HPP_
#define EASYNAV_PLANNER__PLANNERNODE_HPP_

#include <optional>

#include "crom/diagnostic_msgs/msg/diagnostic_array.hpp"

#include "easynav_common/Diagnostics.hpp"
#include "easynav_common/NodeNavState.hpp"
#include "easynav_common/types/NavState.hpp"

#include "easynav_core/Transitions.hpp"
#include "easynav_core/PlannerMethodBase.hpp"
#include "easynav_core/PluginSwitcher.hpp"

namespace easynav
{

/**
 * @class PlannerNode
 * @brief The node of EasyNav that plans: the component "planner_node".
 *
 * It loads one planner plugin ("planner_types" names it, "<name>.plugin" is its class) and
 * runs it in every cycle of its stage, at the rate of the plugin ("<name>.freq"). After the
 * planner runs, the node checks what it left in the navigation state as "path": a path with
 * values that are not finite is replaced by an empty one (controllers stop) and reported as
 * "diagnostics.path", there and on the topic "diagnostics".
 */
class PlannerNode : public crom::Component
{
public:
  explicit PlannerNode(const NodeArguments & arguments = std::nullopt);

  PlannerNode(const PlannerNode &) = delete;
  PlannerNode & operator=(const PlannerNode &) = delete;

  /// @brief Its code for the transitions of EasyNav's life cycle, which it follows (the
  /// system node leads it): CROM runs it in order, and never during a step.
  bool on_transition(crom::Transition transition);
  ~PlannerNode();

  /// @brief How often it plans: the rate of its plugin, "<planner>.freq" (Hz). Known from
  /// the parameters before the plugin is loaded: it is the rate of its stage.
  [[nodiscard]] double get_frequency() const {return planner_.frequency("freq");}

  /// @brief Makes `state` the navigation state it works on: the one of the whole system.
  /// Before it is configured.
  void use_nav_state(const NavState & state) {nav_state_.use(state);}

  /// @brief Its views of the navigation state: one per cycle, written as "planner_node".
  [[nodiscard]] NodeNavState & nav_state() {return nav_state_;}

  /// @brief One cycle of planning: runs the planner and checks the path it left.
  void cycle(crom::Cycle & cycle);

protected:
  bool on_configure();
  bool on_cleanup();

private:
  // Empties a "path" that is not finite, and reports it ("diagnostics.path").
  void check_path(NavState & nav_state, crom::Time now);

  // What goes wrong, for whoever looks: "diagnostics".
  std::optional<Diagnostics> diagnostics_;

  // Nothing until the first path that is not finite.
  std::optional<bool> last_path_finite_;

  PluginSwitcher<PlannerMethodBase> planner_;

  // Outlives the plugin: the path is there after a configure again.
  NodeNavState nav_state_ {"planner_node"};
};

}  // namespace easynav

#endif  // EASYNAV_PLANNER__PLANNERNODE_HPP_
