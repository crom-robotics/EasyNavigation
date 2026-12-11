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

#include <cstddef>
#include <optional>

#include "crom/diagnostic_msgs/msg/diagnostic_array.hpp"
#include "crom/nav_msgs/msg/path.hpp"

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
 * planner runs, the node checks what it left in "path": a path with values that are not
 * finite is discarded (controllers stop) and reported as "diagnostics.path".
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

  /// @brief One cycle of planning: runs the planner and checks its path.
  void cycle(crom::Cycle & cycle);

  /// @brief What cycle() does with the path its method gives: checks it (a path that is not
  /// finite is emptied, and reported) and publishes it on "plan".
  void give(crom::nav_msgs::msg::Path path);

protected:
  bool on_configure();
  bool on_cleanup();

private:
  // Largest path "plan" takes.
  static constexpr std::size_t kPlanCapacity = 4 * 1024 * 1024;

  // Empties a path that is not finite, and reports it ("diagnostics.path").
  void check_path(crom::nav_msgs::msg::Path & path);

  // Publishes on "plan"; a path that cannot be published is replaced by an empty one.
  void publish(const crom::nav_msgs::msg::Path & path);

  std::optional<crom::Out<crom::nav_msgs::msg::Path>> plan_;
  // What goes wrong, for whoever looks: "diagnostics".
  std::optional<crom::Out<crom::diagnostic_msgs::msg::DiagnosticArray>> diagnostics_;

  // Nothing until the first path that is not finite.
  std::optional<bool> last_path_finite_;

  PluginSwitcher<PlannerMethodBase> planner_;
};

}  // namespace easynav

#endif  // EASYNAV_PLANNER__PLANNERNODE_HPP_
