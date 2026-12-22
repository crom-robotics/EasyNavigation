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
/// \brief Declaration of the LocalizerNode class, the node that knows where the robot is.

#ifndef EASYNAV_LOCALIZER__LOCALIZERNODE_HPP_
#define EASYNAV_LOCALIZER__LOCALIZERNODE_HPP_

#include "easynav_common/NodeNavState.hpp"
#include "easynav_common/types/NavState.hpp"
#include "easynav_core/LocalizerMethodBase.hpp"
#include "easynav_core/Transitions.hpp"
#include "easynav_core/PluginSwitcher.hpp"

namespace easynav
{

/**
 * @class LocalizerNode
 * @brief The node of EasyNav that localizes the robot: the component "localizer_node".
 *
 * It loads one localizer plugin ("localizer_types" names it, "<name>.plugin" is its class)
 * and runs its two updates, each in a stage of its own: the real-time one in the cycles "rt"
 * of the component, at "<name>.rt_freq", and the other in its main cycles, at "<name>.freq".
 * The plugin leaves the pose of the robot in the navigation state, as "robot_pose".
 */
class LocalizerNode : public crom::Component
{
public:
  explicit LocalizerNode(const NodeArguments & arguments = std::nullopt);

  LocalizerNode(const LocalizerNode &) = delete;
  LocalizerNode & operator=(const LocalizerNode &) = delete;

  /// @brief Its code for the transitions of EasyNav's life cycle, which it follows (the
  /// system node leads it): CROM runs it in order, and never during a step.
  bool on_transition(crom::Transition transition);
  ~LocalizerNode();

  /// @brief How often its real-time update runs: "<localizer>.rt_freq" (Hz). Known from the
  /// parameters before the plugin is loaded: it is the rate of its real-time stage.
  [[nodiscard]] double get_rt_frequency() const {return localizer_.frequency("rt_freq");}

  /// @brief The most often its real-time update runs when new sensor data makes it run
  /// besides its rate: "<plugin>.rt_max_freq" (Hz); 0: as often as the real-time loop.
  [[nodiscard]] double get_rt_max_frequency() const {return localizer_.most("rt_max_freq");}

  /// @brief How often its other update runs: "<localizer>.freq" (Hz).
  [[nodiscard]] double get_frequency() const {return localizer_.frequency("freq");}

  /// @brief Makes `state` the navigation state it works on: the one of the whole system.
  /// Before it is configured.
  void use_nav_state(const NavState & state) {nav_state_.use(state);}

  /// @brief Its views of the navigation state: one per cycle, written as "localizer_node".
  [[nodiscard]] NodeNavState & nav_state() {return nav_state_;}

  /// @brief One real-time cycle of localization.
  void cycle_rt(crom::Cycle & cycle);

  /// @brief One cycle of the localization that is not real-time.
  void cycle(crom::Cycle & cycle);

protected:
  bool on_configure();
  bool on_cleanup();

private:
  PluginSwitcher<LocalizerMethodBase> localizer_;

  // Outlives the plugins: the last "robot_pose" is there after a configure again.
  NodeNavState nav_state_ {"localizer_node"};
};

}  // namespace easynav

#endif  // EASYNAV_LOCALIZER__LOCALIZERNODE_HPP_
