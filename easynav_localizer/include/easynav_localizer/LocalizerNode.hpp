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

#include <optional>

#include "easynav_common/types/NavState.hpp"
#include "easynav_core/LocalizerMethodBase.hpp"
#include "easynav_core/NodeBase.hpp"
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
 */
class LocalizerNode : public NodeBase
{
public:
  explicit LocalizerNode(const NodeArguments & arguments = std::nullopt);
  ~LocalizerNode() override;

  /// @brief How often its real-time update runs: "<localizer>.rt_freq" (Hz). Known from the
  /// parameters before the plugin is loaded: it is the rate of its real-time stage.
  [[nodiscard]] double get_rt_frequency() const {return localizer_.frequency("rt_freq");}

  /// @brief How often its other update runs: "<localizer>.freq" (Hz).
  [[nodiscard]] double get_frequency() const {return localizer_.frequency("freq");}

  /// @brief One real-time cycle of localization.
  void cycle_rt(crom::Cycle & cycle, NavState & nav_state);

  /// @brief One cycle of the localization that is not real-time.
  void cycle(crom::Cycle & cycle, NavState & nav_state);

protected:
  bool on_configure() override;
  bool on_cleanup() override;

private:
  PluginSwitcher<LocalizerMethodBase> localizer_;
};

}  // namespace easynav

#endif  // EASYNAV_LOCALIZER__LOCALIZERNODE_HPP_
