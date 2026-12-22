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

#include <cstdint>
#include <optional>

#include "crom/nav_msgs/msg/odometry.hpp"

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

  /// @brief One real-time cycle of localization.
  void cycle_rt(crom::Cycle & cycle);

  /// @brief One cycle of the localization that is not real-time.
  void cycle(crom::Cycle & cycle);

  /// @brief What cycle_rt() (`realtime`) and cycle() do with the pose their method gives:
  /// a valid one (LocalizerMethodBase::is_valid_pose) is published on "odometry/filtered",
  /// once for each new stamp; one that is not is reported, and not published. Publishing only
  /// what is new makes the age CROM measures of "odometry/filtered" the age of its data: if
  /// the odometry stops, the pose ages and the controller's freshness contract holds it.
  void give(const crom::nav_msgs::msg::Odometry & pose, bool realtime);

protected:
  bool on_configure();
  bool on_cleanup();

private:
  PluginSwitcher<LocalizerMethodBase> localizer_;

  // The pose of the robot, one writer for each cycle (an output is for one thread). Made with
  // the node, so the last pose outlives a configure again: the method takes it up then.
  crom::Out<crom::nav_msgs::msg::Odometry> pose_rt_out_;
  crom::Out<crom::nav_msgs::msg::Odometry> pose_out_;

  // The stamp each of them published last: a pose is published once per new stamp.
  std::optional<crom::Time> last_rt_stamp_;
  std::optional<crom::Time> last_stamp_;
};

}  // namespace easynav

#endif  // EASYNAV_LOCALIZER__LOCALIZERNODE_HPP_
