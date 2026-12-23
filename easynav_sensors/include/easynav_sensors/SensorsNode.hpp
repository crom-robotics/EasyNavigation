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
/// \brief Declaration of the SensorsNode class, the node that reads the sensors.

#ifndef EASYNAV_SENSORS__SENSORSNODE_HPP_
#define EASYNAV_SENSORS__SENSORSNODE_HPP_

#include <cstdint>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

#include "pluginlib/class_loader.hpp"

#include "crom/diagnostic_msgs/msg/diagnostic_array.hpp"

#include "easynav_common/Diagnostics.hpp"
#include "easynav_common/NodeNavState.hpp"
#include "crom/sensor_msgs/msg/point_cloud2.hpp"

#include "easynav_core/Transitions.hpp"
#include "easynav_sensors/types/Perceptions.hpp"
#include "easynav_sensors/types/PointPerception.hpp"

namespace easynav
{

/**
 * @class SensorsNode
 * @brief The node of EasyNav that reads the sensors: the component "sensors_node".
 *
 * "sensors" lists them. Each one has a topic ("<sensor>.topic"), a type ("<sensor>.type") and
 * a handler plugin ("<sensor>.plugin", or the one that goes with its type) that reads its
 * input and keeps its perception. The perception is left in the NavState under the name of
 * the sensor, a new value each time there is new data, and "<sensor>.group" puts the sensor
 * in a group of the NavState: what the plugins read (get_no_group(), get_group(),
 * get_by_type(), PointPerceptionsReader).
 *
 * There are no callbacks. In each real-time cycle of the node (its cycles "rt") every
 * handler looks at what arrived on its input, and the node checks how old each perception
 * is: one older than "forget_time" (s) is not valid any more, and nobody uses it until new
 * data arrives ("diagnostics" and "diagnostics.sensors" in the NavState tell which). While a
 * sensor with "<sensor>.required" has no recent data no perception is usable: those in the
 * NavState are left as not valid and no new one is set, so that they age. In its main cycles
 * the node publishes the points of every sensor together, on "sensors_node/perceptions",
 * while somebody reads.
 */
class SensorsNode : public crom::Component
{
public:
  explicit SensorsNode(const NodeArguments & arguments = std::nullopt);

  SensorsNode(const SensorsNode &) = delete;
  SensorsNode & operator=(const SensorsNode &) = delete;

  /// @brief Its code for the transitions of EasyNav's life cycle, which it follows (the
  /// system node leads it): CROM runs it in order, and never during a step.
  bool on_transition(crom::Transition transition);
  ~SensorsNode();

  /// @brief One real-time cycle: every sensor is read, and how old its data is is checked.
  /// @return Whether a sensor has new data in this cycle (of those with "<sensor>.trigger",
  /// all by default): what the localizer and the controller run at once for.
  bool cycle_rt(crom::Cycle & cycle);

  /// @brief One cycle that is not real-time: the points of all the sensors together, for
  /// whoever looks.
  void cycle(crom::Cycle & cycle);

  /// @brief Makes \p state the navigation state of the node: what the system gives every
  /// node, before they are configured.
  void use_nav_state(const NavState & state) {nav_state_.use(state);}

  /// @brief Its views of the navigation state: for the system, and for tests.
  [[nodiscard]] NodeNavState & nav_state() {return nav_state_;}

  /// @brief The perception the handler of \p sensor keeps (its own, not the value in the
  /// NavState), or nullptr if no such sensor is configured.
  [[nodiscard]] std::shared_ptr<PerceptionBase> get_perception(const std::string & sensor);

  /// @brief The topics of its sensors, as the configuration names them, each once: what the
  /// system wakes the sensors for when new data comes (CROM D-156). Read from the parameters,
  /// so it is known before the node is configured.
  [[nodiscard]] std::vector<std::string> input_topics();

protected:
  bool on_configure();
  bool on_cleanup();

  // Declared before the handlers so it is destroyed after them: their code lives in the
  // libraries this loader keeps open.
  std::unique_ptr<pluginlib::ClassLoader<PerceptionHandler>> handler_loader_;
  // Changed only in transitions, when no step of any loop runs (CROM D-87): no lock.
  std::vector<std::shared_ptr<PerceptionHandler>> handler_list_;

private:
  void release_handlers();

  /// @brief How recent the data of a sensor is.
  enum class DataState : uint8_t {FRESH, NO_DATA, STALE};

  // Invalidates the perceptions older than "forget_time" and reports the changes.
  void check_data_age(
    const std::vector<std::shared_ptr<PerceptionHandler>> & handlers, NavState & nav_state,
    crom::Time now);
  void report_data_age(
    const std::vector<std::shared_ptr<PerceptionHandler>> & handlers, NavState & nav_state);

  // The navigation state, as each of its two cycles sees it.
  NodeNavState nav_state_ {"sensors_node"};

  std::vector<DataState> data_states_;
  // Whether some data is stamped hours away from now: another clock.
  bool other_clock_ {false};
  // How up to date the sensors are, when it changes: "diagnostics".
  std::optional<Diagnostics> diagnostics_;
  bool data_age_reported_ {false};

  // The points of every sensor, in the frame of the robot, for whoever looks: fused from
  // the point perceptions in the NavState, read in the main cycles.
  crom::Out<crom::sensor_msgs::msg::PointCloud2> percept_pub_;
  PointPerceptionsReader fused_reader_ {PointPerceptionsReader::by_type()};

  // Leaves in the NavState the perception of each sensor that has new data, or whose validity
  // changed (grown old, usable again). While a required sensor (`<sensor>.required`) has no
  // recent data none is usable: those set are left as not valid, once, and no new one is set.
  void set_perceptions(
    const std::vector<std::shared_ptr<PerceptionHandler>> & handlers, NavState & nav_state);
  // By the index of its handler. All sized in configure: used in every real-time cycle.
  struct InNavState
  {
    bool required {false};  // "<sensor>.required".
    bool arrived {false};   // New data in this cycle.
    bool valid {false};     // Whether what it left in the NavState says it is valid.
  };
  std::vector<InNavState> in_nav_state_;
  // The groups of sensors it made in the NavState: emptied when it is cleaned up.
  std::vector<std::string> groups_;
  // The transforms as its main cycles see them: what the fusion above asks.
  crom::Tf tf_;

  double forget_time_ {1.0};

  std::unordered_map<std::string, std::string> type_to_plugin_;
};

}  // namespace easynav

#endif  // EASYNAV_SENSORS__SENSORSNODE_HPP_
