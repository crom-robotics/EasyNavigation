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
#include "crom/sensor_msgs/msg/point_cloud2.hpp"

#include "easynav_core/Transitions.hpp"
#include "easynav_sensors/PointPerceptionsReader.hpp"
#include "easynav_sensors/types/Perceptions.hpp"

namespace easynav
{

/**
 * @class SensorsNode
 * @brief The node of EasyNav that reads the sensors: the component "sensors_node".
 *
 * "sensors" lists them. Each one has a topic ("<sensor>.topic"), a type ("<sensor>.type") and
 * a handler plugin ("<sensor>.plugin", or the one that goes with its type) that reads its
 * input and keeps its perception. A sensor of points publishes it, with a writer of its own,
 * on "perceptions/points", or on "/perceptions/<group>" if "<sensor>.group" says so.
 *
 * There are no callbacks. In each real-time cycle of the node (its cycles "rt") every
 * handler looks at what arrived on its input, and the node checks how old each perception
 * is: one older than "forget_time" (s) is not valid any more, and nobody uses it until new
 * data arrives ("diagnostics" tells which). In its main cycles the node publishes
 * the points of every sensor together, on "sensors_node/perceptions", while somebody reads.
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

  /// @brief The topic the sensors of \p group write their points on: "perceptions/<group>",
  /// and "perceptions/points" for those without a group.
  [[nodiscard]] static std::string perception_topic(const std::string & group)
  {
    return group.empty() ? std::string(kPointPerceptionsTopic) : "perceptions/" + group;
  }

  /// @brief The perception the handler of \p sensor keeps, or nullptr if no such sensor is
  /// configured.
  [[nodiscard]] std::shared_ptr<PerceptionBase> get_perception(const std::string & sensor);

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
    const std::vector<std::shared_ptr<PerceptionHandler>> & handlers, crom::Time now);
  void report_data_age(
    const std::vector<std::shared_ptr<PerceptionHandler>> & handlers);

  std::vector<DataState> data_states_;
  // Whether some data is stamped hours away from now: another clock.
  bool other_clock_ {false};
  // How up to date the sensors are, when it changes: "diagnostics".
  std::optional<Diagnostics> diagnostics_;
  bool data_age_reported_ {false};

  // The points of every sensor, in the frame of the robot, for whoever looks: fused from
  // what was published on each topic of perceptions, read in the main cycles.
  crom::Out<crom::sensor_msgs::msg::PointCloud2> percept_pub_;
  std::vector<PointPerceptionsReader> fused_readers_;

  // The perception of each sensor of points, on "perceptions/points" (or "/perceptions/<group>"),
  // one writer per sensor; by the index of its handler, none for the others. Published from the
  // real-time cycle when there is a new one, and empty once when it grows old. While a
  // required sensor (`<sensor>.required`) has no recent data nothing is published at all: the
  // perceptions age, and a controller with a freshness contract on them is held (it brakes
  // the robot).
  void publish_perceptions(const std::vector<std::shared_ptr<PerceptionHandler>> & handlers);
  std::vector<std::optional<crom::Out<crom::sensor_msgs::msg::PointCloud2>>> perception_outs_;
  // The stamp of the last perception published of each sensor; none yet.
  std::vector<std::optional<crom::Time>> published_stamps_;
  std::vector<bool> published_empty_;
  // By the index of its handler: whether the sensor is required.
  std::vector<bool> required_;
  // The transforms as its main cycles see them: what the fusion above asks.
  crom::Tf tf_;

  double forget_time_ {1.0};

  std::unordered_map<std::string, std::string> type_to_plugin_;
};

}  // namespace easynav

#endif  // EASYNAV_SENSORS__SENSORSNODE_HPP_
