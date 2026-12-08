// Copyright 2026 Intelligent Robotics Lab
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
/// \brief What a sensors node publishes, read back as point perceptions.

#ifndef EASYNAV_SENSORS__POINTPERCEPTIONSREADER_HPP_
#define EASYNAV_SENSORS__POINTPERCEPTIONSREADER_HPP_

#include <cstdint>
#include <map>
#include <memory>
#include <string>

#include "crom/crom.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"

#include "easynav_sensors/types/PointPerception.hpp"

namespace easynav
{

/// The topic of the point perceptions of the sensors in no group.
constexpr char kPointPerceptionsTopic[] = "/perceptions/points";

/**
 * @class PointPerceptionsReader
 * @brief The point perceptions on a topic of a sensors node: one writer per sensor, each
 * cloud in its own frame and with its own stamp, and the latest of each one kept.
 *
 * A sensor whose data grew old publishes an empty cloud: its points are not used any more.
 * Open it where its component may be connected (not in a cycle); read it in the cycles.
 */
class PointPerceptionsReader
{
public:
  explicit PointPerceptionsReader(
    crom::Component & component, const std::string & topic = kPointPerceptionsTopic);

  /// @brief Takes what arrived since the last call; the perceptions, one per sensor, as they
  /// are now. A cloud that cannot be read leaves the last one of its sensor.
  const PointPerceptions & read();

private:
  crom::In<sensor_msgs::msg::PointCloud2> in_;
  // By writer: the latest perception of each sensor.
  std::map<std::uint64_t, std::shared_ptr<PointPerception>> latest_;
  PointPerceptions perceptions_;
};

}  // namespace easynav

#endif  // EASYNAV_SENSORS__POINTPERCEPTIONSREADER_HPP_
