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

#include <chrono>
#include <cstdint>
#include <map>
#include <memory>
#include <optional>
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
 * A writer that is gone cannot say so: read(now) leaves out the perceptions more than
 * "max_age" away from now (older, or stamped ahead: a clock that is not the domain's), and
 * says so once a second through its component. Open it where its component may be connected
 * (not in a cycle); read it in the cycles.
 */
class PointPerceptionsReader
{
public:
  /// The age by default above which a perception is not used: that of "forget_time".
  static constexpr std::chrono::nanoseconds kDefaultMaxAge {std::chrono::seconds(1)};

  explicit PointPerceptionsReader(
    crom::Component & component, const std::string & topic = kPointPerceptionsTopic,
    std::chrono::nanoseconds max_age = kDefaultMaxAge);

  /// @brief Takes what arrived since the last call; the perceptions, one per sensor, as they
  /// are now. A cloud that cannot be read leaves the last one of its sensor.
  const PointPerceptions & read();

  /// @brief As read(), but only the perceptions at most "max_age" away from \p now_ns (time
  /// of the domain): those of a writer that is gone, or stamped by another clock, are left
  /// out, and that is said.
  const PointPerceptions & read(std::int64_t now_ns);

private:
  // Says, at most once a second of the domain, why perceptions were left out.
  void tell_left_out(std::int64_t now_ns, std::int64_t age_ns);

  crom::Component & component_;
  crom::In<sensor_msgs::msg::PointCloud2> in_;
  // By writer: the latest perception of each sensor.
  std::map<std::uint64_t, std::shared_ptr<PointPerception>> latest_;
  PointPerceptions perceptions_;
  std::int64_t max_age_ns_;
  // What read(now) gives; its capacity is kept from one call to the next.
  PointPerceptions recent_;
  // When that was last said (time of the domain); none yet.
  std::optional<std::int64_t> told_at_;
};

}  // namespace easynav

#endif  // EASYNAV_SENSORS__POINTPERCEPTIONSREADER_HPP_
