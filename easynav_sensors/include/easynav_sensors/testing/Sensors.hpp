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
/// \brief For tests: what a sensors node publishes, told by hand.

#ifndef EASYNAV_SENSORS__TESTING__SENSORS_HPP_
#define EASYNAV_SENSORS__TESTING__SENSORS_HPP_

#include <map>
#include <string>
#include <utility>

#include "crom/crom.hpp"
#include "crom/sensor_msgs/msg/point_cloud2.hpp"

#include "easynav_common/Time.hpp"
#include "easynav_common/testing/Domain.hpp"
#include "easynav_sensors/PointPerceptionsReader.hpp"
#include "easynav_sensors/types/PointPerception.hpp"

namespace easynav
{
namespace testing
{

/// What a sensors node does: the perception of each sensor (by its name) on
/// "perceptions/points", one writer per sensor; one that is not valid goes out empty.
class Sensors
{
public:
  Sensors()
  : component_("sensors_node", "/", Parameters().arguments()) {}

  void tell(const std::string & sensor, const PointPerception & perception)
  {
    auto found = outs_.find(sensor);
    if (found == outs_.end()) {
      found = outs_.emplace(
        sensor, component_.connect_out<crom::sensor_msgs::msg::PointCloud2>(
          kPointPerceptionsTopic, crom::Options::with_capacity(16 * 1024 * 1024))).first;
    }
    if (perception.valid) {
      found->second.set(perception_to_rosmsg(perception));
    } else {
      auto empty = points_to_rosmsg({});
      empty.header.frame_id = perception.frame_id;
      empty.header.stamp = to_stamp(perception.stamp);
      found->second.set(empty);
    }
  }

private:
  crom::Component component_;
  std::map<std::string, crom::Out<crom::sensor_msgs::msg::PointCloud2>> outs_;
};

}  // namespace testing
}  // namespace easynav

#endif  // EASYNAV_SENSORS__TESTING__SENSORS_HPP_
