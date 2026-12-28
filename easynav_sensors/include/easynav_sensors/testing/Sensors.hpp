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
/// \brief For tests: what a sensors node leaves in the NavState, told by hand.

#ifndef EASYNAV_SENSORS__TESTING__SENSORS_HPP_
#define EASYNAV_SENSORS__TESTING__SENSORS_HPP_

#include <string>
#include <vector>

#include "easynav_common/types/NavState.hpp"
#include "easynav_sensors/types/PointPerception.hpp"

namespace easynav
{
namespace testing
{

/// What a sensors node does: the perception of each sensor under its name in the NavState,
/// written as "sensors_node", and the groups of sensors.
///
///     easynav::testing::Sensors sensors(node.nav_state().main());
///     sensors.tell("laser", perception);
class Sensors
{
public:
  /// @param state Any view of the state the node under test uses.
  explicit Sensors(const NavState & state)
  : nav_state_(state.view("sensors_node")) {}

  /// @brief Declares the key of \p sensor, as the sensors node does when it configures.
  void declare(const std::string & sensor)
  {
    nav_state_.declare<PointPerception>(sensor);
  }

  /// @brief The perception of \p sensor from now on: a new value, as it is.
  void tell(const std::string & sensor, const PointPerception & perception)
  {
    nav_state_.set(sensor, perception);
  }

  /// @brief Makes \p sensors the sensors of \p group ("<sensor>.group").
  void group(const std::string & group, const std::vector<std::string> & sensors)
  {
    nav_state_.set_group(group, sensors);
  }

private:
  NavState nav_state_;
};

}  // namespace testing
}  // namespace easynav

#endif  // EASYNAV_SENSORS__TESTING__SENSORS_HPP_
