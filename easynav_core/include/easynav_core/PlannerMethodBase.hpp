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
/// \brief Abstract base class for path planning methods in Easy Navigation.

#ifndef EASYNAV_CORE__PLANNERMETHODBASE_HPP_
#define EASYNAV_CORE__PLANNERMETHODBASE_HPP_

#include "easynav_common/types/NavState.hpp"
#include "easynav_core/MethodBase.hpp"

namespace easynav
{

/**
 * @class PlannerMethodBase
 * @brief Base class for path planning methods: they write the path to the goals ("path", a nav_msgs/Path) in the NavState, at
 * "<plugin>.freq".
 */
class PlannerMethodBase : public MethodBase
{
public:
  PlannerMethodBase() = default;
  virtual ~PlannerMethodBase() = default;

  /// @brief Runs the method: what its node calls in every cycle of the plugin. A method
  /// that throws does not bring EasyNav down.
  void internal_update(crom::Cycle & cycle, NavState & nav_state);

protected:
  /// @brief The work of the method.
  /// @param cycle The cycle it runs in: its time, and its trace.
  virtual void update(crom::Cycle & cycle, NavState & nav_state) = 0;
};

}  // namespace easynav

#endif  // EASYNAV_CORE__PLANNERMETHODBASE_HPP_
