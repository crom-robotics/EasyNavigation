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
/// \brief Abstract base class for planning methods in Easy Navigation.

#ifndef EASYNAV_CORE__PLANNERMETHODBASE_HPP_
#define EASYNAV_CORE__PLANNERMETHODBASE_HPP_

#include "easynav_common/types/NavState.hpp"
#include "easynav_core/MethodBase.hpp"

namespace easynav
{

/**
 * @class PlannerMethodBase
 * @brief Base class for planning methods: they compute the path to the goals and leave it in
 * the navigation state as "path" (nav_msgs/Path).
 */
class PlannerMethodBase : public MethodBase
{
public:
  PlannerMethodBase() = default;
  virtual ~PlannerMethodBase() = default;

protected:
  /// @brief The rates it counts and tells.
  [[nodiscard]] CountedRates counted_rates() const override {return {false, true};}

public:
  /// @brief Runs update() in `cycle`: called by the node, in its stage.
  void internal_update(crom::Cycle & cycle, NavState & nav_state);

protected:
  /// @brief Plans with what the navigation state has: goals, pose, map.
  virtual void update(NavState & nav_state) = 0;
};

}  // namespace easynav

#endif  // EASYNAV_CORE__PLANNERMETHODBASE_HPP_
