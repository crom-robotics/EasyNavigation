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

#include <optional>

#include "easynav_common/types/NavState.hpp"
#include "easynav_core/MethodBase.hpp"
#include "nav_msgs/msg/path.hpp"

namespace easynav
{

/**
 * @class PlannerMethodBase
 * @brief Base class for path planning methods: in each cycle they give the path to the goals
 * (set_path()), which their node checks and publishes on "/plan", at "<plugin>.freq".
 */
class PlannerMethodBase : public MethodBase
{
public:
  PlannerMethodBase() = default;
  virtual ~PlannerMethodBase() = default;

  /// @brief Runs the method: what its node calls in every cycle of the plugin. A method
  /// that throws does not bring EasyNav down.
  void internal_update(crom::Cycle & cycle, NavState & nav_state);

  /// @brief The path the method gave in its last update, if it gave one.
  [[nodiscard]] std::optional<nav_msgs::msg::Path> take_path();

protected:
  /// @brief The path to the goals: what the node publishes on "/plan" after this update.
  /// An empty path means there is nothing to follow.
  void set_path(const nav_msgs::msg::Path & path) {path_ = path;}

  /// @brief The work of the method.
  /// @param cycle The cycle it runs in: its time, and its trace.
  virtual void update(crom::Cycle & cycle, NavState & nav_state) = 0;

private:
  std::optional<nav_msgs::msg::Path> path_;
};

}  // namespace easynav

#endif  // EASYNAV_CORE__PLANNERMETHODBASE_HPP_
