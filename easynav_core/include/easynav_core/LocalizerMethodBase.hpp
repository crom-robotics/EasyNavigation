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
/// \brief Abstract base class for localization methods in Easy Navigation.

#ifndef EASYNAV_CORE__LOCALIZERMETHODBASE_HPP_
#define EASYNAV_CORE__LOCALIZERMETHODBASE_HPP_

#include <mutex>

#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"

#include "easynav_common/types/NavState.hpp"
#include "easynav_core/MethodBase.hpp"

namespace easynav
{

/**
 * @class LocalizerMethodBase
 * @brief Base class for localization methods: they keep "robot_pose" (a nav_msgs/Odometry in
 * the map frame) in the NavState, with a real-time update at "<plugin>.rt_freq" and another
 * at "<plugin>.freq".
 */
class LocalizerMethodBase : public MethodBase
{
public:
  LocalizerMethodBase() = default;
  virtual ~LocalizerMethodBase() = default;

  /// @brief Runs the real-time update: what the localizer node calls in every real-time
  /// cycle of the plugin. A method that throws does not bring EasyNav down.
  void internal_update_rt(crom::Cycle & cycle, NavState & nav_state);

  /// @brief Runs the update that is not real-time, in every cycle of the plugin for it.
  void internal_update(crom::Cycle & cycle, NavState & nav_state);

protected:
  /// @brief The real-time part of the localization (e.g. prediction from odometry).
  virtual void update_rt(crom::Cycle & cycle, NavState & nav_state) = 0;

  /// @brief The part that is not real-time (e.g. correction against the map).
  virtual void update(crom::Cycle & cycle, NavState & nav_state) = 0;

  /**
   * @brief Hook called once, before the first update, with the pose EasyNav last knew the
   * robot at ("robot_pose" in the NavState), if there is a valid one: a localizer that
   * starts again (after a reconfiguration) can go on from there.
   */
  virtual void on_last_known_pose(
    [[maybe_unused]] const geometry_msgs::msg::PoseWithCovarianceStamped & pose) {}

private:
  void check_last_known_pose(const NavState & nav_state);

  std::once_flag last_known_pose_once_;
};

}  // namespace easynav

#endif  // EASYNAV_CORE__LOCALIZERMETHODBASE_HPP_
