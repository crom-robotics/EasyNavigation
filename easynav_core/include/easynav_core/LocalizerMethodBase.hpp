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
#include <optional>
#include <string>

#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"

#include "easynav_common/types/NavState.hpp"
#include "easynav_core/MethodBase.hpp"

namespace easynav
{

/**
 * @class LocalizerMethodBase
 * @brief Base class for localization methods: they give the pose of the robot (a
 * nav_msgs/Odometry in the map frame, set_pose()), which their node publishes on
 * "/odometry/filtered", with a real-time update at "<plugin>.rt_freq" and another at
 * "<plugin>.freq".
 */
class LocalizerMethodBase : public MethodBase
{
public:
  LocalizerMethodBase() = default;
  virtual ~LocalizerMethodBase() = default;

  /// @brief Runs the real-time update: what the localizer node calls in every real-time
  /// cycle of the plugin. A method that throws does not bring EasyNav down.
  /// @return The pose of the robot it gave (set_pose()), if it gave one.
  std::optional<nav_msgs::msg::Odometry> internal_update_rt(
    crom::Cycle & cycle,
    NavState & nav_state);

  /// @brief Runs the update that is not real-time, in every cycle of the plugin for it.
  /// @return The pose of the robot it gave (set_pose()), if it gave one.
  std::optional<nav_msgs::msg::Odometry> internal_update(crom::Cycle & cycle, NavState & nav_state);

  /// @brief Also opens what it reads the last known pose from: here, never in a cycle.
  void initialize(crom::Component & component, const std::string & plugin_name) override;

  /// @brief Whether a pose can be published as the robot's: finite, with a rotation, and in
  /// the map frame.
  [[nodiscard]] static bool is_valid_pose(const nav_msgs::msg::Odometry & pose);

protected:
  /// @brief The pose of the robot in the map, with its velocity: what the node publishes on
  /// "/odometry/filtered" after this update. Only from update_rt() or update(), each its own.
  void set_pose(const nav_msgs::msg::Odometry & pose);

  /// @brief The real-time part of the localization (e.g. prediction from odometry).
  virtual void update_rt(crom::Cycle & cycle, NavState & nav_state) = 0;

  /// @brief The part that is not real-time (e.g. correction against the map).
  virtual void update(crom::Cycle & cycle, NavState & nav_state) = 0;

  /**
   * @brief Hook called once, before the first update, with the pose EasyNav last knew the
   * robot at (the last on "/odometry/filtered"), if there is a valid one: a localizer that
   * starts again (after a reconfiguration) can go on from there.
   */
  virtual void on_last_known_pose(
    [[maybe_unused]] const geometry_msgs::msg::PoseWithCovarianceStamped & pose) {}

private:
  // The last pose published on "/odometry/filtered", given once to on_last_known_pose().
  void check_last_known_pose();

  std::once_flag last_known_pose_once_;
  std::optional<crom::In<nav_msgs::msg::Odometry>> last_pose_in_;  // "/odometry/filtered"
};

}  // namespace easynav

#endif  // EASYNAV_CORE__LOCALIZERMETHODBASE_HPP_
