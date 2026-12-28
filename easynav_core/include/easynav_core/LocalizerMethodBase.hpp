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

#include <cstddef>
#include <mutex>
#include <string>

#include "crom/geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "crom/nav_msgs/msg/odometry.hpp"

#include "easynav_common/types/NavState.hpp"
#include "easynav_core/MethodBase.hpp"

namespace easynav
{

/**
 * @class LocalizerMethodBase
 * @brief Base class for localization methods: they estimate the pose of the robot and leave
 * it in the navigation state as "robot_pose" (nav_msgs/Odometry, in the map frame).
 */
class LocalizerMethodBase : public MethodBase
{
public:
  LocalizerMethodBase() = default;
  virtual ~LocalizerMethodBase() = default;

protected:
  /// @brief The rates it counts and tells.
  [[nodiscard]] CountedRates counted_rates() const override {return {true, true};}

public:
  /// @brief Runs update_rt() in `cycle`: called by the node, in its real-time stage.
  void internal_update_rt(crom::Cycle & cycle, NavState & nav_state);

  /// @brief Runs update() in `cycle`: called by the node, in its stage that is not real-time.
  void internal_update(crom::Cycle & cycle, NavState & nav_state);

  /// @brief Whether `pose` can be the pose of the robot: finite, a real orientation, in the
  /// map frame.
  [[nodiscard]] static bool is_valid_pose(const crom::nav_msgs::msg::Odometry & pose);

  /// @brief The bytes of a /tf message with one transform from `parent` to `child`, as CROM
  /// encodes it (CDR): the room a fixed broadcaster of that transform needs.
  [[nodiscard]] static std::size_t one_transform_bytes(
    const std::string & parent, const std::string & child);

protected:
  /**
   * @brief What tells the transform from the map frame to the odometry frame (TFInfo) on
   * /tf: fixed, with room for exactly that message, so that the real-time readers of /tf read
   * it wait-free (CROM D-177). One per kind of cycle that tells it; after initialize().
   */
  [[nodiscard]] crom::TfBroadcaster map_to_odom_broadcaster();

  /// @brief The real-time part of the localization: prediction with odometry, typically.
  virtual void update_rt(NavState & nav_state) = 0;

  /// @brief The part that is not real-time: correction with the sensors, typically.
  virtual void update(NavState & nav_state) = 0;

  /**
   * @brief The last pose the navigation state had before this localizer started (after a
   * reconfiguration, say): where to start from instead of its configured initial pose.
   * Called once, before its first update, only if there is a valid one.
   */
  virtual void on_last_known_pose(
    [[maybe_unused]] const crom::geometry_msgs::msg::PoseWithCovarianceStamped & pose) {}

private:
  void check_last_known_pose(const NavState & nav_state);

  std::once_flag last_known_pose_once_;
};

}  // namespace easynav

#endif  // EASYNAV_CORE__LOCALIZERMETHODBASE_HPP_
