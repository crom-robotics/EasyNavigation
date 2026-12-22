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
/// \brief Where the velocity commands come from, for ControllerNode to arbitrate.

#ifndef EASYNAV_CORE__VELOCITYCOMMAND_HPP_
#define EASYNAV_CORE__VELOCITYCOMMAND_HPP_

namespace easynav
{

/// @brief The role a proposed velocity command plays, from lowest to highest priority.
enum class VelocitySource
{
  CONTROLLER,  ///< Nominal motion: the controller plugin's command.
  TAKEOVER,    ///< Takes over the robot's motion from the controller (smoothed).
  OVERRIDE,    ///< Emergency override of everything else (published as is, not smoothed).
};

/// @brief Where a command that takes over the robot's motion is proposed
/// (geometry_msgs/TwistStamped): each message is taken once.
constexpr char kTakeoverVelocityTopic[] = "cmd_vel_takeover";
/// @brief What the controller plugin commands, before the recovery system and the smoother
/// have their say: only written while somebody reads it (a person, the TUI).
constexpr char kControllerVelocityTopic[] = "cmd_vel_controller";

/// @brief Where an emergency override is proposed (geometry_msgs/TwistStamped): each
/// message is taken once, published as is.
constexpr char kOverrideVelocityTopic[] = "cmd_vel_override";

}  // namespace easynav

#endif  // EASYNAV_CORE__VELOCITYCOMMAND_HPP_
