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

#include <cstdint>
#include <optional>

#include "crom/geometry_msgs/msg/twist_stamped.hpp"

#include "easynav_common/types/NavState.hpp"

namespace easynav
{

/// @brief The role a proposed velocity command plays, from lowest to highest priority.
enum class VelocitySource
{
  CONTROLLER,  ///< Nominal motion: the controller plugin's command.
  TAKEOVER,    ///< Takes over the robot's motion from the controller (smoothed).
  OVERRIDE,    ///< Emergency override: not smoothed, within the safety speed.
};

/// @brief NavState key (bool): while true, the command is zero, braking within the limits,
/// whoever proposes (e.g. in safety mode, with a robot pose too old).
inline constexpr char kInhibitMotionKey[] = "inhibit_motion";

/// @brief What a source last proposed, in its key of the navigation state, and which
/// proposal of it this is: a number that grows with every one.
struct VelocityProposal
{
  std::uint64_t number {0};
  crom::geometry_msgs::msg::TwistStamped cmd;
};

/**
 * Every source proposes its command in its own key of the navigation state
 * ("cmd_vel.proposal.controller", ".takeover", ".override"), once per real-time cycle it
 * produces one. The controller node takes them, picks by priority, smooths and publishes: a
 * proposal is taken once, and what was taken is said in "<key>.taken" (the number of the
 * last one), so nobody writes in the key of another.
 */
namespace velocity_command
{

/// @brief Declares the key `source` proposes in, written by `nav_state`'s owner: when the
/// node that proposes configures (NavState::declare()).
void declare_proposals(NavState & nav_state, VelocitySource source);

/// @brief Declares the keys that say what was taken of every source, written by
/// `nav_state`'s owner: when the node that takes configures, the controller node.
void declare_taker(NavState & nav_state);

/// @brief Proposes `cmd` as the command of `source`.
void propose(
  NavState & nav_state, VelocitySource source,
  const crom::geometry_msgs::msg::TwistStamped & cmd);

/// @brief The command `source` proposed and nobody took yet, if any, without taking it.
std::optional<crom::geometry_msgs::msg::TwistStamped> peek(
  const NavState & nav_state, VelocitySource source);

/// @brief The command `source` proposed and nobody took yet, if any, taking it: it is not
/// given again, in this cycle of the view or later. Only for the node that publishes the
/// command, the controller node.
/// @throws std::runtime_error For a view of another node than the one that first took.
std::optional<crom::geometry_msgs::msg::TwistStamped> take(
  NavState & nav_state, VelocitySource source);

}  // namespace velocity_command

}  // namespace easynav

#endif  // EASYNAV_CORE__VELOCITYCOMMAND_HPP_
