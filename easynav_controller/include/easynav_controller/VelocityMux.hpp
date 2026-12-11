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
/// \brief Declaration of the VelocityMux class.

#ifndef EASYNAV_CONTROLLER__VELOCITYMUX_HPP_
#define EASYNAV_CONTROLLER__VELOCITYMUX_HPP_

#include <array>
#include <optional>

#include "crom/geometry_msgs/msg/twist_stamped.hpp"

#include "easynav_core/VelocityCommand.hpp"

namespace easynav
{

/**
 * @class VelocityMux
 * @brief Decides, every RT cycle, which velocity command is sent to the robot.
 *
 * Takes the commands proposed since the last selection, each once, and picks, by priority:
 * 1. an emergency override (VelocitySource::OVERRIDE, published as is, not smoothed);
 * 2. a command that takes over the robot's motion (VelocitySource::TAKEOVER);
 * 3. zero, while navigation is paused;
 * 4. the nominal controller's command (VelocitySource::CONTROLLER).
 * With no new proposal, the last target is kept, so the smoother can keep ramping towards it.
 * Proposals may come from another thread than the selection.
 */
class VelocityMux
{
public:
  /// @brief Who the selected command comes from.
  enum class Choice {NONE, CONTROLLER, PAUSED, TAKEOVER, OVERRIDE};

  /// @brief This cycle's selection.
  struct Selection
  {
    crom::geometry_msgs::msg::TwistStamped cmd;  ///< Target command.
    Choice choice {Choice::NONE};          ///< Who it comes from.
    bool fresh {false};                    ///< A new command was proposed this cycle.
    bool smooth {true};                    ///< Whether it must go through the smoother.
  };

  /// @brief Proposes \p source's command; the next select() takes it. A newer one from the
  /// same source replaces it.
  void propose(VelocitySource source, const crom::geometry_msgs::msg::TwistStamped & cmd);

  /// @brief Takes the proposals and selects the command.
  /// @param paused Whether navigation is paused (then the controller's command is a stop).
  Selection select(bool paused);

  /// @brief Forgets the last target and what was proposed (e.g. on activation).
  void reset();

private:
  // Proposed and selected by the stages of the real-time loop, one after the other in one
  // thread (CROM D-87): no lock.
  std::array<std::optional<crom::geometry_msgs::msg::TwistStamped>, 3> pending_;
  crom::geometry_msgs::msg::TwistStamped last_target_;
  Choice last_choice_ {Choice::NONE};
};

}  // namespace easynav

#endif  // EASYNAV_CONTROLLER__VELOCITYMUX_HPP_
