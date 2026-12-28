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
/// \brief Declaration of the CommandGuard class.

#ifndef EASYNAV_CONTROLLER__SAFETY__COMMANDGUARD_HPP_
#define EASYNAV_CONTROLLER__SAFETY__COMMANDGUARD_HPP_

#include <cstdint>
#include <optional>
#include <string>

#include "crom/crom.hpp"
#include "crom/diagnostic_msgs/msg/diagnostic_status.hpp"
#include "crom/geometry_msgs/msg/twist_stamped.hpp"

#include "easynav_common/types/NavState.hpp"
#include "easynav_controller/VelocityMux.hpp"

namespace easynav::safety
{

/**
 * @class CommandGuard
 * @brief Keeps the velocity command sent to the robot from being stale or invalid.
 *
 * Around ControllerNode's VelocityMux, every RT cycle:
 * - only new controller commands (stamp or value changed) are proposed (is_new());
 * - non-finite proposals are discarded before the mux selects (discard_non_finite());
 * - a non-zero target with no new proposal for "cmd_timeout" s becomes zero (supervise());
 * - the command is republished every "cmd_vel_keepalive_period" s (keepalive_due()), and each
 *   one is good for twice that period for its readers (options());
 * - problems are reported in NavState as "diagnostics.cmd_vel" (report()).
 */
class CommandGuard
{
public:
  using Status = crom::diagnostic_msgs::msg::DiagnosticStatus;

  /// @brief Declares "cmd_timeout" and "cmd_vel_keepalive_period" in \p node.
  void declare_parameters(crom::Component & node);

  /// @brief Declares its key of \p nav_state, "diagnostics.cmd_vel", in the group
  /// "diagnostics": when the node configures.
  static void declare(NavState & nav_state);

  /// @brief Reads and checks the parameters, and starts over. Logs and returns false if invalid.
  /// \p node must outlive the guard's use: it logs through it.
  bool configure(crom::Component & node);

  /// @brief Checks "cmd_timeout" against the period (s) of \p controller. Logs if not longer.
  bool check_controller_period(double period, const std::string & controller) const;

  /// @brief Options of the velocity output: only the latest command matters and, with a
  /// keepalive, a command is good for twice its period (the deadline official offers as QoS).
  [[nodiscard]] crom::Options options() const;

  /// @brief Whether a controller command is new (stamp or value changed). Remembers it.
  bool is_new(const crom::geometry_msgs::msg::TwistStamped & cmd);

  /// @brief Forgets the last controller command: the next one is new (the time started again).
  void forget_command()
  {
    last_controller_cmd_.reset();
    before_stop_.reset();
  }

  /// @brief The robot was stopped with \p stop, and the controller is still the same: neither
  /// \p stop nor the command it had before is a new one. (A controller that got frozen would
  /// otherwise move the robot when it is activated again.)
  void stopped(const crom::geometry_msgs::msg::TwistStamped & stop);

  /// @brief Consumes this cycle's non-finite proposals. @return Whether any was discarded.
  bool discard_non_finite(NavState & nav_state);

  /// @brief \p selection, or zero if its non-zero target is held for longer than the timeout.
  VelocityMux::Selection supervise(const VelocityMux::Selection & selection, crom::Time now);

  /// @brief The time started again at \p now (crom::Cycle::time_reset()): the timeout counts
  /// from it, and the keepalive is due.
  void time_reset(crom::Time now);

  /// @brief Whether the target was zeroed because no proposal arrived in time.
  [[nodiscard]] bool timed_out() const {return timed_out_;}

  /// @brief Updates "diagnostics.cmd_vel" after this cycle's selection.
  /// @return Whether the status changed (it was written).
  bool report(NavState & nav_state, bool discarded, bool fresh);

  /// @brief The status last written by report(), if any (for the "diagnostics" topic).
  [[nodiscard]] const Status * status() const {return reported_ ? &status_ : nullptr;}

  /// @brief Whether the command must be republished at \p now (keepalive).
  [[nodiscard]] bool keepalive_due(crom::Time now) const;

  /// @brief Records that a command stamped \p stamp was published.
  void published(crom::Time stamp) {last_publish_ = stamp;}

  /// @brief Forgets the timeout, keepalive and last command (e.g. once the robot is stopped).
  /// The last report is kept: NavState outlives a reconfiguration, its ERROR must be cleared.
  void reset();

  [[nodiscard]] double cmd_timeout() const {return cmd_timeout_;}
  [[nodiscard]] double keepalive_period() const {return keepalive_period_;}

private:
  bool write_report(NavState & nav_state, std::uint8_t level, const std::string & message);

  double cmd_timeout_ {0.5};
  double keepalive_period_ {0.0};
  crom::Component * node_ {nullptr};  // Logs through it.
  std::string timeout_message_;

  std::optional<crom::geometry_msgs::msg::TwistStamped> last_controller_cmd_;
  std::optional<crom::geometry_msgs::msg::TwistStamped> before_stop_;
  std::optional<crom::Time> last_proposal_;
  std::optional<crom::Time> last_publish_;
  bool timed_out_ {false};
  // The last report: kept whole, so writing a change allocates nothing once warm.
  bool reported_ {false};
  Status status_;
};

}  // namespace easynav::safety

#endif  // EASYNAV_CONTROLLER__SAFETY__COMMANDGUARD_HPP_
