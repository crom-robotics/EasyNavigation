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
/// \brief Implementation of the CommandGuard class.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <sstream>
#include <string>

#include "easynav_controller/safety/CommandGuard.hpp"
#include "easynav_core/VelocityCommand.hpp"

namespace easynav::safety
{

namespace
{
constexpr double kDefaultCmdTimeout = 0.5;
constexpr double kDefaultKeepalivePeriod = 0.0;

// Static: no allocation in the RT cycle.
const std::string kDiagnostic {"diagnostics.cmd_vel"};  // NOLINT(runtime/string)
const std::string kDiagnosticsGroup {"diagnostics"};  // NOLINT(runtime/string)
const std::string kDiscardedMessage {  // NOLINT(runtime/string)
  "Non-finite velocity command discarded"};
const std::string kReceivingMessage {"Receiving velocity commands"};  // NOLINT(runtime/string)

bool is_finite(const crom::geometry_msgs::msg::Twist & t)
{
  return std::isfinite(t.linear.x) && std::isfinite(t.linear.y) && std::isfinite(t.linear.z) &&
         std::isfinite(t.angular.x) && std::isfinite(t.angular.y) && std::isfinite(t.angular.z);
}
}  // namespace

void
CommandGuard::declare_parameters(crom::Component & node)
{
  (void)node.param("cmd_timeout", kDefaultCmdTimeout);
  (void)node.param("cmd_vel_keepalive_period", kDefaultKeepalivePeriod);
}

void
CommandGuard::declare(NavState & nav_state)
{
  nav_state.declare<Status>(kDiagnostic);
  nav_state.add_to_group(kDiagnosticsGroup, kDiagnostic);
}

bool
CommandGuard::configure(crom::Component & node)
{
  node_ = &node;
  cmd_timeout_ = node.param("cmd_timeout", kDefaultCmdTimeout).get();
  keepalive_period_ = node.param("cmd_vel_keepalive_period", kDefaultKeepalivePeriod).get();
  reset();

  // Not just < 0: a NaN would silently disable them.
  if (!std::isfinite(cmd_timeout_) || cmd_timeout_ < 0.0 ||
    !std::isfinite(keepalive_period_) || keepalive_period_ < 0.0)
  {
    node.error(
      "cmd_timeout (%f) and cmd_vel_keepalive_period (%f) must be finite and >= 0",
      cmd_timeout_, keepalive_period_);
    return false;
  }

  std::ostringstream message;
  message << "No new velocity command in " << cmd_timeout_ << " s: stopping";
  timeout_message_ = message.str();

  status_.name = "cmd_vel";
  status_.hardware_id = node.name();
  // Room for any of its messages: a change of the report allocates nothing.
  status_.message.reserve(
    std::max({timeout_message_.size(), kDiscardedMessage.size(), kReceivingMessage.size()}));
  return true;
}

bool
CommandGuard::check_controller_period(double period, const std::string & controller) const
{
  if (cmd_timeout_ > 0.0 && cmd_timeout_ <= period) {
    if (node_ != nullptr) {
      node_->error(
        "cmd_timeout (%f s) must be longer than the period of controller [%s] (%f s), or "
        "every command would time out", cmd_timeout_, controller.c_str(), period);
    }
    return false;
  }
  return true;
}

crom::Options
CommandGuard::options() const
{
  // Only the latest command matters.
  crom::Options options;
  options.depth = 1;
  if (keepalive_period_ > 0.0) {
    options.valid_for = crom::Duration::from_seconds(2.0 * keepalive_period_).to_chrono();
  }
  return options;
}

bool
CommandGuard::is_new(const crom::geometry_msgs::msg::TwistStamped & cmd)
{
  if ((last_controller_cmd_ && cmd == *last_controller_cmd_) ||
    (before_stop_ && cmd == *before_stop_))
  {
    return false;
  }
  last_controller_cmd_ = cmd;
  before_stop_.reset();
  return true;
}

void
CommandGuard::stopped(const crom::geometry_msgs::msg::TwistStamped & stop)
{
  // Stopped twice in a row (deactivated, then shut down): the one before is still the same.
  const auto before = before_stop_ ? before_stop_ : last_controller_cmd_;
  reset();
  before_stop_ = before;
  last_controller_cmd_ = stop;
}

bool
CommandGuard::discard_non_finite(NavState & nav_state)
{
  bool discarded = false;
  for (const auto source : {VelocitySource::OVERRIDE, VelocitySource::TAKEOVER,
      VelocitySource::CONTROLLER})
  {
    const auto cmd = velocity_command::peek(nav_state, source);
    if (cmd && !is_finite(cmd->twist)) {
      (void)velocity_command::take(nav_state, source);
      discarded = true;
    }
  }
  return discarded;
}

VelocityMux::Selection
CommandGuard::supervise(const VelocityMux::Selection & selection, crom::Time now)
{
  if (selection.fresh) {
    last_proposal_ = now;
    timed_out_ = false;
    return selection;
  }
  if (last_proposal_ && now < *last_proposal_) {
    last_proposal_ = now;  // The clock jumped back: count the timeout from now.
  }

  auto stop = selection;
  stop.cmd.twist = crom::geometry_msgs::msg::Twist();
  if (timed_out_) {
    return stop;
  }
  if (cmd_timeout_ > 0.0 && last_proposal_ && selection.cmd.twist != stop.cmd.twist &&
    (now - *last_proposal_).seconds() > cmd_timeout_)
  {
    // Nobody keeps commanding the robot: stop it instead of holding a stale command.
    timed_out_ = true;
    stop.fresh = true;  // A new (zero) target.
    return stop;
  }
  return selection;
}

void
CommandGuard::time_reset(crom::Time now)
{
  // The command that is followed is not cut by the jump: its timeout counts from it.
  if (last_proposal_) {last_proposal_ = now;}
  last_publish_.reset();
}

bool
CommandGuard::report(NavState & nav_state, bool discarded, bool fresh)
{
  if (timed_out_) {
    return write_report(nav_state, Status::ERROR, timeout_message_);
  } else if (discarded) {
    return write_report(nav_state, Status::ERROR, kDiscardedMessage);
  } else if (fresh) {
    return write_report(nav_state, Status::OK, kReceivingMessage);
  }
  return false;
}

bool
CommandGuard::keepalive_due(crom::Time now) const
{
  if (keepalive_period_ <= 0.0) {
    return false;
  }
  if (!last_publish_) {
    return true;
  }
  // Also due if the clock jumped back (e.g. a simulation restarted).
  const double since_publish = (now - *last_publish_).seconds();
  return since_publish < 0.0 || since_publish >= keepalive_period_;
}

void
CommandGuard::reset()
{
  forget_command();
  last_proposal_.reset();
  last_publish_.reset();
  timed_out_ = false;
}

bool
CommandGuard::write_report(NavState & nav_state, std::uint8_t level, const std::string & message)
{
  // Nothing to report until something goes wrong; then, only changes.
  if (!reported_ && level == Status::OK) {
    return false;
  }
  if (reported_ && status_.level == level && status_.message == message) {
    return false;
  }
  reported_ = true;
  status_.level = level;
  status_.message = message;

  if (node_ != nullptr) {
    if (level == Status::OK) {
      node_->info(message);
    } else {
      node_->error(message);
    }
  }

  nav_state.set(kDiagnostic, status_);
  return true;
}

}  // namespace easynav::safety
