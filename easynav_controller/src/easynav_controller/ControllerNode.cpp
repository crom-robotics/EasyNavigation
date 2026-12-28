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

#include <algorithm>
#include <chrono>
#include <cmath>
#include <sstream>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "crom/geometry_msgs/msg/twist_stamped.hpp"

#include "crom/nav_msgs/msg/odometry.hpp"

#include "easynav_common/TFInfo.hpp"
#include "easynav_common/Time.hpp"
#include "easynav_controller/ControllerNode.hpp"
#include "easynav_core/VelocityCommand.hpp"

namespace easynav
{
using namespace std::chrono_literals;

namespace
{
/// @brief Longest time a smoother step may cover (s): after a pause of the RT loop, the ramp
/// resumes from where it was instead of jumping.
constexpr double kMaxSmootherStep = 0.1;
/// @brief Period of the braking ramp on deactivation/shutdown (s).
constexpr double kStopPeriod = 0.02;
/// @brief Extra time allowed for the braking ramp over the theoretical one (s).
constexpr double kStopMargin = 0.2;

// Built once: read in every RT cycle, where no memory may be allocated.
const std::string kCmdVel {"cmd_vel"};  // NOLINT(runtime/string)
const std::string kRobotPose {"robot_pose"};  // NOLINT(runtime/string)
const std::string kSafetyStatus {kSafetyStatusKey};  // NOLINT(runtime/string)

/// @brief A twist as the dump of the navigation state shows it.
void print(std::ostream & out, const crom::geometry_msgs::msg::Twist & twist)
{
  out << "Twist with (" << twist.linear.x << ", " << twist.linear.y << ", " << twist.linear.z <<
    ") (" << twist.angular.x << ", " << twist.angular.y << ", " << twist.angular.z << ")";
}

/// @brief Whether every component of \p t is exactly zero.
bool is_zero(const crom::geometry_msgs::msg::Twist & t)
{
  return t.linear.x == 0.0 && t.linear.y == 0.0 && t.linear.z == 0.0 && t.angular.x == 0.0 &&
         t.angular.y == 0.0 && t.angular.z == 0.0;
}

/// @brief "robot_limits.*" fields and their RobotLimits member.
std::vector<std::pair<std::string, double RobotLimits::*>> limit_fields()
{
  return {
    {"max_linear_vel", &RobotLimits::max_linear_vel},
    {"min_linear_vel", &RobotLimits::min_linear_vel},
    {"max_angular_vel", &RobotLimits::max_angular_vel},
    {"max_linear_acc", &RobotLimits::max_linear_acc},
    {"max_linear_decel", &RobotLimits::max_linear_decel},
    {"max_angular_acc", &RobotLimits::max_angular_acc},
    {"max_angular_decel", &RobotLimits::max_angular_decel},
    {"max_lateral_vel", &RobotLimits::max_lateral_vel},
    {"max_lateral_acc", &RobotLimits::max_lateral_acc},
    {"max_lateral_decel", &RobotLimits::max_lateral_decel},
    {"max_vertical_vel", &RobotLimits::max_vertical_vel},
    {"max_vertical_acc", &RobotLimits::max_vertical_acc},
    {"max_vertical_decel", &RobotLimits::max_vertical_decel},
    {"min_turning_radius", &RobotLimits::min_turning_radius},
  };
}
}  // namespace

ControllerNode::ControllerNode(const NodeArguments & arguments)
: crom::Component(make_component("controller_node", arguments)),
  controller_(*this, "easynav_core", "easynav::ControllerMethodBase", "controller_types")
{
  NavState::register_printer<crom::geometry_msgs::msg::TwistStamped>(
    [](const crom::geometry_msgs::msg::TwistStamped & twist) {
      std::ostringstream ret;
      ret << "{ " << to_time(twist.header.stamp).seconds() << "} ";
      print(ret, twist.twist);
      return ret.str();
    });
  // "cmd_vel.proposal.<source>": its number is in "<key>.taken" once the mux took it.
  NavState::register_printer<VelocityProposal>(
    [](const VelocityProposal & proposal) {
      std::ostringstream ret;
      ret << "{ " << to_time(proposal.cmd.header.stamp).seconds() << "} #" << proposal.number <<
        " ";
      print(ret, proposal.cmd.twist);
      return ret.str();
    });
  NavState::register_printer<std::uint64_t>(
    [](const std::uint64_t & number) {return std::to_string(number);});

  command_guard_.declare_parameters(*this);
  read_parameters();
}

ControllerNode::~ControllerNode()
{
  controller_.release();
}

bool
ControllerNode::on_transition(crom::Transition transition)
{
  switch (transition) {
    case crom::Transition::Configure:
      return configure_or_undo([this] {return on_configure();}, [this] {on_cleanup();});
    case crom::Transition::Activate: return on_activate();
    case crom::Transition::Deactivate: return on_deactivate();
    case crom::Transition::Cleanup: return on_cleanup();
    // The error processing of ROS 2 (a fault): what was configured goes, as a cleanup.
    case crom::Transition::Error: return on_deactivate() && on_cleanup();
    case crom::Transition::Shutdown:
      on_shutdown();
      return true;
  }
  return false;
}

bool
ControllerNode::on_configure()
{
  // Limits first: plugins query them while initializing. The configured ones, until the
  // real-time cycle applies the safety channel's state.
  apply_safety_channel(SafetyChannelState());
  read_parameters();

  if (!command_guard_.configure(*this)) {
    return false;
  }
  // Its keys, made before anything runs: the command of the controller (of any plugin), what
  // it proposes and takes of every source, and what the guard says.
  {
    NavState & nav_state = nav_state_.main();
    nav_state.declare<crom::geometry_msgs::msg::TwistStamped>(kCmdVel);
    velocity_command::declare_proposals(nav_state, VelocitySource::CONTROLLER);
    velocity_command::declare_taker(nav_state);
    safety::CommandGuard::declare(nav_state);
  }
  // It was the controller's once: said, so that nobody counts on a check that is not made.
  if (param_given("pose_max_age")) {
    error(
      "Invalid parameter: controller_node.pose_max_age (it is system_node.safety.max_pose_age "
      "now)");
    return false;
  }
  if (!std::isfinite(perceptions_max_age_) || perceptions_max_age_ < 0.0) {
    error("Invalid parameter: perceptions_max_age = %f (>= 0, 0: none)", perceptions_max_age_);
    return false;
  }

  vel_pub_ = {};
  vel_pub_stamped_ = {};
  if (use_cmd_vel_stamped_) {
    vel_pub_stamped_ =
      connect_out<crom::geometry_msgs::msg::TwistStamped>(
        "cmd_vel_stamped", command_guard_.options());
  } else {
    vel_pub_ =
      connect_out<crom::geometry_msgs::msg::Twist>("cmd_vel", command_guard_.options());
  }
  diagnostics_.emplace(*this);

  // The robot was left stopped (see stop_robot()): what is proposed or commanded in the
  // navigation state is of before.
  NavState & nav_state = nav_state_.begin_rt();
  smoother_.reset();
  mux_.reset(nav_state);
  last_smoother_step_.reset();
  if (nav_state.has(kCmdVel)) {
    // Not a new command of the controller.
    (void)command_guard_.is_new(nav_state.get<crom::geometry_msgs::msg::TwistStamped>(kCmdVel));
  }
  held_by_ = nullptr;
  following_controller_ = false;
  last_published_zero_ = false;

  // The limits are asked through it, by plugins that apply deprecated ones while initializing.
  const auto owned = [this](ControllerMethodBase & controller) {
      controller.set_robot_limits_provider(this);
    };
  if (!controller_.configure(nav_state_.main(), owned)) {
    return false;
  }
  // A timeout no longer than the period of the controller would expire every command.
  const double rate = get_rt_frequency();
  if (get_loaded_controller() != "" && std::isfinite(rate) && rate > 0.0 &&
    !command_guard_.check_controller_period(1.0 / rate, get_loaded_controller()))
  {
    return false;
  }
  // After the plugin: it may apply deprecated limits of its own.
  const auto invalid = invalid_robot_limits(get_robot_limits());
  if (!invalid.empty()) {
    error("Invalid robot limits: %s", invalid.c_str());
    controller_.release();
    return false;
  }
  return true;
}

bool
ControllerNode::on_activate()
{
  // What was proposed while it was not active has nobody behind it any more.
  mux_.reset(nav_state_.begin_rt());
  controller_.reset_rate_monitors();  // The time inactive is not slowness.
  return true;
}

bool
ControllerNode::on_deactivate()
{
  // No real-time cycle runs outside Active, and drivers usually keep executing the last
  // command.
  stop_robot();
  return true;
}

bool
ControllerNode::on_cleanup()
{
  controller_.release();
  vel_pub_ = {};
  vel_pub_stamped_ = {};
  diagnostics_.reset();
  return true;
}

void
ControllerNode::on_shutdown()
{
  // Also when shut down straight from Active (e.g. Ctrl+C), without deactivating.
  stop_robot();
  on_cleanup();
}

std::optional<crom::geometry_msgs::msg::TwistStamped>
ControllerNode::cycle_rt(crom::Cycle & cycle)
{
  NavState & nav_state = nav_state_.begin_rt();
  // get() returns a copy, so the plugin stays alive for this call even if
  // it is released meanwhile.
  auto controller_method = controller_.get();
  if (controller_method == nullptr) {return std::nullopt;}
  // The time started again (a simulator, a recording): the last command is of another time.
  if (cycle.time_reset()) {command_guard_.forget_command();}

  // It computes only with a robot pose, and with recent perceptions if asked for: meanwhile
  // nobody stands behind its last command (see publish_cmd_vel_rt()).
  const char * const stale = stale_input(nav_state, cycle.now());
  if (stale != held_by_) {
    if (stale != nullptr) {
      warn("The controller does not compute: %s", stale);
    } else {
      info("The controller computes again");
      controller_method->reset_rate_monitors();  // It was not asked to run meanwhile.
    }
    held_by_ = stale;
  }
  if (held_by_ != nullptr) {return std::nullopt;}

  // The command the plugin left: proposed if it is a new one.
  controller_method->internal_update_rt(cycle, nav_state);
  if (!nav_state.has(kCmdVel)) {return std::nullopt;}
  const auto & cmd = nav_state.get<crom::geometry_msgs::msg::TwistStamped>(kCmdVel);
  // New: another stamp or another value (a plugin may not stamp what it commands).
  if (!command_guard_.is_new(cmd)) {return std::nullopt;}
  velocity_command::propose(nav_state, VelocitySource::CONTROLLER, cmd);
  return cmd;
}

const char *
ControllerNode::stale_input(const NavState & nav_state, crom::Time now) const
{
  if (!nav_state.has(kRobotPose)) {return "it has no robot pose";}
  if (perceptions_max_age_ > 0.0) {
    const auto perceptions = perceptions_stamp_ ? perceptions_stamp_(nav_state) : std::nullopt;
    if (!perceptions) {return "it has no perceptions";}
    if (now - *perceptions > crom::Duration::from_seconds(perceptions_max_age_)) {
      return "its perceptions are too old";
    }
  }
  return nullptr;
}

std::string
ControllerNode::get_loaded_controller() const
{
  const auto types = controller_.loaded_types();
  return types.empty() ? "" : types.front();
}

void
ControllerNode::publish_cmd_vel_rt(crom::Cycle & cycle)
{
  NavState & nav_state = nav_state_.begin_rt();
  const crom::Time now = cycle.now();
  // The time started again: what was timed by the time before (both cycles of the rt loop,
  // one thread) is of another time.
  if (cycle.time_reset()) {
    command_guard_.time_reset(now);
    last_smoother_step_.reset();
  }

  if (nav_state.has(kSafetyStatus)) {
    apply_safety_channel(nav_state.get<SafetyChannelState>(kSafetyStatus));
  }

  // A proposal that is not finite is as none: the next source, or the last valid target.
  const bool discarded = command_guard_.discard_non_finite(nav_state);
  // What was proposed since the last cycle, each once; paused, inhibited or stopped by the
  // safety channel, a stop.
  auto selection = mux_.select(nav_state);

  // Whose command the robot follows: a new proposal says it; with none, the last one's.
  if (selection.choice != VelocityMux::Choice::NONE) {
    following_controller_ = selection.choice == VelocityMux::Choice::CONTROLLER;
  }
  // The controller does not compute (no pose, or its perceptions are too old): its last
  // command has nobody behind it any more, and the robot is braked now, not after cmd_timeout.
  const bool held = following_controller_ && !selection.fresh && held_by_ != nullptr &&
    !is_zero(selection.cmd.twist);
  if (held) {
    static crom::Throttle rarely(1s);
    if (rarely()) {
      warn("The controller is held (%s): stopping the robot", held_by_);
    }
    selection.cmd.twist = crom::geometry_msgs::msg::Twist();
    selection.smooth = true;
    selection.fresh = true;
    mux_.reset();
    following_controller_ = false;
  }

  // Nobody stands behind a command that nobody renews: the robot is braked.
  selection = command_guard_.supervise(selection, now);
  // (The stop of a held controller is not somebody commanding again.)
  if (command_guard_.report(nav_state, discarded, selection.fresh && !held) && diagnostics_) {
    diagnostics_->report(*command_guard_.status());
    diagnostics_->publish(now);
  }

  const double dt = last_smoother_step_ ?
    std::clamp((now - *last_smoother_step_).seconds(), 0.0, kMaxSmootherStep) : 0.0;
  last_smoother_step_ = now;

  auto cmd = selection.cmd;
  if (selection.choice == VelocityMux::Choice::SAFETY_STOP) {
    smoother_.reset();  // The safety channel stops the robot: no ramp from what it was sent.
  }
  if (selection.smooth) {
    const bool ramping = !smoother_.reached(selection.cmd.twist);
    // Controllers restamp their stop every cycle: a zero at rest is nothing new either
    const bool at_rest = last_published_zero_ && is_zero(selection.cmd.twist);
    if ((!selection.fresh || at_rest) && !ramping && !command_guard_.keepalive_due(now)) {
      return;  // Nothing new, and the robot is already at the last target.
    }
    cmd.twist = smoother_.step(selection.cmd.twist, dt);
  } else {
    // An emergency override: at once, not smoothed, but never faster than the safety channel
    // allows; the smoother continues from it.
    cmd.twist = limited_by(cmd.twist, safety_limits());
    smoother_.reset(cmd.twist);
  }
  cmd.header.stamp = to_stamp(now);

  publish(cmd);
}

RobotLimits
ControllerNode::get_robot_limits() const
{
  return limited_by(robot_limits_, safety_limits());
}

SafetyChannelState
ControllerNode::safety_limits() const
{
  SafetyChannelState channel;
  channel.max_linear_vel = safe_linear_vel_;
  channel.max_angular_vel = safe_angular_vel_;
  return channel;
}

bool
ControllerNode::is_robot_limit_configured(const std::string & field) const
{
  return configured_limits_.count(field) > 0;
}

void
ControllerNode::set_robot_limits(const RobotLimits & limits)
{
  // A plugin gives back what it was told, with its own changes: a limit still as the safety
  // channel cuts it is not a new one, or it would stay cut once the channel lifts it.
  const RobotLimits enforced = get_robot_limits();
  const RobotLimits configured = robot_limits_;
  robot_limits_ = limits;
  for (const auto limit : {&RobotLimits::max_linear_vel, &RobotLimits::min_linear_vel,
      &RobotLimits::max_lateral_vel, &RobotLimits::max_vertical_vel,
      &RobotLimits::max_angular_vel})
  {
    if (limits.*limit == enforced.*limit) {
      robot_limits_.*limit = configured.*limit;
    }
  }
  smoother_.set_limits(get_robot_limits());
}

void
ControllerNode::apply_safety_channel(const SafetyChannelState & state)
{
  if (safe_linear_vel_ == state.max_linear_vel && safe_angular_vel_ == state.max_angular_vel) {
    return;
  }
  safe_linear_vel_ = state.max_linear_vel;
  safe_angular_vel_ = state.max_angular_vel;
  // A lower limit is reached with the deceleration limits.
  smoother_.set_limits(get_robot_limits());
}

void
ControllerNode::read_parameters()
{
  const RobotLimits defaults;
  RobotLimits limits;
  std::set<std::string> configured;
  for (const auto & [field, member] : limit_fields()) {
    const auto name = "robot_limits." + field;
    limits.*member = param(name, defaults.*member).get();
    // Explicitly configured: in the parameters, or changed while running.
    if (param_given(name) || limits.*member != defaults.*member) {
      configured.insert(field);
    }
  }
  default_lateral_limits(
    limits, [&configured](const std::string & field) {return configured.count(field) > 0;});

  use_cmd_vel_stamped_ = param("use_cmd_vel_stamped", false).get();
  perceptions_max_age_ = param("perceptions_max_age", 0.0).get();

  configured_limits_ = std::move(configured);
  set_robot_limits(limits);
}

void
ControllerNode::publish(const crom::geometry_msgs::msg::TwistStamped & cmd)
{
  if (vel_pub_stamped_) {
    vel_pub_stamped_.set(cmd);
  }
  if (vel_pub_) {
    vel_pub_.set(cmd.twist);
  }
  command_guard_.published(to_time(cmd.header.stamp));
  last_published_zero_ = is_zero(cmd.twist);
}

void
ControllerNode::stop_robot()
{
  // Only in transitions: no step of the real-time loop runs meanwhile (CROM D-87), so the
  // robot has one voice.
  if (!vel_pub_ && !vel_pub_stamped_) {
    return;  // Never configured: nothing was commanded.
  }

  crom::geometry_msgs::msg::TwistStamped cmd;
  cmd.header.frame_id = get_tf_info().robot_frame;

  // Brake within the deceleration limits, so the robot does not stop dead (invalid limits,
  // as after a failed configure, give no ramp)...
  if (invalid_robot_limits(get_robot_limits()).empty()) {
    const auto deadline = std::chrono::steady_clock::now() +
      std::chrono::duration<double>(smoother_.time_to_stop() + kStopMargin);
    while (!smoother_.reached(crom::geometry_msgs::msg::Twist()) &&
      std::chrono::steady_clock::now() < deadline)
    {
      cmd.header.stamp = to_stamp(now());
      cmd.twist = smoother_.step(crom::geometry_msgs::msg::Twist(), kStopPeriod);
      publish(cmd);
      std::this_thread::sleep_for(std::chrono::duration<double>(kStopPeriod));
    }
  }

  // ...and whatever happened, the last command sent is an exact zero.
  cmd.header.stamp = to_stamp(now());
  cmd.twist = crom::geometry_msgs::msg::Twist();
  publish(cmd);

  // The same in the navigation state: nothing proposed is left to follow, and the command
  // there is the stop, which is not a new one of the controller.
  NavState & nav_state = nav_state_.begin_rt();
  nav_state.set(kCmdVel, cmd);

  smoother_.reset();
  mux_.reset(nav_state);
  command_guard_.stopped(cmd);  // Not a new command of the controller.
  last_smoother_step_.reset();
}
}  // namespace easynav
