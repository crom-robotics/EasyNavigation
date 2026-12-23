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

/// @brief Whether every component of \p t is a finite number.
bool is_finite(const crom::geometry_msgs::msg::Twist & t)
{
  return std::isfinite(t.linear.x) && std::isfinite(t.linear.y) && std::isfinite(t.linear.z) &&
         std::isfinite(t.angular.x) && std::isfinite(t.angular.y) && std::isfinite(t.angular.z);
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
  // Limits first: plugins query them while initializing.
  read_parameters();

  if (!std::isfinite(cmd_timeout_) || cmd_timeout_ <= 0.0) {
    error("Invalid parameter: cmd_timeout = %f (> 0)", cmd_timeout_);
    return false;
  }
  if (!std::isfinite(pose_max_age_) || pose_max_age_ <= 0.0) {
    error("Invalid parameter: pose_max_age = %f (> 0)", pose_max_age_);
    return false;
  }
  if (!std::isfinite(perceptions_max_age_) || perceptions_max_age_ < 0.0) {
    error("Invalid parameter: perceptions_max_age = %f (>= 0, 0: none)", perceptions_max_age_);
    return false;
  }

  vel_pub_.reset();
  vel_pub_stamped_.reset();
  if (use_cmd_vel_stamped_) {
    vel_pub_stamped_.emplace(
      connect_out<crom::geometry_msgs::msg::TwistStamped>("cmd_vel_stamped"));
  } else {
    vel_pub_.emplace(connect_out<crom::geometry_msgs::msg::Twist>("cmd_vel"));
  }

  // The robot was left stopped (see stop_robot()): what is proposed or commanded in the
  // navigation state is of before.
  NavState & nav_state = nav_state_.begin_rt();
  smoother_.reset();
  mux_.reset(nav_state);
  last_smoother_step_.reset();
  last_controller_cmd_.reset();
  if (nav_state.has(kCmdVel)) {
    last_controller_cmd_ = nav_state.get<crom::geometry_msgs::msg::TwistStamped>(kCmdVel);
  }
  held_by_ = nullptr;
  following_controller_ = false;
  last_fresh_.reset();
  last_published_zero_ = false;

  // The limits are asked through it, by plugins that apply deprecated ones while initializing.
  const auto owned = [this](ControllerMethodBase & controller) {
      controller.set_robot_limits_provider(this);
    };
  if (!controller_.configure(owned)) {
    return false;
  }
  // A timeout no longer than the period of the controller would expire every command.
  const double rate = get_rt_frequency();
  if (get_loaded_controller() != "" && std::isfinite(rate) && rate > 0.0 &&
    cmd_timeout_ <= 1.0 / rate)
  {
    error(
      "Invalid parameter: cmd_timeout = %f s must be longer than the period of controller "
      "[%s] (%f s), or every command would time out", cmd_timeout_,
      get_loaded_controller().c_str(), 1.0 / rate);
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
  vel_pub_.reset();
  vel_pub_stamped_.reset();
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
  if (cycle.time_reset()) {last_controller_cmd_.reset();}

  // It computes only with a recent robot pose, and recent perceptions if asked for:
  // meanwhile nobody stands behind its last command (see publish_cmd_vel_rt()).
  const char * const stale = stale_input(nav_state, cycle.now());
  if (stale != held_by_) {
    if (stale != nullptr) {
      warn("The controller does not compute: %s", stale);
    } else {
      info("The controller computes again");
    }
    held_by_ = stale;
  }
  if (held_by_ != nullptr) {return std::nullopt;}

  // The command the plugin left: proposed if it is a new one.
  controller_method->internal_update_rt(cycle, nav_state);
  if (!nav_state.has(kCmdVel)) {return std::nullopt;}
  const auto & cmd = nav_state.get<crom::geometry_msgs::msg::TwistStamped>(kCmdVel);
  // New: another stamp or another value (a plugin may not stamp what it commands).
  if (last_controller_cmd_ && cmd == *last_controller_cmd_) {return std::nullopt;}
  last_controller_cmd_ = cmd;
  velocity_command::propose(nav_state, VelocitySource::CONTROLLER, cmd);
  return cmd;
}

const char *
ControllerNode::stale_input(const NavState & nav_state, crom::Time now) const
{
  if (!nav_state.has(kRobotPose)) {return "it has no robot pose";}
  const crom::Time pose = to_time(
    nav_state.get<crom::nav_msgs::msg::Odometry>(kRobotPose).header.stamp);
  if (now - pose > crom::Duration::from_seconds(pose_max_age_)) {
    return "its robot pose is too old";
  }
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
    // The command that is followed is not cut by the jump: its timeout counts from it.
    if (last_fresh_) {last_fresh_ = now;}
    last_smoother_step_.reset();
  }

  // What was proposed since the last cycle, each once; paused or inhibited, a stop.
  auto selection = mux_.select(nav_state);

  // A command that is not finite never reaches the robot: it is stopped instead.
  if (!is_finite(selection.cmd.twist)) {
    static crom::Throttle rarely(1s);
    if (rarely()) {
      error("A velocity command that is not finite was discarded: stopping");
    }
    selection.cmd.twist = crom::geometry_msgs::msg::Twist();
    selection.smooth = true;
    selection.fresh = true;
    mux_.reset();
  }

  // Whose command the robot follows: a new proposal says it; with none, the last one's.
  if (selection.choice != VelocityMux::Choice::NONE) {
    following_controller_ = selection.choice == VelocityMux::Choice::CONTROLLER;
  }
  // The controller does not compute (its pose or its perceptions are too old): its last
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
  const bool expired = !selection.fresh && last_fresh_ &&
    now - *last_fresh_ > crom::Duration::from_seconds(cmd_timeout_) &&
    !is_zero(selection.cmd.twist);
  if (selection.fresh) {
    last_fresh_ = now;
  }
  if (expired) {
    static crom::Throttle rarely(1s);
    if (rarely()) {
      warn(
        "No velocity command for more than %.2f s: stopping the robot", cmd_timeout_);
    }
    selection.cmd.twist = crom::geometry_msgs::msg::Twist();
    selection.smooth = true;
    mux_.reset();
  }

  const double dt = last_smoother_step_ ?
    std::clamp((now - *last_smoother_step_).seconds(), 0.0, kMaxSmootherStep) : 0.0;
  last_smoother_step_ = now;

  auto cmd = selection.cmd;
  if (selection.smooth) {
    const bool ramping = !smoother_.reached(selection.cmd.twist);
    // Controllers restamp their stop every cycle: a zero at rest is nothing new either
    const bool at_rest = last_published_zero_ && is_zero(selection.cmd.twist);
    if ((!selection.fresh || at_rest) && !ramping) {
      return;  // Nothing new, and the robot is already at the last target.
    }
    cmd.twist = smoother_.step(selection.cmd.twist, dt);
  } else {
    // An emergency override: published as is; the smoother continues from it.
    smoother_.reset(cmd.twist);
  }
  cmd.header.stamp = to_stamp(now);

  publish(cmd);
}

RobotLimits
ControllerNode::get_robot_limits() const
{
  return robot_limits_;
}

bool
ControllerNode::is_robot_limit_configured(const std::string & field) const
{
  return configured_limits_.count(field) > 0;
}

void
ControllerNode::set_robot_limits(const RobotLimits & limits)
{
  robot_limits_ = limits;
  smoother_.set_limits(limits);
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
  cmd_timeout_ = param("cmd_timeout", 0.5).get();
  pose_max_age_ = param("pose_max_age", 0.5).get();
  perceptions_max_age_ = param("perceptions_max_age", 0.0).get();

  configured_limits_ = std::move(configured);
  set_robot_limits(limits);
}

void
ControllerNode::publish(const crom::geometry_msgs::msg::TwistStamped & cmd)
{
  if (vel_pub_stamped_) {
    vel_pub_stamped_->set(cmd);
  }
  if (vel_pub_) {
    vel_pub_->set(cmd.twist);
  }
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
  last_controller_cmd_ = cmd;

  smoother_.reset();
  mux_.reset(nav_state);
  last_fresh_.reset();
  last_smoother_step_.reset();
}
}  // namespace easynav
