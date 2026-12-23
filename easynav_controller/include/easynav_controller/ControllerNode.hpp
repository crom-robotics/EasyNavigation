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
/// \brief Declaration of the ControllerNode class, the node that commands the robot.

#ifndef EASYNAV_CONTROLLER__CONTROLLERNODE_HPP_
#define EASYNAV_CONTROLLER__CONTROLLERNODE_HPP_

#include <atomic>
#include <cstdint>
#include <functional>
#include <optional>
#include <set>
#include <string>
#include <utility>

#include "crom/geometry_msgs/msg/twist.hpp"
#include "crom/geometry_msgs/msg/twist_stamped.hpp"

#include "easynav_common/Diagnostics.hpp"
#include "easynav_common/NodeNavState.hpp"
#include "easynav_common/types/NavState.hpp"
#include "easynav_controller/VelocityMux.hpp"
#include "easynav_controller/VelocitySmoother.hpp"
#include "easynav_controller/safety/CommandGuard.hpp"
#include "easynav_core/ControllerMethodBase.hpp"
#include "easynav_core/Transitions.hpp"
#include "easynav_core/PluginSwitcher.hpp"
#include "easynav_core/RobotLimits.hpp"
#include "easynav_core/SafetyChannel.hpp"

namespace easynav
{

/**
 * @class ControllerNode
 * @brief The node of EasyNav that commands the robot: the component "controller_node".
 *
 * It has two stages in the real-time sequence, each a kind of cycles of the component:
 *
 * - "rt": the controller plugin ("controller_types" names it) computes the command, at its
 *   rate ("<name>.rt_freq"), and leaves it in the navigation state as "cmd_vel". A new one
 *   is proposed as the command of the controller (velocity_command::propose).
 * - "cmd_vel": in every real-time cycle, after the recovery system had its say, the command
 *   is selected among the proposals in the navigation state (VelocityMux: protective stop >
 *   motion inhibited > override > takeover > "navigation_paused" > controller), smoothed within the robot
 *   limits (except an override) and published on "cmd_vel" (or "cmd_vel_stamped", see
 *   "use_cmd_vel_stamped"). This is the only place where a velocity command leaves EasyNav.
 *
 * It owns the robot limits ("robot_limits.*"), which the controller plugins ask it for.
 *
 * The robot is never left with a command nobody stands behind (safety::CommandGuard): a
 * proposal that is not finite is discarded, and the next source or the last valid target is
 * followed; if nobody proposes a command for "cmd_timeout" seconds (0: never) the robot is
 * braked to a stop; with "cmd_vel_keepalive_period" the command is said again that often; and
 * what goes wrong is said in "diagnostics.cmd_vel" and on "diagnostics". Besides, the
 * controller only computes with a robot pose ("robot_pose") and, if "perceptions_max_age" is
 * given, with perceptions that recent, and the robot is braked meanwhile; and when EasyNav is
 * deactivated or shut down it is braked within its deceleration limits, and the last command
 * published is an exact zero.
 *
 * What the safety channel imposes ("safety_status", see SafetyChannelState) is applied in
 * every real-time cycle: zero at once during a protective stop, and the robot limits cut down
 * to its safely limited speed.
 *
 * How old the robot pose may be is not its business: the system says it ("safety.max_pose_age",
 * safety::SafetySupervisor), and in safety mode inhibits motion ("inhibit_motion") meanwhile.
 */
class ControllerNode : public crom::Component, public RobotLimitsProvider
{
public:
  /// @brief The name of the cycles that select, smooth and publish the command.
  static constexpr char kCommandCycle[] = "cmd_vel";

  explicit ControllerNode(const NodeArguments & arguments = std::nullopt);

  ControllerNode(const ControllerNode &) = delete;
  ControllerNode & operator=(const ControllerNode &) = delete;

  /// @brief Its code for the transitions of EasyNav's life cycle, which it follows (the
  /// system node leads it): CROM runs it in order, and never during a step.
  bool on_transition(crom::Transition transition);
  ~ControllerNode();

  /// @brief How often the controller computes: "<controller>.rt_freq" (Hz). Known from the
  /// parameters before the plugin is loaded: it is the rate of its stage.
  [[nodiscard]] double get_rt_frequency() const {return controller_.frequency("rt_freq");}

  /// @brief The most often its real-time update runs when new sensor data or a new robot
  /// pose makes it run besides its rate: "<plugin>.rt_max_freq" (Hz); 0: as often as the
  /// real-time loop.
  [[nodiscard]] double get_rt_max_frequency() const {return controller_.most("rt_max_freq");}

  /// @brief The stamp of the latest point perceptions in the navigation state, if any.
  using PerceptionsStamp = std::function<std::optional<crom::Time>(const NavState &)>;

  /// @brief Gives it the navigation state of EasyNav: the system does, before configuring.
  void use_nav_state(const NavState & state) {nav_state_.use(state);}

  /// @brief Its views of the navigation state.
  [[nodiscard]] NodeNavState & nav_state() {return nav_state_;}

  /// @brief Says how the age of the perceptions is known ("perceptions_max_age"). Without
  /// it no perception is known: asked for recent ones, the controller never computes.
  /// Called in real-time cycles: it must not allocate. Set before configuring.
  void set_perceptions_stamp(PerceptionsStamp stamp) {perceptions_stamp_ = std::move(stamp);}

  /// @brief One real-time cycle of the controller: it computes, and its command is proposed.
  /// It does not compute without a robot pose, or while its perceptions are too old.
  /// @return The command proposed in this cycle: none if the controller gave none, or the
  /// one it gave is not new (the same as the last one, stamp and value).
  std::optional<crom::geometry_msgs::msg::TwistStamped> cycle_rt(
    crom::Cycle & cycle);

  /// @brief Why the controller does not compute (an input it needs is missing or too old),
  /// or null if it does.
  [[nodiscard]] const char * held_by() const {return held_by_;}

  /// @brief The alias of the loaded controller plugin, or empty if none.
  [[nodiscard]] std::string get_loaded_controller() const;

  /**
   * @brief Selects, smooths and publishes the velocity command of this real-time cycle.
   *
   * Call it after every producer (the controller and the recovery system) has proposed.
   * Nothing is published when there is nothing new and the robot already is at the last
   * target.
   */
  void publish_cmd_vel_rt(crom::Cycle & cycle);

  /// @brief The robot limits being enforced (thread-safe: read from both loops): the
  /// configured ones, cut down to the safely limited speed of the safety channel, if any.
  RobotLimits get_robot_limits() const override;

  /// @brief Whether a limit was given in the parameters ("robot_limits.<field>").
  bool is_robot_limit_configured(const std::string & field) const override;

  /// @brief Replaces the robot limits (a plugin applying deprecated parameters).
  void set_robot_limits(const RobotLimits & limits) override;

protected:
  bool on_configure();
  bool on_activate();
  bool on_deactivate();
  bool on_cleanup();
  void on_shutdown();

private:
  void read_parameters();

  // Publishes on the configured topic and remembers what was sent. One thread at a time.
  void publish(const crom::geometry_msgs::msg::TwistStamped & cmd);

  // Brakes the robot within its deceleration limits and ends with an exact zero.
  void stop_robot();

  // Applies what the safety channel imposes to the limits enforced.
  void apply_safety_channel(const SafetyChannelState & state);

  // The speeds the safety channel allows now, as a state with nothing else.
  SafetyChannelState safety_limits() const;

  // Which input of the controller is missing or too old at \p now, if any: why, or null.
  const char * stale_input(const NavState & nav_state, crom::Time now) const;

  NodeNavState nav_state_ {"controller_node"};

  RobotLimits robot_limits_;  // As configured.
  // The safely limited speed in force: written by the real-time loop, read by any. Each one
  // is a limit of its own.
  std::atomic<double> safe_linear_vel_ {SafetyChannelState().max_linear_vel};
  std::atomic<double> safe_angular_vel_ {SafetyChannelState().max_angular_vel};
  // Set only in transitions, when no step of any loop runs (CROM D-87): no lock.
  std::set<std::string> configured_limits_;

  bool use_cmd_vel_stamped_ {false};
  // The oldest perceptions the controller computes with (s); 0: whatever their age.
  double perceptions_max_age_ {0.0};
  PerceptionsStamp perceptions_stamp_;
  // Why the controller does not compute, as its last cycle found; null: it does.
  const char * held_by_ {nullptr};

  // One of the two, by "use_cmd_vel_stamped". Written by the real-time loop, and by
  // stop_robot() in a transition, when no step of it runs (CROM D-87): one voice, no lock.
  std::optional<crom::Out<crom::geometry_msgs::msg::TwistStamped>> vel_pub_stamped_;
  std::optional<crom::Out<crom::geometry_msgs::msg::Twist>> vel_pub_;

  VelocityMux mux_;
  VelocitySmoother smoother_;
  // The command timeout, non-finite commands, new controller commands, the keepalive.
  safety::CommandGuard command_guard_;
  // What the guard reports, on "diagnostics" too. Between configure and cleanup.
  std::optional<Diagnostics> diagnostics_;
  // When the smoother last stepped (time of the domain).
  std::optional<crom::Time> last_smoother_step_;

  // Whether the command the robot follows is the controller's.
  bool following_controller_ {false};
  bool last_published_zero_ {false};

  PluginSwitcher<easynav::ControllerMethodBase> controller_;
};

}  // namespace easynav

#endif  // EASYNAV_CONTROLLER__CONTROLLERNODE_HPP_
