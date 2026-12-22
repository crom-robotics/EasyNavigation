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

#include <cstdint>
#include <optional>
#include <set>
#include <string>

#include "crom/geometry_msgs/msg/twist.hpp"
#include "crom/easynav_interfaces/msg/navigation_state.hpp"
#include "crom/geometry_msgs/msg/twist_stamped.hpp"
#include "crom/nav_msgs/msg/odometry.hpp"
#include "crom/sensor_msgs/msg/point_cloud2.hpp"

#include "easynav_controller/VelocityMux.hpp"
#include "easynav_controller/VelocitySmoother.hpp"
#include "easynav_core/ControllerMethodBase.hpp"
#include "easynav_core/Transitions.hpp"
#include "easynav_core/PluginSwitcher.hpp"
#include "easynav_core/RobotLimits.hpp"

namespace easynav
{

/**
 * @class ControllerNode
 * @brief The node of EasyNav that commands the robot: the component "controller_node".
 *
 * It has two stages in the real-time sequence, each a kind of cycles of the component:
 *
 * - "rt": the controller plugin ("controller_types" names it) computes the command, at its
 *   rate ("<name>.rt_freq"). The command it gives (set_command()) is proposed as the command
 *   of the controller.
 * - "cmd_vel": in every real-time cycle, after the recovery system had its say, the command
 *   is selected (VelocityMux: override on "cmd_vel_override" > takeover on
 *   "cmd_vel_takeover" > pause on "navigation_state" > controller), smoothed within the
 *   robot limits (except an override) and published on "cmd_vel" (or "cmd_vel_stamped", see
 *   "use_cmd_vel_stamped"). This is the only place where a velocity command leaves EasyNav.
 *
 * It owns the robot limits ("robot_limits.*"), which the controller plugins ask it for.
 *
 * The robot is never left with a command nobody stands behind: a command that is not finite
 * is not published; the controller only computes with a robot pose at most "pose_max_age"
 * seconds old (a freshness contract on "odometry/filtered", see pose_contract()); if nobody
 * proposes a command for "cmd_timeout" seconds the robot is braked to a stop; and when EasyNav is deactivated or shut down it is braked within its deceleration
 * limits, and the last command published is an exact zero.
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

  /// @brief One real-time cycle of the controller: it computes, and its command is proposed.
  /// @return The command proposed in this cycle: none if the controller gave none, or the
  /// one it gave is not new (same stamp as the last one).
  std::optional<crom::geometry_msgs::msg::TwistStamped> cycle_rt(
    crom::Cycle & cycle);

  /// @brief Proposes \p source's command for the next publish_cmd_vel_rt(): what the node
  /// does with the controller's command and with what arrives on the takeover and override
  /// topics.
  void propose(VelocitySource source, const crom::geometry_msgs::msg::TwistStamped & cmd)
  {
    mux_.propose(source, cmd);
  }

  /// @brief The robot pose the controller stage needs: "odometry/filtered", with a
  /// freshness contract of "pose_max_age" seconds. Declared as an input of the stage, its
  /// cycles are held while the pose is older (no localizer, or a stuck one): nobody proposes a
  /// command, and the robot is braked when "cmd_timeout" passes. `crom why` tells it.
  [[nodiscard]] crom::In<crom::nav_msgs::msg::Odometry> & pose_contract() {return pose_contract_;}

  /// @brief The perceptions the controller stage needs: "perceptions/points", with a freshness
  /// contract of "perceptions_max_age" seconds (0, the default: none). Declared as an input of
  /// the stage, its cycles are held while the perceptions are older: the sensors stopped, or a
  /// required one did (`<sensor>.required` of the sensors), and the robot is braked.
  [[nodiscard]] crom::In<crom::sensor_msgs::msg::PointCloud2> & perceptions_contract()
  {
    return perceptions_contract_;
  }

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

  /// @brief Current robot limits (thread-safe: read from both loops).
  RobotLimits get_robot_limits() const override;

  /// @brief Whether a limit was given in the parameters ("robot_limits.<field>").
  bool is_robot_limit_configured(const std::string & field) const override;

  /// @brief Replaces the robot limits (a plugin applying deprecated parameters).
  void set_robot_limits(const RobotLimits & limits) override;

protected:
  bool on_configure();
  bool on_deactivate();
  bool on_cleanup();
  void on_shutdown();

private:
  void read_parameters();

  // Publishes on the configured topic and remembers what was sent. One thread at a time.
  void publish(const crom::geometry_msgs::msg::TwistStamped & cmd);

  // Brakes the robot within its deceleration limits and ends with an exact zero.
  void stop_robot();

  RobotLimits robot_limits_;
  // Set only in transitions, when no step of any loop runs (CROM D-87): no lock.
  std::set<std::string> configured_limits_;

  bool use_cmd_vel_stamped_ {false};
  // Nobody proposing a command for this long stops the robot (s).
  double cmd_timeout_ {0.5};
  // The oldest robot pose the controller computes with (s).
  double pose_max_age_ {0.5};
  crom::In<crom::nav_msgs::msg::Odometry> pose_contract_;
  double perceptions_max_age_ {0.0};
  crom::In<crom::sensor_msgs::msg::PointCloud2> perceptions_contract_;

  // One of the two, by "use_cmd_vel_stamped". Written by the real-time loop, and by
  // stop_robot() in a transition, when no step of it runs (CROM D-87): one voice, no lock.
  std::optional<crom::Out<crom::geometry_msgs::msg::TwistStamped>> vel_pub_stamped_;
  // What the plugin commands, as it gives it: for people, only while somebody reads it.
  std::optional<crom::Out<crom::geometry_msgs::msg::TwistStamped>> controller_pub_;
  std::optional<crom::Out<crom::geometry_msgs::msg::Twist>> vel_pub_;

  VelocityMux mux_;
  // What else proposes commands, and whether navigation is paused: read in the cycles that
  // publish the command.
  std::optional<crom::In<crom::geometry_msgs::msg::TwistStamped>> takeover_in_;
  std::optional<crom::In<crom::geometry_msgs::msg::TwistStamped>> override_in_;
  std::optional<crom::In<crom::easynav_interfaces::msg::NavigationState>> navigation_in_;
  VelocitySmoother smoother_;
  // When the smoother last stepped, the last command of the controller that was taken as
  // new, and when somebody last proposed a command (time of the domain).
  std::optional<crom::Time> last_smoother_step_;
  std::optional<crom::Time> last_controller_stamp_;

  // When the controller's cycle last ran its step: it does not while its pose is too old
  // (its freshness contract), and then nobody stands behind its last command.
  std::optional<crom::Time> last_controller_step_;
  // Whether the command the robot follows is the controller's.
  bool following_controller_ {false};
  std::optional<crom::Time> last_fresh_;
  bool last_published_zero_ {false};

  PluginSwitcher<easynav::ControllerMethodBase> controller_;
};

}  // namespace easynav

#endif  // EASYNAV_CONTROLLER__CONTROLLERNODE_HPP_
