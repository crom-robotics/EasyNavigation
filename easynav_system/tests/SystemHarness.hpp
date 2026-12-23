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
/// \brief What the tests of the system share: EasyNav with a plugin of each kind, running as
/// system_main runs it, and what a test does to it from outside.

#ifndef EASYNAV_SYSTEM__TESTS__SYSTEMHARNESS_HPP_
#define EASYNAV_SYSTEM__TESTS__SYSTEMHARNESS_HPP_

#include <sys/resource.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <initializer_list>
#include <map>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "gtest/gtest.h"

#include "crom/diagnostic_msgs/msg/diagnostic_status.hpp"
#include "crom/easynav_interfaces/msg/safety_status.hpp"
#include "crom/geometry_msgs/msg/pose_stamped.hpp"
#include "crom/geometry_msgs/msg/twist.hpp"
#include "crom/geometry_msgs/msg/twist_stamped.hpp"
#include "crom/nav_msgs/msg/odometry.hpp"

#include "easynav_common/RobotGeometry.hpp"
#include "easynav_common/TFInfo.hpp"
#include "easynav_common/Time.hpp"
#include "easynav_common/testing/Domain.hpp"
#include "easynav_common/testing/LogCapture.hpp"
#include "easynav_common/types/NavState.hpp"
#include "easynav_system/GoalManagerClient.hpp"
#include "easynav_system/RealTime.hpp"
#include "easynav_system/SystemNode.hpp"

namespace easynav_system_tests
{

using easynav::NavState;
using easynav::SystemNode;
using easynav::testing::Parameters;
using Client = easynav::GoalManagerClient;
using Mission = easynav::GoalManager::State;
using DiagnosticStatus = crom::diagnostic_msgs::msg::DiagnosticStatus;
using Odometry = crom::nav_msgs::msg::Odometry;
using PoseStamped = crom::geometry_msgs::msg::PoseStamped;
using Twist = crom::geometry_msgs::msg::Twist;
using TwistStamped = crom::geometry_msgs::msg::TwistStamped;
using SafetyStatus = crom::easynav_interfaces::msg::SafetyStatus;

/// Which plugins EasyNav is made with.
enum class Plugins
{
  DUMMY,  ///< The Dummy one of every kind: they leave nothing in the navigation state.
  TEST,   ///< Those of TestPlugins.cpp: they do what the test asks, and say what they found.
};

/// The command line of EasyNav with a plugin of each kind (named "dummy"), its three loops
/// at 100 Hz without asking for real time, and these parameters of single nodes
/// ("node:name:=value").
inline std::vector<std::string> arguments(
  const std::vector<std::string> & of_nodes = {}, Plugins plugins = Plugins::DUMMY)
{
  const std::vector<std::string> one {"dummy"};
  auto all = Parameters().set("rt_freq", 100.0).set("freq", 100.0).set("slow_freq", 100.0)
    .set("use_real_time", false).set("controller_types", one).set("localizer_types", one)
    .set("planner_types", one).set("map_types", one).arguments();
  std::vector<std::string> each;
  if (plugins == Plugins::DUMMY) {
    each = {
      "controller_node:dummy.plugin:=easynav_controller/DummyController",
      "localizer_node:dummy.plugin:=easynav_localizer/DummyLocalizer",
      "planner_node:dummy.plugin:=easynav_planner/DummyPlanner",
      "maps_manager_node:dummy.plugin:=easynav_maps_manager/DummyMapsManager"};
  } else {
    each = {
      "controller_node:dummy.plugin:=easynav_system_tests/Controller",
      "localizer_node:dummy.plugin:=easynav_system_tests/Localizer",
      "planner_node:dummy.plugin:=easynav_system_tests/Planner",
      "maps_manager_node:dummy.plugin:=easynav_system_tests/MapsManager",
      "recovery_node:recovery_manager.plugin:=easynav_system_tests/RecoveryManager"};
  }
  each.insert(each.end(), of_nodes.begin(), of_nodes.end());
  for (const auto & parameter : each) {
    all.push_back("-p");
    all.push_back(parameter);
  }
  return all;
}

/// Limits high enough for the velocity smoother not to get in the way: for the tests of what
/// is commanded, not of how it ramps.
inline std::vector<std::string> no_ramps(std::vector<std::string> of_nodes = {})
{
  for (const std::string limit : {"max_linear_vel:=10.0", "min_linear_vel:=-10.0",
      "max_angular_vel:=10.0", "max_linear_acc:=1000.0", "max_linear_decel:=1000.0",
      "max_angular_acc:=1000.0", "max_angular_decel:=1000.0"})
  {
    of_nodes.push_back("controller_node:robot_limits." + limit);
  }
  return of_nodes;
}

/// A check of the system of the robot that EasyNav passes.
inline easynav::SystemCheck fits()
{
  return [](const std::string &, const std::string &) {
           return easynav::SystemCheckResult{true, "fine"};
         };
}

/// A valid safety mode configuration of EasyNav, plus `extra` (which wins). The robot only
/// moves with a SafetyChannel that lets it.
inline std::vector<std::string> safe(std::vector<std::string> extra = {})
{
  std::vector<std::string> args {
    "system_node:safety.mode:=true",
    "system_node:safety.plc_limits.max_linear_vel:=1.0",
    "system_node:safety.plc_limits.max_angular_vel:=2.0",
    "controller_node:cmd_vel_keepalive_period:=0.1",
    "system_node:safety.heartbeat.period:=0.1",
    "system_node:safety.status.timeout:=0.5",
    "system_node:safety.system_file:=robot.system.yaml",
    "system_node:use_real_time:=true",
  };
  args.insert(args.end(), extra.begin(), extra.end());
  return args;
}

/// The Faulty plugin of `kind` ("controller", "localizer", "planner" or "maps_manager") in
/// place of the Dummy one: it fails with `fault` after `fault_after` updates. Plus `more`
/// parameters of the plugin ("name:=value").
inline std::vector<std::string> faulty(
  const std::string & kind, const std::string & fault, int fault_after = 0,
  const std::vector<std::string> & more = {})
{
  static const std::map<std::string, std::string> plugins {
    {"controller", "easynav_controller/FaultyController"},
    {"localizer", "easynav_localizer/FaultyLocalizer"},
    {"planner", "easynav_planner/FaultyPlanner"},
    {"maps_manager", "easynav_maps_manager/FaultyMapsManager"}};
  const std::string prefix = kind + "_node:dummy.";
  // (The fault quoted: nan alone would be read as a number.)
  std::vector<std::string> parameters {
    prefix + "plugin:=" + plugins.at(kind), prefix + "fault:=\"" + fault + "\"",
    prefix + "fault_after:=" + std::to_string(fault_after)};
  for (const auto & parameter : more) {
    parameters.push_back(prefix + parameter);
  }
  return parameters;
}

/// Several lists of parameters as one, in order: of a parameter given twice, the last wins.
inline std::vector<std::string> together(
  std::initializer_list<std::vector<std::string>> lists)
{
  std::vector<std::string> all;
  for (const auto & list : lists) {
    all.insert(all.end(), list.begin(), list.end());
  }
  return all;
}

/// Whether this process may run in real time as CROM gives it (with the memory locked): the
/// safety mode needs it.
inline bool real_time()
{
  return easynav::check_real_time_priority(easynav::kRealTimePriority).empty() &&
         easynav::check_memory_lock().empty();
}

/// A soft limit of the process lowered for a scope (always allowed), then as it was.
class SoftLimit
{
public:
  SoftLimit(int resource, rlim_t value)
  : resource_(static_cast<__rlimit_resource_t>(resource))
  {
    getrlimit(resource_, &original_);
    rlimit lowered = original_;
    lowered.rlim_cur = value;
    setrlimit(resource_, &lowered);
  }
  ~SoftLimit() {setrlimit(resource_, &original_);}

  SoftLimit(const SoftLimit &) = delete;
  SoftLimit & operator=(const SoftLimit &) = delete;

private:
  __rlimit_resource_t resource_;
  rlimit original_ {};
};

/// Waits until `done()`, looking every two milliseconds, for at most `timeout`.
inline bool until(
  const std::function<bool()> & done,
  std::chrono::milliseconds timeout = std::chrono::seconds(10))
{
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  while (!done()) {
    if (std::chrono::steady_clock::now() >= deadline) {
      return done();
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }
  return true;
}

/// A pose of the robot at (x, y), for "test.robot_pose".
inline Odometry robot_at(double x, double y = 0.0)
{
  Odometry odom;
  odom.header.frame_id = "map";
  odom.pose.pose.position.x = x;
  odom.pose.pose.position.y = y;
  odom.pose.pose.orientation.w = 1.0;
  return odom;
}

/// A goal at (x, 0) in the map.
inline PoseStamped goal_at(double x)
{
  PoseStamped goal;
  goal.header.frame_id = "map";
  goal.pose.position.x = x;
  goal.pose.orientation.w = 1.0;
  return goal;
}

/// A command (linear, angular), for "test.command".
inline TwistStamped command(double linear, double angular = 0.0)
{
  TwistStamped cmd;
  cmd.twist.linear.x = linear;
  cmd.twist.angular.z = angular;
  return cmd;
}

/// An input that keeps every message, for a test to drain.
inline crom::Options events(std::uint32_t history = 1000)
{
  crom::Options options;
  options.history = history;
  return options;
}

/// A brake nobody renews ends within the smoother's tolerance of the stop, not at an exact zero.
constexpr double kAtRest = 1e-6;

/// What a test asks of a command.
using TwistCheck = std::function<bool (const Twist &)>;

/// Whether `twist` goes straight at `linear` m/s (and turns at `angular` rad/s).
inline TwistCheck moving_at(double linear, double angular = 0.0)
{
  return [linear, angular](const Twist & twist) {
           return std::abs(twist.linear.x - linear) < 1e-9 &&
                  std::abs(twist.angular.z - angular) < 1e-9;
         };
}

/// Whether `twist` is an exact stop.
inline bool stopped(const Twist & twist) {return twist == Twist();}

/// Whether `twist` is a stop within kAtRest.
inline bool at_rest(const Twist & twist)
{
  for (const double v : {twist.linear.x, twist.linear.y, twist.linear.z, twist.angular.x,
      twist.angular.y, twist.angular.z})
  {
    if (!(std::abs(v) <= kAtRest)) {return false;}
  }
  return true;
}

/// A robot that keeps the commands EasyNav sends it on "cmd_vel_stamped" (its controller is to
/// be given use_cmd_vel_stamped), and knows the one in force. EasyNav keeps only the latest
/// command for its readers: the robot has those it found each time it listened.
class CommandedRobot
{
public:
  CommandedRobot()
  : node_("robot", "/", Parameters().arguments()),
    cmd_vel_(node_.connect_in<TwistStamped>("/cmd_vel_stamped", events(8000))),
    in_force_(node_.connect_in<TwistStamped>("/cmd_vel_stamped"))
  {
  }

  /// Takes what arrived since the last time: the commands so far, in order.
  const std::vector<TwistStamped> & listen()
  {
    cmd_vel_.drain(
      [this](const TwistStamped & cmd, const crom::SampleInfo &) {sent_.push_back(cmd);});
    return sent_;
  }

  /// Listens until the last command it was sent is as `wanted` says: whether one was.
  [[nodiscard]] bool is_sent(
    const TwistCheck & wanted,
    std::chrono::milliseconds timeout = std::chrono::seconds(10))
  {
    return until([&] {return !listen().empty() && wanted(sent_.back().twist);}, timeout);
  }

  /// Listens for `duration`, every two milliseconds: the commands so far.
  const std::vector<TwistStamped> & listen_for(std::chrono::milliseconds duration)
  {
    const auto end = std::chrono::steady_clock::now() + duration;
    while (std::chrono::steady_clock::now() < end) {
      listen();
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    return listen();
  }

  /// The commands so far, as of the last time it listened.
  [[nodiscard]] const std::vector<TwistStamped> & sent() const {return sent_;}

  /// The command in force now: none before the first, or once it is no longer good (see
  /// "cmd_vel_keepalive_period").
  [[nodiscard]] const TwistStamped * in_force() {return in_force_.get();}

private:
  crom::Component node_;
  crom::In<TwistStamped> cmd_vel_;
  crom::In<TwistStamped> in_force_;
  std::vector<TwistStamped> sent_;
};

/// The state of a safety channel in the field "warehouse": a protective stop or not, and a
/// safely limited speed if there is one (linear and angular).
inline SafetyStatus channel_status(
  bool protective_stop, std::optional<double> speed_limit = std::nullopt)
{
  SafetyStatus status;
  status.protective_stop = protective_stop;
  status.speed_limited = speed_limit.has_value();
  status.max_linear_vel = speed_limit.value_or(0.0);
  status.max_angular_vel = speed_limit.value_or(0.0);
  status.active_field = "warehouse";
  return status;
}

/// The safety channel (a safety PLC, a scanner...) of a robot: it says its state every 10 ms,
/// from a thread of its own, as a device does; none at first, unless one is given.
class SafetyChannel
{
public:
  explicit SafetyChannel(
    std::optional<SafetyStatus> status = std::nullopt, const crom::Options & options = {},
    const std::string & device = "safety_channel")
  : node_(device, "/", Parameters().arguments()),
    out_(node_.connect_out<SafetyStatus>("/easynav_safety_status", options)),
    status_(std::move(status)), thread_([this] {publish();})
  {
  }

  ~SafetyChannel()
  {
    ended_ = true;
    thread_.join();
  }

  SafetyChannel(const SafetyChannel &) = delete;
  SafetyChannel & operator=(const SafetyChannel &) = delete;

  /// From now on this is its state: said at once.
  void say(const SafetyStatus & status)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    status_ = status;
    send();
  }

  /// It says nothing more.
  void silence()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    status_.reset();
  }

private:
  void send()
  {
    status_->header.stamp = easynav::to_stamp(crom::now());
    out_.set(*status_);
  }

  void publish()
  {
    while (!ended_) {
      {
        std::lock_guard<std::mutex> lock(mutex_);
        if (status_) {send();}
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
  }

  crom::Component node_;
  crom::Out<SafetyStatus> out_;
  std::mutex mutex_;
  std::optional<SafetyStatus> status_;
  std::atomic<bool> ended_ {false};
  std::thread thread_;
};

/// EasyNav running in a thread of its own, as system_main runs it, and an operator that
/// takes it through its life cycle from outside (what `crom lifecycle set` does).
class Running
{
public:
  using State = crom::State;

  /// @param max_cycles The cycles of the main loop it runs for; none: until end().
  explicit Running(SystemNode & system, std::optional<std::uint64_t> max_cycles = std::nullopt)
  : system_(system),
    name_((system.node_namespace() == "/" ? "" : system.node_namespace()) + "/system_node"),
    operator_("operator", "/", Parameters().arguments()), manager_(operator_.manager()),
    // In safety mode, as if it fitted in the system of a robot (see system_check_tests.cpp).
    thread_([this, max_cycles] {
        system_.set_system_check(fits());
        result_ = system_.run(max_cycles);
      })
  {
  }

  ~Running()
  {
    if (thread_.joinable()) {
      end();
    }
  }

  Running(const Running &) = delete;
  Running & operator=(const Running &) = delete;

  /// Waits until EasyNav is in `wanted`.
  [[nodiscard]] bool wait_for(State wanted)
  {
    return until([&] {return system_.state() == wanted;});
  }

  /// Takes EasyNav through `transition`, from outside. Its cycles take requests a moment
  /// after it says it is active: asked again meanwhile.
  [[nodiscard]] bool ask(crom::Transition transition)
  {
    auto outcome = manager_.transition(name_, transition).wait(std::chrono::seconds(10));
    for (int i = 0; i < 100 && !outcome.done; ++i) {
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
      outcome = manager_.transition(name_, transition).wait(std::chrono::seconds(10));
    }
    why_ = outcome.why;
    return outcome.done;
  }

  /// Why the last transition asked was not made.
  [[nodiscard]] const std::string & why() const {return why_;}

  /// Sets a parameter of a node from outside (what `crom param set` does).
  [[nodiscard]] bool set_parameter(const std::string & node, const crom::ParamSetting & setting)
  {
    const auto outcome = manager_.set_parameters(node, {setting}).wait(std::chrono::seconds(10));
    why_ = outcome.why;
    return outcome.done;
  }

  /// Active -> inactive -> unconfigured -> inactive -> active, its loops alive.
  [[nodiscard]] bool reconfigure()
  {
    return ask(crom::Transition::Deactivate) && ask(crom::Transition::Cleanup) &&
           ask(crom::Transition::Configure) && ask(crom::Transition::Activate);
  }

  /// Shuts EasyNav down from outside and waits for the run to end: how it ended.
  SystemNode::Result end()
  {
    if (thread_.joinable()) {
      // (Asked again while it does not take it: between two runs of its loops, when it is
      // reconfigured, nobody listens.) A run that will not end is ended anyway, and says so.
      if (system_.state() != State::Finalized && !ask(crom::Transition::Shutdown)) {
        system_.request_shutdown("the test could not shut EasyNav down: " + why_);
      }
      thread_.join();
    }
    return result_;
  }

  /// Waits for a run that ends by itself: how it ended.
  SystemNode::Result join()
  {
    if (thread_.joinable()) {
      thread_.join();
    }
    return result_;
  }

private:
  SystemNode & system_;
  std::string name_;
  crom::Component operator_;
  crom::Manager manager_;
  SystemNode::Result result_;
  std::string why_;
  std::thread thread_;
};

/// A client of the navigation, as an application has it, in a component of its own.
class Navigator
{
public:
  Navigator()
  : node_("navigator", "/", Parameters().arguments()), client_(node_)
  {
  }

  /// Looks at what arrived, and then at the state of the client.
  Client::State state()
  {
    client_.update();
    return client_.get_state();
  }

  /// Waits until the client is in `wanted`.
  [[nodiscard]] bool wait_for(Client::State wanted)
  {
    return until([&] {return state() == wanted;});
  }

  /// Sends a goal at (x, 0) once EasyNav listens, and waits until it navigates to it.
  [[nodiscard]] bool navigate_to(double x)
  {
    if (!until([&] {return client_.is_connected();})) {
      return false;
    }
    if (state() != Client::State::IDLE) {
      client_.reset();
    }
    client_.send_goal(goal_at(x));
    return wait_for(Client::State::ACCEPTED_AND_NAVIGATING);
  }

  Client & client() {return client_;}

private:
  crom::Component node_;
  Client client_;
};

/// The fixture of the tests of the system: a CROM domain of its own, and nothing left of
/// another EasyNav in what is global.
class SystemTest : public ::testing::Test
{
protected:
  SystemTest()
  {
    easynav::set_tf_info(easynav::TFInfo());
    easynav::RobotGeometryRegistry::getInstance()->set_geometry(easynav::RobotGeometry{});
  }

  easynav::testing::Domain domain_;
};

/// The navigation state as a test sees it now: a view of its own, at the start of a look.
inline NavState & look(NavState & view)
{
  view.begin_cycle();
  return view;
}

/// The value of `key` now, or `otherwise` while nobody set it.
template<typename T>
T value_of(NavState & view, const std::string & key, const T & otherwise = T())
{
  return look(view).has(key) ? view.get<T>(key) : otherwise;
}

/// The diagnostic `key` ("diagnostics.<...>") now: none while nobody reported it.
inline std::optional<DiagnosticStatus> diagnostic(NavState & view, const std::string & key)
{
  if (!look(view).has(key)) {return std::nullopt;}
  return view.get<DiagnosticStatus>(key);
}

}  // namespace easynav_system_tests

#endif  // EASYNAV_SYSTEM__TESTS__SYSTEMHARNESS_HPP_
