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
#include <functional>
#include <limits>
#include <memory>
#include <optional>
#include <sstream>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "gtest/gtest.h"

#include "crom/diagnostic_msgs/msg/diagnostic_array.hpp"
#include "crom/diagnostic_msgs/msg/diagnostic_status.hpp"
#include "crom/geometry_msgs/msg/twist.hpp"
#include "crom/geometry_msgs/msg/twist_stamped.hpp"
#include "crom/geometry_msgs/msg/vector3.hpp"
#include "crom/nav_msgs/msg/odometry.hpp"

#include "easynav_common/TFInfo.hpp"
#include "easynav_common/Time.hpp"
#include "easynav_common/testing/Domain.hpp"
#include "easynav_common/testing/LogCapture.hpp"
#include "easynav_common/types/NavState.hpp"
#include "easynav_controller/ControllerNode.hpp"
#include "easynav_core/ControllerMethodBase.hpp"
#include "easynav_core/RobotLimits.hpp"
#include "easynav_core/SafetyChannel.hpp"
#include "easynav_core/VelocityCommand.hpp"
#include "easynav_common/testing/Initialize.hpp"

using easynav::ControllerNode;
using easynav::VelocitySource;
using easynav::RobotLimits;
using easynav::testing::in_cycles;
using easynav::testing::in_rt_cycles;
using easynav::testing::Parameters;
using crom::geometry_msgs::msg::Twist;
using crom::geometry_msgs::msg::TwistStamped;
using State = crom::State;
using namespace std::chrono_literals;
using crom::nav_msgs::msg::Odometry;
using crom::diagnostic_msgs::msg::DiagnosticArray;
using crom::diagnostic_msgs::msg::DiagnosticStatus;

namespace
{

TwistStamped command(double vx, double wz = 0.0)
{
  TwistStamped cmd;
  cmd.twist.linear.x = vx;
  cmd.twist.angular.z = wz;
  return cmd;
}

// The navigation state of a controller node as the other parts of EasyNav write it, each
// as itself: its plugin, the recovery system, the goal manager, the system, the localizer.
struct Parts
{
  explicit Parts(ControllerNode & node)
  : plugin(node.nav_state().rt().view("controller_node")),
    recovery(node.nav_state().rt().view("recovery_manager_node")),
    goals(node.nav_state().rt().view("goal_manager")),
    system(node.nav_state().rt().view("system_node")),
    localizer(node.nav_state().rt().view("localizer_node")),
    reader(node.nav_state().rt().view("test")) {}

  void propose(VelocitySource source, const TwistStamped & cmd)
  {
    easynav::velocity_command::propose(
      source == VelocitySource::CONTROLLER ? plugin : recovery, source, cmd);
  }

  // What a controller plugin does in its update: its command of the cycle, in "cmd_vel".
  void plugin_commands(double vx, crom::Time stamp)
  {
    auto cmd = command(vx);
    cmd.header.stamp = easynav::to_stamp(stamp);
    plugin.set("cmd_vel", cmd);
  }

  void pose(crom::Time stamp)
  {
    Odometry odom;
    odom.header.stamp = easynav::to_stamp(stamp);
    localizer.set("robot_pose", odom);
  }

  void pause(bool paused) {goals.set("navigation_paused", paused);}
  void inhibit(bool inhibited) {system.set(easynav::kInhibitMotionKey, inhibited);}
  void safety(const easynav::SafetyChannelState & s) {system.set(easynav::kSafetyStatusKey, s);}

  // Whether a proposal of `source` is still to be taken.
  bool pending(VelocitySource source)
  {
    reader.begin_cycle();
    return easynav::velocity_command::peek(reader, source).has_value();
  }

  // What the node says of its velocity command in the navigation state, if anything.
  std::optional<DiagnosticStatus> cmd_vel_diagnostic()
  {
    reader.begin_cycle();
    if (!reader.has("diagnostics.cmd_vel")) {return std::nullopt;}
    return reader.get<DiagnosticStatus>("diagnostics.cmd_vel");
  }

  // The line of `key` in the dump of the navigation state.
  std::string line(const std::string & key)
  {
    reader.begin_cycle();
    std::istringstream lines(reader.debug_string());
    for (std::string l; std::getline(lines, l); ) {
      if (l.rfind(key + " = ", 0) == 0) {return l;}
    }
    return "";
  }

  easynav::NavState plugin;
  easynav::NavState recovery;
  easynav::NavState goals;
  easynav::NavState system;
  easynav::NavState localizer;
  easynav::NavState reader;
};

// The controller of the tests that says which robot limits it was given (LimitsController.cpp).
const char kLimitsController[] = "easynav_controller_tests/LimitsController";

// A controller outside any node, to ask it for the robot limits.
class LimitsReadingController : public easynav::ControllerMethodBase {};

// The deprecated names of LimitsController, for LimitsReadingController.
const easynav::LegacyRobotLimitNames kLegacy {
  "old_max_speed", "", "old_max_turn", "old_max_acc", "", "", ""};

bool finite(const Twist & t)
{
  return std::isfinite(t.linear.x) && std::isfinite(t.linear.y) && std::isfinite(t.linear.z) &&
         std::isfinite(t.angular.x) && std::isfinite(t.angular.y) && std::isfinite(t.angular.z);
}

}  // namespace

class ControllerNodeTest : public ::testing::Test
{
protected:
  void SetUp() override {easynav::set_tf_info(easynav::TFInfo());}

  // The parameters of a node with the dummy controller and limits easy to compute with:
  // one metre per second, reached at one metre per second squared.
  static Parameters with_controller()
  {
    return Parameters().set("controller_types", std::vector<std::string>{"dummy"})
           .set("dummy.plugin", "easynav_controller/DummyController")
           .set("robot_limits.max_linear_vel", 1.0).set("robot_limits.max_linear_acc", 1.0)
           .set("robot_limits.max_linear_decel", 1.0).set("robot_limits.max_angular_vel", 2.0)
           .set("robot_limits.max_angular_acc", 4.0).set("robot_limits.max_angular_decel", 4.0);
  }

  // The limits of the official tests: 1 m/s, reached at 2 m/s2 and braked at 4 m/s2.
  static Parameters with_official_limits()
  {
    return Parameters().set("controller_types", std::vector<std::string>{"dummy"})
           .set("dummy.plugin", "easynav_controller/DummyController")
           .set("robot_limits.max_linear_vel", 1.0).set("robot_limits.min_linear_vel", -0.2)
           .set("robot_limits.max_angular_vel", 1.5).set("robot_limits.max_linear_acc", 2.0)
           .set("robot_limits.max_linear_decel", 4.0).set("robot_limits.max_angular_acc", 3.0)
           .set("robot_limits.max_angular_decel", 6.0);
  }

  // `parameters` with the controller "ctrl" that says which limits it was given.
  static Parameters with_limits_reader(Parameters parameters = Parameters())
  {
    return parameters.set("controller_types", std::vector<std::string>{"ctrl"})
           .set("ctrl.plugin", kLimitsController);
  }

  // Two aliases of the dummy controller: get_loaded_controller() tells them apart.
  static Parameters two_controllers()
  {
    return Parameters().set("controller_types", std::vector<std::string>{"first_ctrl"})
           .set("first_ctrl.plugin", "easynav_controller/DummyController")
           .set("second_ctrl.plugin", "easynav_controller/DummyController");
  }

  // Changes "controller_types" while the node runs.
  static void use_controller(ControllerNode & node, const std::string & alias)
  {
    node.param("controller_types", std::vector<std::string>{}).set(
      std::vector<std::string>{alias});
  }

  // The limits the controller of the tests of an active `node` was given: while it
  // initialized, with its deprecated names, and in an update.
  struct Given
  {
    RobotLimits at_initialize;
    RobotLimits in_update;
  };
  static Given limits_given(ControllerNode & node, Parts & parts)
  {
    in_rt_cycles(
      node, [&](crom::Cycle & cycle) {
        parts.pose(cycle.now());
        (void)node.cycle_rt(cycle);
      });
    parts.reader.begin_cycle();
    if (!parts.reader.has("test.limits")) {
      ADD_FAILURE() << "the controller of the tests did not run";
      return {};
    }
    return {parts.reader.get<RobotLimits>("test.limits_at_initialize"),
      parts.reader.get<RobotLimits>("test.limits")};
  }

  std::unique_ptr<ControllerNode> active(const Parameters & parameters)
  {
    auto node = std::make_unique<ControllerNode>(parameters.arguments());
    EXPECT_TRUE(easynav::make_transition(*node, crom::Transition::Configure));
    EXPECT_TRUE(easynav::make_transition(*node, crom::Transition::Activate));
    parts_.emplace(*node);
    return node;
  }

  void propose(VelocitySource source, const TwistStamped & cmd) {parts_->propose(source, cmd);}

  // Runs `cycles` real-time cycles of the command stage, every millisecond; `propose` is
  // called first in each one, as the controller and the recovery system would. Returns
  // what was published in each cycle (nothing: no value).
  template<typename Propose>
  std::vector<std::optional<Twist>> run(ControllerNode & node, int cycles, Propose && propose)
  {
    std::vector<std::optional<Twist>> published;
    in_rt_cycles(
      node, [&](crom::Cycle & cycle) {
        propose(cycle);
        node.publish_cmd_vel_rt(cycle);
        const bool news = cmd_vel_.updated();
        const auto * twist = cmd_vel_.get();
        published.push_back(news && twist ? std::optional<Twist>(*twist) : std::nullopt);
      }, cycles);
    return published;
  }

  // One cycle of drive(): its time, whether time had started again, what was published.
  struct Seen
  {
    crom::Time now;
    bool time_reset;
    std::optional<Twist> published;
  };

  // Like run(); `before(n, cycle)` is called first in the n-th cycle (from 1: the numbers of
  // CROM start again with the time).
  template<typename Before>
  std::vector<Seen> drive(ControllerNode & node, int cycles, Before && before)
  {
    std::vector<Seen> seen;
    in_rt_cycles(
      node, [&](crom::Cycle & cycle) {
        before(seen.size() + 1, cycle);
        node.publish_cmd_vel_rt(cycle);
        const bool news = cmd_vel_.updated();
        const auto * twist = cmd_vel_.get();
        seen.push_back(
          {cycle.now(), cycle.time_reset(),
            news && twist ? std::optional<Twist>(*twist) : std::nullopt});
      }, cycles);
    return seen;
  }

  // The cycles of `seen` that were told the time had started again.
  static std::vector<std::size_t> resets(const std::vector<Seen> & seen)
  {
    std::vector<std::size_t> found;
    for (std::size_t i = 0; i < seen.size(); ++i) {
      if (seen[i].time_reset) {found.push_back(i);}
    }
    return found;
  }

  // The first cycle from `from` on in which the robot was sent a stop, if any.
  static std::optional<std::size_t> stopped(const std::vector<Seen> & seen, std::size_t from = 0)
  {
    for (std::size_t i = from; i < seen.size(); ++i) {
      if (seen[i].published && *seen[i].published == Twist()) {return i;}
    }
    return std::nullopt;
  }

  // The linear velocity changes between consecutive commands of `seen` within `acc` speeding
  // up and `decel` slowing down, over the time between them.
  static void expect_within_limits(const std::vector<Seen> & seen, double acc, double decel)
  {
    const Seen * previous = nullptr;
    for (const auto & cycle : seen) {
      if (!cycle.published) {continue;}
      if (previous != nullptr) {
        const double from = previous->published->linear.x;
        const double to = cycle.published->linear.x;
        const double dt = (cycle.now - previous->now).seconds();
        const bool slowing = std::abs(to) < std::abs(from);
        EXPECT_LE(std::abs(to - from), (slowing ? decel : acc) * dt + 1e-6) <<
          from << " -> " << to << " in " << dt << " s";
      }
      previous = &cycle;
    }
  }

  // The linear velocities the robot was sent in `seen`.
  static std::vector<double> speeds(const std::vector<Seen> & seen)
  {
    std::vector<double> sent;
    for (const auto & cycle : seen) {
      if (cycle.published) {sent.push_back(cycle.published->linear.x);}
    }
    return sent;
  }

  // A node whose commands expire after `timeout` seconds and that reaches any speed, and
  // brakes, in one cycle however short.
  std::unique_ptr<ControllerNode> with_timeout(double timeout)
  {
    return active(
      with_controller().set("dummy.rt_freq", 100.0).set("cmd_timeout", timeout)
      .set("robot_limits.max_linear_acc", 1e6).set("robot_limits.max_linear_decel", 1e6));
  }

  // How many of `published` say something.
  static std::size_t said(const std::vector<std::optional<Twist>> & published)
  {
    return std::count_if(
      published.begin(), published.end(), [](const auto & twist) {return twist.has_value();});
  }

  easynav::testing::Domain domain_;
  // The others, in the navigation state of the node active() made.
  std::optional<Parts> parts_;
  crom::Component robot_ {"robot", "/", Parameters().arguments()};
  // What the robot is sent.
  crom::In<Twist> cmd_vel_ {robot_.connect_in<Twist>("cmd_vel")};
};

TEST_F(ControllerNodeTest, ItIsTheComponentControllerNode)
{
  ControllerNode node(Parameters().arguments());
  EXPECT_EQ(node.name(), "controller_node");
  EXPECT_EQ(node.get_loaded_controller(), "");
  EXPECT_TRUE(easynav::make_transition(node,
    crom::Transition::Configure)) << "without a controller it does nothing";
}

TEST_F(ControllerNodeTest, ItLoadsOneControllerAndRunsItAtItsRate)
{
  ControllerNode node(with_controller().set("dummy.rt_freq", 30.0).arguments());
  EXPECT_DOUBLE_EQ(node.get_rt_frequency(), 30.0);
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure));
  EXPECT_EQ(node.get_loaded_controller(), "dummy");
  ControllerNode two(
    with_controller().set("controller_types", std::vector<std::string>{"dummy", "other"})
    .set("other.plugin", "easynav_controller/DummyController").arguments());
  EXPECT_FALSE(easynav::make_transition(two, crom::Transition::Configure));
  ControllerNode missing(with_controller().set("dummy.plugin", "no/Such").arguments());
  EXPECT_FALSE(easynav::make_transition(missing, crom::Transition::Configure));
  EXPECT_EQ(missing.state(), State::Unconfigured);
}

TEST_F(ControllerNodeTest, TheRobotLimitsAreItsParameters)
{
  ControllerNode node(with_controller().set("robot_limits.min_linear_vel", -0.1).arguments());
  const auto limits = node.get_robot_limits();
  EXPECT_DOUBLE_EQ(limits.max_linear_vel, 1.0);
  EXPECT_DOUBLE_EQ(limits.min_linear_vel, -0.1);
  EXPECT_DOUBLE_EQ(limits.max_lateral_vel, 1.0) << "the lateral ones default to the linear";
  EXPECT_DOUBLE_EQ(limits.max_lateral_acc, 1.0);
  EXPECT_DOUBLE_EQ(limits.max_lateral_decel, 1.0);
  EXPECT_TRUE(node.is_robot_limit_configured("max_linear_vel"));
  EXPECT_FALSE(node.is_robot_limit_configured("max_lateral_vel"));
  EXPECT_FALSE(node.is_robot_limit_configured("no_such_limit"));
  // Unless told otherwise, a ground robot that turns in place.
  EXPECT_DOUBLE_EQ(limits.max_vertical_vel, 0.0);
  EXPECT_DOUBLE_EQ(limits.min_turning_radius, 0.0);
  EXPECT_FALSE(node.is_robot_limit_configured("max_vertical_vel"));
  EXPECT_FALSE(node.is_robot_limit_configured("min_turning_radius"));
  // By default, the ones of RobotLimits, and none counts as configured.
  ControllerNode plain(Parameters().arguments());
  EXPECT_DOUBLE_EQ(plain.get_robot_limits().max_linear_vel, easynav::RobotLimits().max_linear_vel);
  EXPECT_FALSE(plain.is_robot_limit_configured("max_linear_vel"));

  // Only some are given: one given with its default value counts as configured.
  ControllerNode some(
    Parameters().set("robot_limits.max_linear_vel", 0.8)
    .set("robot_limits.max_angular_acc", RobotLimits().max_angular_acc).arguments());
  EXPECT_TRUE(some.is_robot_limit_configured("max_linear_vel"));
  EXPECT_TRUE(some.is_robot_limit_configured("max_angular_acc")) << "given, even if default";
  EXPECT_FALSE(some.is_robot_limit_configured("min_linear_vel"));
  EXPECT_FALSE(some.is_robot_limit_configured("max_linear_decel"));
  // Changed while it is not configured: applied, and configured, when it is configured.
  some.param("robot_limits.max_linear_decel", 0.0).set(3.0);
  ASSERT_TRUE(easynav::make_transition(some, crom::Transition::Configure));
  EXPECT_TRUE(some.is_robot_limit_configured("max_linear_decel"));
  EXPECT_DOUBLE_EQ(some.get_robot_limits().max_linear_decel, 3.0);
}

TEST_F(ControllerNodeTest, ATimeoutNoLongerThanThePeriodOfTheControllerIsRefused)
{
  // At 10 Hz a command comes every 0.1 s: a timeout of that, or less, would expire them all.
  for (const double timeout : {0.05, 0.1}) {
    easynav::testing::LogCapture log;
    ControllerNode node(
      with_controller().set("dummy.rt_freq", 10.0).set("cmd_timeout", timeout).arguments());
    EXPECT_FALSE(easynav::make_transition(node, crom::Transition::Configure)) << timeout;
    EXPECT_EQ(node.state(), State::Unconfigured);
    EXPECT_EQ(node.get_loaded_controller(), "") << "nothing is left loaded";
    EXPECT_EQ(log.count({"cmd_timeout", "longer than the period of controller [dummy]"}, "ERROR"),
      1u);
  }
  ControllerNode longer(
    with_controller().set("dummy.rt_freq", 10.0).set("cmd_timeout", 0.11).arguments());
  EXPECT_TRUE(easynav::make_transition(longer, crom::Transition::Configure));
  // No timeout, nothing to compare.
  ControllerNode disabled(
    with_controller().set("dummy.rt_freq", 10.0).set("cmd_timeout", 0.0).arguments());
  EXPECT_TRUE(easynav::make_transition(disabled, crom::Transition::Configure));
  // Without a controller there is no period to compare with.
  ControllerNode none(Parameters().set("cmd_timeout", 0.001).arguments());
  EXPECT_TRUE(easynav::make_transition(none, crom::Transition::Configure));
}

TEST_F(ControllerNodeTest, LimitsThatMakeNoSenseRefuseTheConfiguration)
{
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  // (parameter, a value that makes no sense, one that does)
  struct Case
  {
    std::string name;
    double bad;
    double good;
  };
  const std::vector<Case> cases {
    {"robot_limits.max_linear_vel", -1.0, 0.5},
    {"robot_limits.min_linear_vel", 0.5, -0.1}, {"robot_limits.min_linear_vel", 0.1, -0.1},
    {"robot_limits.max_angular_vel", -1.0, 0.5}, {"robot_limits.max_angular_vel", inf, 0.5},
    {"robot_limits.max_linear_acc", 0.0, 0.5}, {"robot_limits.max_linear_decel", -1.0, 0.5},
    {"robot_limits.max_angular_acc", 0.0, 0.5}, {"robot_limits.max_angular_decel", -2.0, 0.5},
    // A holonomic robot.
    {"robot_limits.max_lateral_vel", -0.1, 0.5}, {"robot_limits.max_lateral_acc", 0.0, 0.5},
    {"robot_limits.max_lateral_decel", -inf, 0.5},
    // An aerial one, and one that does not turn in place.
    {"robot_limits.max_vertical_vel", -0.1, 0.5}, {"robot_limits.max_vertical_vel", inf, 0.5},
    {"robot_limits.max_vertical_acc", 0.0, 0.5}, {"robot_limits.max_vertical_decel", -1.0, 0.5},
    {"robot_limits.min_turning_radius", -2.0, 0.5}, {"robot_limits.min_turning_radius", inf, 0.5},
    {"cmd_timeout", -1.0, 0.5}, {"cmd_timeout", -0.1, 0.5}, {"cmd_timeout", inf, 0.5},
    {"cmd_timeout", -inf, 0.0}, {"cmd_vel_keepalive_period", -1.0, 0.0},
    {"cmd_vel_keepalive_period", -1e-9, 0.05}, {"cmd_vel_keepalive_period", inf, 0.0},
    {"perceptions_max_age", -0.1, 0.0}, {"perceptions_max_age", inf, 0.0}};
  for (const auto & [name, bad, good] : cases) {
    ControllerNode node(with_controller().set(name, bad).arguments());
    EXPECT_FALSE(easynav::make_transition(node,
      crom::Transition::Configure)) << name << " = " << bad;
    EXPECT_EQ(node.state(), State::Unconfigured);
    EXPECT_EQ(node.get_loaded_controller(), "") << "nothing is left loaded";
    // Corrected, the same node is configured.
    node.param(name, 0.0).set(good);
    EXPECT_TRUE(easynav::make_transition(node,
      crom::Transition::Configure)) << name << " = " << good << " after " << bad;
    EXPECT_EQ(node.state(), State::Inactive);
    EXPECT_EQ(node.get_loaded_controller(), "dummy");
  }

  // What is not a number is refused before: CROM takes no such parameter, and there is no
  // node to configure.
  for (const std::string name : {"robot_limits.max_linear_vel", "robot_limits.max_angular_decel",
      "robot_limits.max_lateral_decel", "robot_limits.max_vertical_vel",
      "robot_limits.min_turning_radius", "cmd_timeout", "cmd_vel_keepalive_period",
      "perceptions_max_age"})
  {
    try {
      ControllerNode node(with_controller().set(name, nan).arguments());
      ADD_FAILURE() << name << " = NaN was taken";
    } catch (const std::exception & e) {
      EXPECT_NE(std::string(e.what()).find("'" + name + "'"), std::string::npos) << e.what();
      EXPECT_NE(std::string(e.what()).find("not a number"), std::string::npos) << e.what();
    }
  }
}

TEST_F(ControllerNodeTest, ACommandIsReachedWithinTheAccelerationLimits)
{
  auto node = active(with_controller());
  const auto published = run(
    *node, 200, [&](crom::Cycle &) {
      propose(VelocitySource::CONTROLLER, command(0.1, 0.2));
    });
  // Every cycle says something while it ramps; never faster than the limits allow.
  double previous = 0.0;
  std::size_t said = 0;
  for (const auto & twist : published) {
    if (!twist) {continue;}
    ++said;
    EXPECT_GE(twist->linear.x, previous - 1e-12);
    EXPECT_LE(twist->linear.x - previous, 1.0 * 0.1 + 1e-9) << "one metre per second squared";
    EXPECT_LE(twist->linear.x, 0.1 + 1e-12);
    previous = twist->linear.x;
  }
  EXPECT_GT(said, 50u);
  ASSERT_TRUE(published.back().has_value());
  EXPECT_NEAR(published.back()->linear.x, 0.1, 1e-9) << "200 ms at 1 m/s2 reach 0.1 m/s";
  EXPECT_NEAR(published.back()->angular.z, 0.2, 1e-9);
}

TEST_F(ControllerNodeTest, CommandsBeyondTheLimitsAreCutDownToThem)
{
  auto node = active(with_controller().set("robot_limits.max_linear_acc", 1000.0));
  const auto published = run(
    *node, 30, [&](crom::Cycle &) {
      propose(VelocitySource::CONTROLLER, command(5.0, -9.0));
    });
  ASSERT_TRUE(published.back().has_value());
  EXPECT_NEAR(published.back()->linear.x, 1.0, 1e-9);
  EXPECT_GE(published.back()->angular.z, -2.0 - 1e-9);
}

TEST_F(ControllerNodeTest, WithNothingNewAndTheRobotAtItsTargetNothingIsPublished)
{
  auto node = active(
    with_controller().set("robot_limits.max_linear_acc", 1000.0)
    .set("robot_limits.max_linear_decel", 4.0));
  // Nobody ever proposed: nothing to say.
  auto published = run(*node, 5, [](crom::Cycle &) {});
  for (const auto & twist : published) {
    EXPECT_FALSE(twist.has_value());
  }
  // A stop restamped in every cycle, as controllers do, is said once.
  published = run(
    *node, 10, [&](crom::Cycle & cycle) {
      auto stop = command(0.0);
      stop.header.stamp = easynav::to_stamp(cycle.now());
      propose(VelocitySource::CONTROLLER, stop);
    });
  EXPECT_LE(said(published), 1u);

  // Moving, and then its controller stops it, restamping the stop in every cycle: the
  // braking ramp is said, it ends in an exact zero, and then nothing more.
  const auto restamped = [&](double vx) {
      return [&, vx](crom::Cycle & cycle) {
               auto cmd = command(vx);
               cmd.header.stamp = easynav::to_stamp(cycle.now());
               propose(VelocitySource::CONTROLLER, cmd);
             };
    };
  published = run(*node, 20, restamped(0.5));
  ASSERT_TRUE(published.back().has_value());
  ASSERT_NEAR(published.back()->linear.x, 0.5, 1e-9);
  published = run(*node, 300, restamped(0.0));  // 125 ms at 4 m/s2
  ASSERT_GT(said(published), 2u) << "the braking ramp is published";
  std::size_t zeros = 0;
  std::optional<Twist> last;
  for (const auto & twist : published) {
    if (!twist) {continue;}
    zeros += *twist == Twist() ? 1 : 0;
    last = twist;
  }
  EXPECT_EQ(*last, Twist());
  EXPECT_EQ(zeros, 1u) << "one zero, then quiet";
  EXPECT_FALSE(published.back().has_value());

  // And it moves again as soon as there is a command.
  published = run(*node, 2, restamped(0.3));
  ASSERT_TRUE(published.back().has_value());
  EXPECT_GT(published.back()->linear.x, 0.0);
}

TEST_F(ControllerNodeTest, AnOverrideIsPublishedAsItIsAndWinsOverEverybody)
{
  auto node = active(with_controller());
  const auto published = run(
    *node, 3, [&](crom::Cycle & cycle) {
      propose(VelocitySource::CONTROLLER, command(0.5));
      propose(VelocitySource::TAKEOVER, command(0.2));
      if (cycle.number() == 2) {
        propose(VelocitySource::OVERRIDE, command(-0.3, 1.5));
      }
    });
  // Not smoothed: an emergency does not ramp.
  ASSERT_TRUE(published[1].has_value());
  EXPECT_DOUBLE_EQ(published[1]->linear.x, -0.3);
  EXPECT_DOUBLE_EQ(published[1]->angular.z, 1.5);
  // After it, the ramp goes on from where the override left the robot.
  ASSERT_TRUE(published[2].has_value());
  EXPECT_LT(published[2]->linear.x, 0.0);
  EXPECT_GT(published[2]->linear.x, -0.3);
}

TEST_F(ControllerNodeTest, ATakeoverWinsOverTheControllerAndIsSmoothed)
{
  auto node = active(with_controller().set("robot_limits.max_linear_acc", 1000.0));
  const auto published = run(
    *node, 20, [&](crom::Cycle &) {
      propose(VelocitySource::CONTROLLER, command(0.8));
      propose(VelocitySource::TAKEOVER, command(-0.1));
    });
  ASSERT_TRUE(published.back().has_value());
  EXPECT_NEAR(published.back()->linear.x, -0.1, 1e-9);
}

TEST_F(ControllerNodeTest, NonFiniteCommandsAreNeverPublished)
{
  easynav::testing::LogCapture log;
  auto node = active(
    with_controller().set("cmd_timeout", 0.0).set("robot_limits.max_linear_acc", 1000.0)
    .set("robot_limits.max_linear_decel", 1000.0));
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  int n = 0;
  auto published = run(
    *node, 50, [&](crom::Cycle &) {
      ++n;
      if (n <= 10) {
        propose(VelocitySource::CONTROLLER, command(0.5));
      } else if (n <= 30) {
        propose(VelocitySource::CONTROLLER, command(nan));
      } else {
        propose(VelocitySource::CONTROLLER, command(inf));
      }
    });
  for (const auto & twist : published) {
    if (twist) {
      EXPECT_TRUE(finite(*twist));
    }
  }
  ASSERT_TRUE(cmd_vel_.get() != nullptr);
  EXPECT_DOUBLE_EQ(cmd_vel_.get()->linear.x, 0.5) << "the last valid command is kept";
  for (std::size_t i = 10; i < published.size(); ++i) {
    EXPECT_FALSE(published[i].has_value()) << "nothing new to say, cycle " << i;
  }
  EXPECT_EQ(log.count({"Non-finite velocity command discarded"}, "ERROR"), 1u);
  auto diag = parts_->cmd_vel_diagnostic();
  ASSERT_TRUE(diag);
  EXPECT_EQ(diag->level, DiagnosticStatus::ERROR);
  EXPECT_EQ(diag->name, "cmd_vel");
  EXPECT_EQ(diag->hardware_id, "controller_node");
  EXPECT_EQ(diag->message, "Non-finite velocity command discarded");

  published = run(
    *node, 1, [&](crom::Cycle &) {propose(VelocitySource::CONTROLLER, command(0.4));});
  ASSERT_TRUE(published.back().has_value());
  EXPECT_NEAR(published.back()->linear.x, 0.4, 1e-9);
  diag = parts_->cmd_vel_diagnostic();
  ASSERT_TRUE(diag);
  EXPECT_EQ(diag->level, DiagnosticStatus::OK);
  EXPECT_EQ(log.count({"Receiving velocity commands"}, "INFO"), 1u);
}

TEST_F(ControllerNodeTest, ANonFiniteCommandOfAnySourceInAnyAxisIsAsNoCommand)
{
  auto node = active(
    with_controller().set("cmd_timeout", 0.0).set("robot_limits.max_linear_acc", 1000.0)
    .set("robot_limits.max_linear_decel", 1000.0));
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  const auto axes = {&Twist::linear, &Twist::angular};
  const auto components = {
    &crom::geometry_msgs::msg::Vector3::x, &crom::geometry_msgs::msg::Vector3::y,
    &crom::geometry_msgs::msg::Vector3::z};
  for (const auto source :
    {VelocitySource::CONTROLLER, VelocitySource::TAKEOVER, VelocitySource::OVERRIDE})
  {
    for (const auto axis : axes) {
      for (const auto component : components) {
        for (const double value : {nan, inf, -inf}) {
          // The controller commands; then `source` proposes what is not finite, alone.
          auto sent = run(
            *node, 3, [&](crom::Cycle &) {propose(VelocitySource::CONTROLLER, command(0.3));});
          ASSERT_NE(cmd_vel_.get(), nullptr);
          ASSERT_NEAR(cmd_vel_.get()->linear.x, 0.3, 1e-9);
          auto bad = command(0.7);
          bad.twist.*axis.*component = value;
          sent = run(*node, 3, [&](crom::Cycle &) {propose(source, bad);});
          for (const auto & twist : sent) {
            EXPECT_FALSE(twist.has_value()) << "the robot goes on at its last valid command";
          }
          EXPECT_FALSE(parts_->pending(source));
          // And with the controller still commanding, the controller is followed.
          sent = run(
            *node, 3, [&](crom::Cycle &) {
              propose(source, bad);
              propose(VelocitySource::CONTROLLER, command(0.2));
            });
          ASSERT_NE(cmd_vel_.get(), nullptr);
          // (Of the controller itself, its last proposal counts: the valid one.)
          EXPECT_NEAR(cmd_vel_.get()->linear.x, 0.2, 1e-9) << "the next valid source";
          EXPECT_TRUE(finite(*cmd_vel_.get()));
        }
      }
    }
  }
  const auto diag = parts_->cmd_vel_diagnostic();
  ASSERT_TRUE(diag);
  EXPECT_EQ(diag->level, DiagnosticStatus::ERROR) << "discarding in the last cycles";
}

TEST_F(ControllerNodeTest, OnlyNonFiniteCommandsEndInTheTimeout)
{
  // A controller that only gives NaN is as silent as one that gives nothing: braked.
  auto node = with_timeout(0.1);
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const auto seen = drive(
    *node, 400, [&](std::size_t n, crom::Cycle &) {
      propose(VelocitySource::CONTROLLER, command(n <= 10 ? 0.5 : nan));
    });
  const auto stop = stopped(seen, 10);
  ASSERT_TRUE(stop.has_value());
  const crom::Duration timeout = crom::Duration::from_seconds(0.1);
  EXPECT_GT(seen[*stop].now - seen[9].now, timeout);
  EXPECT_LE(seen[*stop - 1].now - seen[9].now, timeout);
  for (const auto & cycle : seen) {
    if (cycle.published) {
      EXPECT_TRUE(finite(*cycle.published));
    }
  }
  const auto diag = parts_->cmd_vel_diagnostic();
  ASSERT_TRUE(diag);
  EXPECT_EQ(diag->level, DiagnosticStatus::ERROR);
  EXPECT_EQ(diag->message, "No new velocity command in 0.1 s: stopping");
}

TEST_F(ControllerNodeTest, WhenNobodyRenewsTheCommandTheRobotIsBraked)
{
  easynav::testing::LogCapture log;
  auto node = active(
    with_controller().set("dummy.rt_freq", 100.0).set("cmd_timeout", 0.05)
    .set("robot_limits.max_linear_acc", 1000.0)
    .set("robot_limits.max_linear_decel", 1000.0));
  auto published = run(
    *node, 300, [&](crom::Cycle & cycle) {
      // The controller commands for a while and then says nothing more.
      if (cycle.number() <= 20) {
        propose(VelocitySource::CONTROLLER, command(0.5));
      }
    });
  ASSERT_TRUE(cmd_vel_.get() != nullptr);
  EXPECT_DOUBLE_EQ(cmd_vel_.get()->linear.x, 0.0);
  // It went on at its command while the command was recent.
  ASSERT_TRUE(published[19].has_value());
  EXPECT_NEAR(published[19]->linear.x, 0.5, 1e-9);
  EXPECT_EQ(log.count({"No new velocity command in 0.05 s: stopping"}, "ERROR"), 1u);
  // And it moves again as soon as somebody commands it.
  published = run(
    *node, 5, [&](crom::Cycle &) {
      propose(VelocitySource::CONTROLLER, command(0.3));
    });
  ASSERT_TRUE(published.back().has_value());
  EXPECT_NEAR(published.back()->linear.x, 0.3, 1e-9);
}

TEST_F(ControllerNodeTest, WithStampedCommandsTheTimeOfTheCycleGoesWithThem)
{
  auto stamped = robot_.connect_in<TwistStamped>("cmd_vel_stamped");
  auto node = active(
    with_controller().set("use_cmd_vel_stamped", true).set("robot_limits.max_linear_acc", 1000.0));
  crom::Time now;
  in_rt_cycles(
    *node, [&](crom::Cycle & cycle) {
      now = cycle.now();
      auto cmd = command(0.4);
      cmd.header.frame_id = "base_link";
      propose(VelocitySource::CONTROLLER, cmd);
      node->publish_cmd_vel_rt(cycle);
    }, 3);
  const auto * cmd = stamped.get();
  ASSERT_NE(cmd, nullptr);
  EXPECT_NEAR(cmd->twist.linear.x, 0.4, 1e-9);
  EXPECT_EQ(cmd->header.frame_id, "base_link");
  EXPECT_EQ(easynav::to_time(cmd->header.stamp), now);
  EXPECT_EQ(cmd_vel_.get(), nullptr) << "one topic or the other";
}

TEST_F(ControllerNodeTest, EveryPathOfItsLifeCanBeRepeated)
{
  ControllerNode node(with_controller().arguments());
  for (int i = 0; i < 3; ++i) {
    ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure)) << "round " << i;
    ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Activate)) << "round " << i;
    in_rt_cycles(
      node, [&](crom::Cycle & cycle) {
        node.cycle_rt(cycle);
        node.publish_cmd_vel_rt(cycle);
      }, 3);
    ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Deactivate)) << "round " << i;
    ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Cleanup)) << "round " << i;
    EXPECT_EQ(node.get_loaded_controller(), "");
  }
  // Never configured, a node that is shut down commands nothing: nothing after what the
  // other one sent (which the topic keeps, CROM D-166).
  (void)cmd_vel_.get();
  ControllerNode never(with_controller().arguments());
  easynav::make_transition(never, crom::Transition::Shutdown);
  EXPECT_FALSE(cmd_vel_.updated());
}

TEST_F(ControllerNodeTest, PausedTheRobotBrakesWhateverTheControllerSaysAndThenGoesOn)
{
  auto node = active(with_controller());
  parts_->pause(false);
  std::vector<double> speeds;
  const auto drive = [&](int cycles) {
      in_rt_cycles(
        *node, [&](crom::Cycle & cycle) {
          propose(VelocitySource::CONTROLLER, command(1.0));
          node->publish_cmd_vel_rt(cycle);
          if (const auto * twist = cmd_vel_.get()) {
            speeds.push_back(twist->linear.x);
          }
        }, cycles);
    };
  drive(100);
  ASSERT_FALSE(speeds.empty());
  const double top = speeds.back();
  EXPECT_GT(top, 0.05);

  // Paused: braked to a stop, within the limits.
  parts_->pause(true);
  speeds.clear();
  drive(300);
  ASSERT_FALSE(speeds.empty());
  for (std::size_t i = 1; i < speeds.size(); ++i) {
    EXPECT_LE(speeds[i], speeds[i - 1] + 1e-12) << "it never speeds up while paused";
    EXPECT_LE(speeds[i - 1] - speeds[i], 1.0 * 0.01 + 1e-9) << "nor stops dead";
  }
  EXPECT_DOUBLE_EQ(speeds.back(), 0.0);

  // Resumed: the controller commands again.
  parts_->pause(false);
  speeds.clear();
  drive(100);
  ASSERT_FALSE(speeds.empty());
  EXPECT_GT(speeds.back(), 0.05);
}

TEST_F(ControllerNodeTest, WithNoPauseInTheNavigationStateItIsNotPaused)
{
  auto node = active(with_controller().set("robot_limits.max_linear_acc", 1000.0));
  const auto published = run(
    *node, 10, [&](crom::Cycle &) {propose(VelocitySource::CONTROLLER, command(0.3));});
  ASSERT_TRUE(published.back().has_value());
  EXPECT_NEAR(published.back()->linear.x, 0.3, 1e-9);
}

TEST_F(ControllerNodeTest, TakeoverWinsOverPauseAndOverrideOverEverything)
{
  auto node = active(
    with_controller().set("robot_limits.max_linear_acc", 1000.0)
    .set("robot_limits.max_linear_decel", 1000.0));
  parts_->pause(true);

  // Paused, but something takes over the motion: it moves.
  auto published = run(
    *node, 10, [&](crom::Cycle &) {
      propose(VelocitySource::CONTROLLER, command(1.0));
      propose(VelocitySource::TAKEOVER, command(0.3));
    });
  ASSERT_TRUE(published.back().has_value());
  EXPECT_NEAR(published.back()->linear.x, 0.3, 1e-9);

  // An override beats the takeover, the pause and the controller.
  published = run(
    *node, 1, [&](crom::Cycle &) {
      propose(VelocitySource::CONTROLLER, command(1.0));
      propose(VelocitySource::TAKEOVER, command(0.3));
      propose(VelocitySource::OVERRIDE, command(0.05));
    });
  ASSERT_TRUE(published.back().has_value());
  EXPECT_DOUBLE_EQ(published.back()->linear.x, 0.05);

  // Nothing but the controller while paused: back to zero.
  run(*node, 20, [&](crom::Cycle &) {propose(VelocitySource::CONTROLLER, command(1.0));});
  ASSERT_NE(cmd_vel_.get(), nullptr);
  EXPECT_DOUBLE_EQ(cmd_vel_.get()->linear.x, 0.0);
}

TEST_F(ControllerNodeTest, TakeoverAndOverrideAreTakenFromTheNavigationStateEachOnce)
{
  auto node = active(
    with_controller().set("dummy.rt_freq", 100.0).set("cmd_timeout", 0.05)
    .set("robot_limits.max_linear_acc", 1000.0)
    .set("robot_limits.max_linear_decel", 1000.0));

  // A takeover, renewed in every cycle as the recovery does, wins over the controller.
  auto published = run(
    *node, 5, [&](crom::Cycle &) {
      propose(VelocitySource::TAKEOVER, command(-0.2));
      propose(VelocitySource::CONTROLLER, command(0.8));
    });
  ASSERT_TRUE(published.back().has_value());
  EXPECT_NEAR(published.back()->linear.x, -0.2, 1e-9);
  for (const auto source : {VelocitySource::CONTROLLER, VelocitySource::TAKEOVER}) {
    EXPECT_FALSE(parts_->pending(source)) << "every proposal was taken";
  }

  // An override wins over both, and is not smoothed.
  published = run(
    *node, 1, [&](crom::Cycle &) {
      propose(VelocitySource::TAKEOVER, command(-0.2));
      propose(VelocitySource::OVERRIDE, command(0.1, -1.5));
      propose(VelocitySource::CONTROLLER, command(0.8));
    });
  ASSERT_TRUE(published.back().has_value());
  EXPECT_DOUBLE_EQ(published.back()->linear.x, 0.1);
  EXPECT_DOUBLE_EQ(published.back()->angular.z, -1.5);

  // Each proposal is taken once: a takeover nobody renews is not followed forever.
  easynav::testing::LogCapture log;
  propose(VelocitySource::TAKEOVER, command(0.4));
  EXPECT_TRUE(parts_->pending(VelocitySource::TAKEOVER));
  published = run(*node, 200, [](crom::Cycle &) {});
  EXPECT_FALSE(parts_->pending(VelocitySource::TAKEOVER));
  double fastest = 0.0;
  for (const auto & twist : published) {
    fastest = std::max(fastest, twist ? twist->linear.x : 0.0);
  }
  EXPECT_NEAR(fastest, 0.4, 1e-9) << "followed while it was recent";
  ASSERT_NE(cmd_vel_.get(), nullptr);
  EXPECT_DOUBLE_EQ(cmd_vel_.get()->linear.x, 0.0) << "braked when it was not renewed";
  EXPECT_EQ(log.count({"No new velocity command in 0.05 s: stopping"}, "ERROR"), 1u);
}

TEST_F(ControllerNodeTest, AnOverrideIsNeverFasterThanTheSafetyChannelAllows)
{
  auto node = active(with_controller());
  easynav::SafetyChannelState slow;
  slow.max_linear_vel = 0.2;
  slow.max_angular_vel = 0.5;
  // Faster than allowed: slower along the same curve, at once.
  parts_->safety(slow);
  auto published = run(
    *node, 1, [&](crom::Cycle &) {propose(VelocitySource::OVERRIDE, command(-0.4, 0.6));});
  ASSERT_TRUE(published.back().has_value());
  EXPECT_DOUBLE_EQ(published.back()->linear.x, -0.2);
  EXPECT_DOUBLE_EQ(published.back()->angular.z, 0.3);
  // The angular speed is the one over.
  published = run(
    *node, 1, [&](crom::Cycle &) {propose(VelocitySource::OVERRIDE, command(0.1, -2.0));});
  EXPECT_DOUBLE_EQ(published.back()->linear.x, 0.025);
  EXPECT_DOUBLE_EQ(published.back()->angular.z, -0.5);
  // Within both, and once lifted, as it is asked.
  published = run(
    *node, 1, [&](crom::Cycle &) {propose(VelocitySource::OVERRIDE, command(0.2, 0.5));});
  EXPECT_DOUBLE_EQ(published.back()->linear.x, 0.2);
  EXPECT_DOUBLE_EQ(published.back()->angular.z, 0.5);
  parts_->safety(easynav::SafetyChannelState());
  published = run(
    *node, 1, [&](crom::Cycle &) {propose(VelocitySource::OVERRIDE, command(-0.4, 0.6));});
  EXPECT_DOUBLE_EQ(published.back()->linear.x, -0.4);
  // A limit of zero is a stop also for it.
  slow.max_linear_vel = 0.0;
  parts_->safety(slow);
  published = run(
    *node, 1, [&](crom::Cycle &) {propose(VelocitySource::OVERRIDE, command(-0.4, 0.0));});
  EXPECT_DOUBLE_EQ(published.back()->linear.x, 0.0);
}

TEST_F(ControllerNodeTest, InhibitedMotionBrakesInARampAndResumes)
{
  auto node = active(with_controller().set("robot_limits.max_linear_acc", 1000.0));
  auto published = run(
    *node, 10, [&](crom::Cycle &) {propose(VelocitySource::CONTROLLER, command(0.5));});
  ASSERT_TRUE(published.back().has_value());
  ASSERT_NEAR(published.back()->linear.x, 0.5, 1e-9);

  // Nobody may move it: controller, takeover, override. Half a second at 1 m/s2 to stop.
  parts_->inhibit(true);
  double previous = 0.5;
  std::vector<double> speeds;
  const auto start = std::chrono::steady_clock::now();
  in_rt_cycles(
    *node, [&](crom::Cycle & cycle) {
      propose(VelocitySource::CONTROLLER, command(1.0));
      propose(VelocitySource::TAKEOVER, command(-0.1));
      propose(VelocitySource::OVERRIDE, command(0.2));
      node->publish_cmd_vel_rt(cycle);
      if (cmd_vel_.updated()) {
        speeds.push_back(cmd_vel_.get()->linear.x);
      }
    }, 800);
  const auto took = std::chrono::steady_clock::now() - start;
  ASSERT_GT(speeds.size(), 3u);
  EXPECT_GT(speeds.front(), 0.3) << "it must not stop dead in one step";
  for (const double speed : speeds) {
    EXPECT_LE(speed, previous + 1e-12) << "it only brakes";
    EXPECT_LE(previous - speed, 1.0 * 0.1 + 1e-9) << "within the deceleration limit";
    previous = speed;
  }
  if (took > 700ms) {
    EXPECT_DOUBLE_EQ(speeds.back(), 0.0);
  }

  // Free again: what was proposed meanwhile is gone, and the controller commands.
  parts_->inhibit(false);
  published = run(
    *node, 10, [&](crom::Cycle &) {propose(VelocitySource::CONTROLLER, command(0.4));});
  ASSERT_TRUE(published.back().has_value());
  EXPECT_NEAR(published.back()->linear.x, 0.4, 1e-9);
}

TEST_F(ControllerNodeTest, InhibitedAtRestNothingMovesTheRobot)
{
  auto node = active(with_controller().set("robot_limits.max_linear_acc", 1000.0));
  parts_->inhibit(true);
  const auto published = run(
    *node, 20, [&](crom::Cycle &) {
      propose(VelocitySource::CONTROLLER, command(0.5));
      propose(VelocitySource::OVERRIDE, command(0.2));
    });
  for (const auto & twist : published) {
    if (twist) {
      EXPECT_EQ(*twist, Twist());
    }
  }
  EXPECT_LE(said(published), 1u) << "a zero at rest is said once at most";
}

TEST_F(ControllerNodeTest, ProposalsArePrintedInTheNavStateDump)
{
  auto node = active(with_controller());  // Registers the printers.
  propose(VelocitySource::CONTROLLER, command(0.5));
  const auto proposal = parts_->line("cmd_vel.proposal.controller");
  EXPECT_NE(proposal.find(" Twist with (0.5, 0, 0) (0, 0, 0)"), std::string::npos) << proposal;
  const auto hash = proposal.find('#');
  ASSERT_NE(hash, std::string::npos) << proposal;
  const std::string number = proposal.substr(hash + 1, proposal.find(' ', hash) - hash - 1);
  EXPECT_EQ(parts_->line("cmd_vel.proposal.controller.taken"), "") << "nobody took it yet";

  run(*node, 1, [](crom::Cycle &) {});  // The mux takes it.
  EXPECT_EQ(
    parts_->line("cmd_vel.proposal.controller.taken"),
    "cmd_vel.proposal.controller.taken = " + number);

  parts_->plugin_commands(0.25, crom::Time::from_nanoseconds(1'500'000'000));
  EXPECT_EQ(parts_->line("cmd_vel"), "cmd_vel = { 1.5} Twist with (0.25, 0, 0) (0, 0, 0)");
}

TEST_F(ControllerNodeTest, AControllerThatGivesNoCommandProposesNothing)
{
  auto node = active(with_controller());
  // The dummy controller gives no command: nothing to publish.
  std::size_t published = 0;
  in_rt_cycles(
    *node, [&](crom::Cycle & cycle) {
      parts_->pose(cycle.now());
      EXPECT_FALSE(node->cycle_rt(cycle).has_value());
      EXPECT_EQ(node->held_by(), nullptr);
      node->publish_cmd_vel_rt(cycle);
      published += cmd_vel_.updated() ? 1 : 0;
    }, 5);
  EXPECT_EQ(published, 0u);
  EXPECT_EQ(cmd_vel_.get(), nullptr);
  EXPECT_FALSE(parts_->pending(VelocitySource::CONTROLLER));
  EXPECT_EQ(parts_->line("cmd_vel"), "") << "the dummy controller leaves no command";
}

TEST_F(ControllerNodeTest, TheCommandOfThePluginIsProposedWhenItIsNew)
{
  auto node = active(
    with_controller().set("dummy.rt_freq", 100.0).set("cmd_timeout", 0.05)
    .set("robot_limits.max_linear_acc", 1000.0)
    .set("robot_limits.max_linear_decel", 1000.0));
  // A command in every cycle, as plugins give it: proposed, and the robot follows it.
  in_rt_cycles(
    *node, [&](crom::Cycle & cycle) {
      parts_->pose(cycle.now());
      parts_->plugin_commands(0.4, cycle.now());
      const auto proposed = node->cycle_rt(cycle);
      ASSERT_TRUE(proposed.has_value());
      EXPECT_DOUBLE_EQ(proposed->twist.linear.x, 0.4);
      EXPECT_EQ(easynav::to_time(proposed->header.stamp), cycle.now());
      EXPECT_TRUE(parts_->pending(VelocitySource::CONTROLLER));
      node->publish_cmd_vel_rt(cycle);
      EXPECT_FALSE(parts_->pending(VelocitySource::CONTROLLER));
    }, 10);
  ASSERT_NE(cmd_vel_.get(), nullptr);
  EXPECT_NEAR(cmd_vel_.get()->linear.x, 0.4, 1e-9);

  // The same command again (same stamp) is nothing new: nobody renews it, and it expires.
  easynav::testing::LogCapture log;
  in_rt_cycles(
    *node, [&](crom::Cycle & cycle) {
      parts_->pose(cycle.now());
      EXPECT_FALSE(node->cycle_rt(cycle).has_value());
      EXPECT_FALSE(parts_->pending(VelocitySource::CONTROLLER));
      node->publish_cmd_vel_rt(cycle);
    }, 200);
  EXPECT_DOUBLE_EQ(cmd_vel_.get()->linear.x, 0.0);
  EXPECT_EQ(log.count({"No new velocity command in 0.05 s: stopping"}, "ERROR"), 1u);

  // An equal command with a new stamp is a new one.
  in_rt_cycles(
    *node, [&](crom::Cycle & cycle) {
      parts_->pose(cycle.now());
      parts_->plugin_commands(0.4, cycle.now());
      EXPECT_TRUE(node->cycle_rt(cycle).has_value());
      node->publish_cmd_vel_rt(cycle);
    }, 3);
  EXPECT_NEAR(cmd_vel_.get()->linear.x, 0.4, 1e-9);

  // So is another value with the stamp of the last one (a plugin that does not stamp its
  // commands); the same value again is not.
  const crom::Time stamp = crom::Time::from_nanoseconds(1'000'000'000);
  const std::vector<std::pair<double, bool>> commands {
    {0.4, true}, {0.4, false}, {0.3, true}, {0.3, false}, {0.3, false}, {0.4, true}};
  std::size_t i = 0;
  in_rt_cycles(
    *node, [&](crom::Cycle & cycle) {
      parts_->pose(cycle.now());
      parts_->plugin_commands(commands[i].first, stamp);
      const auto proposed = node->cycle_rt(cycle);
      EXPECT_EQ(proposed.has_value(), commands[i].second) << "command " << i;
      if (proposed) {
        EXPECT_DOUBLE_EQ(proposed->twist.linear.x, commands[i].first);
      }
      node->publish_cmd_vel_rt(cycle);
      ++i;
    }, commands.size());
  EXPECT_NEAR(cmd_vel_.get()->linear.x, 0.4, 1e-9);
}

TEST_F(ControllerNodeTest, WithoutAControllerNothingIsComputedNorProposed)
{
  auto node = active(Parameters());
  in_rt_cycles(
    *node, [&](crom::Cycle & cycle) {
      parts_->pose(cycle.now());
      parts_->plugin_commands(0.4, cycle.now());
      EXPECT_FALSE(node->cycle_rt(cycle).has_value());
      node->publish_cmd_vel_rt(cycle);
    }, 5);
  EXPECT_FALSE(parts_->pending(VelocitySource::CONTROLLER));
  EXPECT_EQ(parts_->line("cmd_vel.proposal.controller"), "");
  EXPECT_EQ(cmd_vel_.get(), nullptr);
}

TEST_F(ControllerNodeTest, ItUsesTheNavigationStateItIsGiven)
{
  // The state of the system, of which every node has its views.
  easynav::NavState state;
  auto system = state.view("system_node");
  auto recovery = state.view("recovery_manager_node");
  ControllerNode node(with_controller().set("robot_limits.max_linear_acc", 1000.0).arguments());
  node.use_nav_state(state);
  EXPECT_EQ(node.nav_state().rt().owner(), "controller_node");
  EXPECT_EQ(node.nav_state().main().owner(), "controller_node");
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure));
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Activate));
  in_rt_cycles(
    node, [&](crom::Cycle & cycle) {
      easynav::velocity_command::propose(recovery, VelocitySource::TAKEOVER, command(0.2));
      node.publish_cmd_vel_rt(cycle);
    }, 5);
  ASSERT_NE(cmd_vel_.get(), nullptr);
  EXPECT_NEAR(cmd_vel_.get()->linear.x, 0.2, 1e-9);
  system.begin_cycle();
  EXPECT_TRUE(system.has("cmd_vel.proposal.takeover.taken")) << "what it took, it says there";
  EXPECT_FALSE(easynav::velocity_command::peek(system, VelocitySource::TAKEOVER).has_value());
}

TEST_F(ControllerNodeTest, DeactivatedOrShutDownTheRobotIsBrakedAndTheLastWordIsAnExactZero)
{
  for (const bool shut_down : {false, true}) {
    easynav::testing::Domain domain;
    crom::Component robot("robot", "/", Parameters().arguments());
    // Its decelerations are gentle: half a metre per second takes half a second to stop.
    ControllerNode node(
      with_controller().set("robot_limits.max_linear_acc", 1000.0).arguments());
    ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure));
    ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Activate));
    Parts parts(node);
    auto cmd_vel = robot.connect_in<Twist>("cmd_vel");
    in_rt_cycles(
      node, [&](crom::Cycle & cycle) {
        parts.pose(cycle.now());
        parts.plugin_commands(0.5, cycle.now());
        node.cycle_rt(cycle);
        node.publish_cmd_vel_rt(cycle);
      }, 20);
    ASSERT_NE(cmd_vel.get(), nullptr);
    EXPECT_NEAR(cmd_vel.get()->linear.x, 0.5, 1e-9);
    // Proposed when the cycles stop: nobody will stand behind them later.
    parts.propose(VelocitySource::CONTROLLER, command(0.7));
    parts.propose(VelocitySource::TAKEOVER, command(0.8));
    parts.propose(VelocitySource::OVERRIDE, command(0.9));

    const auto start = std::chrono::steady_clock::now();
    if (shut_down) {
      easynav::make_transition(node, crom::Transition::Shutdown);
      EXPECT_EQ(node.state(), State::Finalized);
    } else {
      ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Deactivate));
    }
    const auto took = std::chrono::steady_clock::now() - start;
    EXPECT_GE(took, 400ms) << "it does not stop dead";
    EXPECT_LT(took, 2s);
    ASSERT_NE(cmd_vel.get(), nullptr);
    EXPECT_EQ(*cmd_vel.get(), Twist()) << "an exact zero";

    // The same in the navigation state: the command is a stop, and nothing is left proposed.
    parts.reader.begin_cycle();
    ASSERT_TRUE(parts.reader.has("cmd_vel"));
    EXPECT_EQ(parts.reader.get<TwistStamped>("cmd_vel").twist, Twist());
    for (const auto source :
      {VelocitySource::CONTROLLER, VelocitySource::TAKEOVER, VelocitySource::OVERRIDE})
    {
      EXPECT_FALSE(parts.pending(source));
    }

    if (shut_down) {
      // Its controller is released: a new command in the navigation state is not proposed.
      EXPECT_EQ(node.get_loaded_controller(), "");
      in_cycles(
        robot, [&](crom::Cycle & cycle) {
          parts.pose(cycle.now());
          parts.plugin_commands(0.5, cycle.now());
          EXPECT_FALSE(node.cycle_rt(cycle).has_value());
        });
      EXPECT_FALSE(parts.pending(VelocitySource::CONTROLLER));
    }
  }
}

TEST_F(ControllerNodeTest, ActiveAgainNothingOfBeforeIsFollowed)
{
  for (const bool reconfigured : {false, true}) {
    easynav::testing::Domain domain;
    crom::Component robot("robot", "/", Parameters().arguments());
    ControllerNode node(
      with_controller().set("robot_limits.max_linear_acc", 1000.0)
      .set("robot_limits.max_linear_decel", 1000.0).arguments());
    ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure));
    ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Activate));
    Parts parts(node);
    auto cmd_vel = robot.connect_in<Twist>("cmd_vel");
    in_rt_cycles(
      node, [&](crom::Cycle & cycle) {
        parts.pose(cycle.now());
        parts.plugin_commands(0.5, cycle.now());
        node.cycle_rt(cycle);
        node.publish_cmd_vel_rt(cycle);
      }, 10);
    ASSERT_NEAR(cmd_vel.get()->linear.x, 0.5, 1e-9);
    ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Deactivate));
    // Somebody proposes while it is not active.
    parts.propose(VelocitySource::TAKEOVER, command(0.8));
    if (reconfigured) {
      ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Cleanup));
      ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure));
    }
    ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Activate));
    (void)cmd_vel.updated();
    ASSERT_EQ(*cmd_vel.get(), Twist());

    // The stop left in the navigation state is not a new command of the controller, and
    // what was proposed while it was not active is not followed.
    EXPECT_FALSE(parts.pending(VelocitySource::TAKEOVER));
    std::size_t published = 0;
    in_rt_cycles(
      node, [&](crom::Cycle & cycle) {
        parts.pose(cycle.now());
        EXPECT_FALSE(node.cycle_rt(cycle).has_value());
        node.publish_cmd_vel_rt(cycle);
        published += cmd_vel.updated() ? 1 : 0;
      }, 5);
    EXPECT_EQ(published, 0u);
    EXPECT_EQ(*cmd_vel.get(), Twist());
    // And it goes on as soon as the controller commands again.
    in_rt_cycles(
      node, [&](crom::Cycle & cycle) {
        parts.pose(cycle.now());
        parts.plugin_commands(0.3, cycle.now());
        EXPECT_TRUE(node.cycle_rt(cycle).has_value());
        node.publish_cmd_vel_rt(cycle);
      }, 5);
    EXPECT_NEAR(cmd_vel.get()->linear.x, 0.3, 1e-9);
  }
}

TEST_F(ControllerNodeTest, WithoutARobotPoseTheControllerDoesNotCompute)
{
  easynav::testing::LogCapture log;
  auto node = active(with_controller());
  // The plugin would give a new command in every cycle: proposed only when it computes.
  const auto computes = [&](crom::Cycle & cycle) {
      parts_->plugin_commands(0.4, cycle.now());
      return node->cycle_rt(cycle).has_value();
    };

  // No localizer: it never computes.
  in_rt_cycles(
    *node, [&](crom::Cycle & cycle) {
      EXPECT_FALSE(computes(cycle));
      EXPECT_STREQ(node->held_by(), "it has no robot pose");
    }, 20);
  EXPECT_FALSE(parts_->pending(VelocitySource::CONTROLLER));
  EXPECT_EQ(log.count({"The controller does not compute: it has no robot pose"}), 1u);

  // A pose in every cycle: it computes in every one.
  in_rt_cycles(
    *node, [&](crom::Cycle & cycle) {
      parts_->pose(cycle.now());
      EXPECT_TRUE(computes(cycle));
      EXPECT_EQ(node->held_by(), nullptr);
    }, 20);
  EXPECT_EQ(log.count({"The controller computes again"}, "INFO"), 1u);

  // The localizer stops: it goes on with the last pose (its age is the system's to judge).
  in_rt_cycles(
    *node, [&](crom::Cycle & cycle) {
      EXPECT_TRUE(computes(cycle));
      EXPECT_EQ(node->held_by(), nullptr);
    }, 300);
  EXPECT_EQ(log.count({"The controller does not compute"}), 1u) << "said when it changes";
}

// (Official: the controller never looked at the age of the pose; "safety.max_pose_age" does.)
TEST_F(ControllerNodeTest, TheAgeOfTheRobotPoseIsNotTheControllersBusiness)
{
  easynav::testing::LogCapture log;
  auto node = active(with_controller());
  const auto ns = [](std::int64_t n) {return crom::Duration::from_nanoseconds(n);};
  // Ages of the pose: new, old, very old, and stamped after the cycle (extrapolated).
  const std::vector<crom::Duration> ages {
    ns(0), ns(1), ns(500'000'000), ns(500'000'001), ns(1'000'000'000),
    crom::Duration(std::chrono::hours(1)), ns(0), ns(-1'000'000),
    crom::Duration(std::chrono::hours(24 * 365))};
  std::size_t i = 0;
  in_rt_cycles(
    *node, [&](crom::Cycle & cycle) {
      parts_->pose(cycle.now() - ages[i]);
      parts_->plugin_commands(0.4, cycle.now());
      EXPECT_TRUE(node->cycle_rt(cycle).has_value()) << "case " << i;
      EXPECT_EQ(node->held_by(), nullptr) << "case " << i;
      ++i;
    }, ages.size());
  EXPECT_EQ(i, ages.size());

  // Nor at whether it is localized yet (stamp 0): a pose is a pose.
  in_rt_cycles(
    *node, [&](crom::Cycle & cycle) {
      parts_->pose(crom::Time());
      parts_->plugin_commands(0.4, cycle.now());
      EXPECT_TRUE(node->cycle_rt(cycle).has_value());
    }, 3);
  EXPECT_EQ(log.count({"The controller does not compute"}), 0u);
}

TEST_F(ControllerNodeTest, WithAnOldRobotPoseTheRobotMovesUntilMotionIsInhibited)
{
  auto node = active(
    with_controller().set("cmd_timeout", 10.0).set("dummy.rt_freq", 1000.0)
    .set("robot_limits.max_linear_acc", 1000.0).set("robot_limits.max_linear_decel", 1000.0));
  std::optional<crom::Time> last_pose;
  // What the robot was last sent after `cycles` more cycles, the localizer giving a pose in
  // the first `poses` of them.
  const auto drive = [&](int cycles, int poses) {
      std::optional<double> sent;
      in_rt_cycles(
        *node, [&](crom::Cycle & cycle) {
          if (cycle.number() <= static_cast<std::uint64_t>(poses)) {
            last_pose = cycle.now();
            parts_->pose(*last_pose);
          }
          parts_->plugin_commands(0.5, cycle.now());
          (void)node->cycle_rt(cycle);
          node->publish_cmd_vel_rt(cycle);
          if (cmd_vel_.updated()) {
            sent = cmd_vel_.get()->linear.x;
          }
        }, cycles);
      return sent;
    };
  // The localizer gives a pose for 20 cycles and then dies: outside safety mode nobody
  // inhibits motion, and the robot goes on (an ERROR of the system says the pose is old).
  auto sent = drive(300, 20);
  ASSERT_TRUE(sent.has_value());
  EXPECT_NEAR(*sent, 0.5, 1e-9);
  EXPECT_EQ(node->held_by(), nullptr);

  // In safety mode the system inhibits motion: braked, whatever the controller commands.
  parts_->inhibit(true);
  sent = drive(50, 0);
  ASSERT_TRUE(sent.has_value());
  EXPECT_DOUBLE_EQ(*sent, 0.0);
  EXPECT_EQ(node->held_by(), nullptr) << "the controller still computes";

  // The pose is back, and motion is allowed again.
  parts_->inhibit(false);
  sent = drive(50, 50);
  ASSERT_TRUE(sent.has_value());
  EXPECT_NEAR(*sent, 0.5, 1e-9);

  // Old again, inhibited again: the same, as many times as it happens.
  parts_->inhibit(true);
  sent = drive(50, 0);
  ASSERT_TRUE(sent.has_value());
  EXPECT_DOUBLE_EQ(*sent, 0.0);
}

// "pose_max_age" was the controller's: it is "safety.max_pose_age" of the system now.
TEST_F(ControllerNodeTest, ItsOwnMaximumPoseAgeIsRefusedAndToldWhereItWent)
{
  for (const double age : {0.5, 0.0, -1.0}) {
    easynav::testing::LogCapture log;
    ControllerNode node(with_controller().set("pose_max_age", age).arguments());
    EXPECT_FALSE(easynav::make_transition(node, crom::Transition::Configure)) << age;
    EXPECT_EQ(node.state(), State::Unconfigured);
    EXPECT_EQ(node.get_loaded_controller(), "") << "nothing is left loaded";
    EXPECT_EQ(
      log.count(
        {"Invalid parameter: controller_node.pose_max_age",
          "system_node.safety.max_pose_age"}, "ERROR"), 1u) << age;
  }
}

TEST_F(ControllerNodeTest, ItAsksForRecentPerceptionsOnlyIfToldTo)
{
  // By default the perceptions are not looked at: a robot without sensors of points moves.
  int asked = 0;
  auto plain = active(with_controller());
  plain->set_perceptions_stamp(
    [&](const easynav::NavState &) {
      ++asked;
      return std::optional<crom::Time>();
    });
  in_rt_cycles(
    *plain, [&](crom::Cycle & cycle) {
      parts_->pose(cycle.now());
      parts_->plugin_commands(0.4, cycle.now());
      EXPECT_TRUE(plain->cycle_rt(cycle).has_value());
    }, 5);
  EXPECT_EQ(asked, 0);

  // Told to, and nobody says how old they are: none is known, it never computes.
  easynav::testing::LogCapture log;
  auto told = active(with_controller().set("perceptions_max_age", 0.25));
  in_rt_cycles(
    *told, [&](crom::Cycle & cycle) {
      parts_->pose(cycle.now());
      parts_->plugin_commands(0.4, cycle.now());
      EXPECT_FALSE(told->cycle_rt(cycle).has_value());
      EXPECT_STREQ(told->held_by(), "it has no perceptions");
    }, 5);
  EXPECT_EQ(log.count({"The controller does not compute: it has no perceptions"}), 1u);
}

TEST_F(ControllerNodeTest, WithoutRecentPerceptionsTheControllerDoesNotCompute)
{
  auto node = active(with_controller().set("perceptions_max_age", 0.25));
  // The age of the perceptions of each cycle, as the sensors would have left them; none: no
  // perception arrived yet.
  std::optional<crom::Duration> age;
  bool pose = true;
  crom::Time now;
  const easynav::NavState * asked_with = nullptr;
  node->set_perceptions_stamp(
    [&](const easynav::NavState & nav_state) {
      asked_with = &nav_state;
      return age ? std::optional<crom::Time>(now - *age) : std::nullopt;
    });
  const auto ns = [](std::int64_t n) {return crom::Duration::from_nanoseconds(n);};
  struct Case
  {
    std::optional<crom::Duration> age;
    bool pose;
    const char * held_by;
  };
  const std::vector<Case> cases {
    {std::nullopt, true, "it has no perceptions"},
    {ns(0), true, nullptr},
    {ns(250'000'000), true, nullptr},
    {ns(250'000'001), true, "its perceptions are too old"},
    {ns(10'000'000'000), true, "its perceptions are too old"},
    {ns(-5'000'000), true, nullptr},
    // An old pose changes nothing: only the perceptions are looked at.
    {ns(0), false, nullptr},
    {std::nullopt, false, "it has no perceptions"},
    {ns(100'000'000), true, nullptr},
    {std::nullopt, true, "it has no perceptions"}};
  std::size_t i = 0;
  in_rt_cycles(
    *node, [&](crom::Cycle & cycle) {
      now = cycle.now();
      age = cases[i].age;
      pose = cases[i].pose;
      parts_->pose(pose ? now : now - crom::Duration::from_seconds(1.0));
      parts_->plugin_commands(0.4, now);
      const bool computed = node->cycle_rt(cycle).has_value();
      EXPECT_EQ(computed, cases[i].held_by == nullptr) << "case " << i;
      EXPECT_STREQ(node->held_by(), cases[i].held_by) << "case " << i;
      ++i;
    }, cases.size());
  EXPECT_EQ(asked_with, &node->nav_state().rt()) << "it is asked with the view of the cycle";
}

TEST_F(ControllerNodeTest, TheTimeItDoesNotComputeIsNotSlowness)
{
  auto node = active(with_controller().set("perceptions_max_age", 0.25).set("dummy.rt_freq", 50.0));
  bool perceptions = true;
  crom::Time now;
  node->set_perceptions_stamp(
    [&](const easynav::NavState &) {
      return perceptions ? std::optional<crom::Time>(now) : std::nullopt;
    });
  const auto run_for = [&](double seconds) {
      in_rt_cycles(
        *node, [&](crom::Cycle & cycle) {
          now = cycle.now();
          parts_->pose(now);
          node->cycle_rt(cycle);
        }, static_cast<std::uint64_t>(seconds * 1000.0));
    };
  const auto rate = [&] {
      parts_->reader.begin_cycle();
      return parts_->reader.get<DiagnosticStatus>("diagnostics.dummy.rt_rate");
    };
  run_for(0.5);
  EXPECT_EQ(rate().level, DiagnosticStatus::OK);
  // Longer than the window its rate is measured in.
  perceptions = false;
  run_for(1.5);
  perceptions = true;
  run_for(0.5);
  EXPECT_EQ(rate().level, DiagnosticStatus::OK) << rate().message;
}

TEST_F(ControllerNodeTest, WhenItDoesNotComputeTheRobotIsBrakedAtOnce)
{
  // (A message of this kind may have gone out less than a second ago, in another test.)
  std::this_thread::sleep_for(1100ms);
  easynav::testing::LogCapture log;
  // Perceptions of 50 ms at most, and a command timeout that never comes into it: what
  // brakes the robot is that its controller does not compute.
  auto node = active(
    with_controller().set("perceptions_max_age", 0.05).set("cmd_timeout", 10.0)
    .set("dummy.rt_freq", 1000.0).set("robot_limits.max_linear_acc", 1000.0)
    .set("robot_limits.max_linear_decel", 1000.0));
  std::optional<crom::Time> perceptions;
  node->set_perceptions_stamp([&](const easynav::NavState &) {return perceptions;});
  // (age of the perceptions, linear velocity) of what the robot was sent.
  std::vector<std::pair<double, double>> sent;
  // The sensors give data for 20 cycles and then die; the controller commands half a
  // metre per second while it computes.
  const auto drive = [&](int cycles, int with_data) {
      in_rt_cycles(
        *node, [&](crom::Cycle & cycle) {
          if (cycle.number() <= static_cast<std::uint64_t>(with_data)) {
            perceptions = cycle.now();
          }
          parts_->pose(cycle.now());
          parts_->plugin_commands(0.5, cycle.now());
          (void)node->cycle_rt(cycle);
          node->publish_cmd_vel_rt(cycle);
          if (cmd_vel_.updated()) {
            sent.emplace_back((cycle.now() - *perceptions).seconds(), cmd_vel_.get()->linear.x);
          }
        }, cycles);
    };
  drive(300, 20);
  ASSERT_FALSE(sent.empty());
  // It moved while its perceptions were recent...
  const auto moving = std::find_if(
    sent.begin(), sent.end(), [](const auto & s) {return std::abs(s.second - 0.5) < 1e-9;});
  ASSERT_NE(moving, sent.end());
  EXPECT_DOUBLE_EQ(sent.back().second, 0.0) << "and was braked";
  // ...and was braked in the cycle that found them too old, not after cmd_timeout.
  const auto stop = std::find_if(moving, sent.end(), [](const auto & s) {return s.second == 0.0;});
  ASSERT_NE(stop, sent.end());
  EXPECT_GT(stop->first, 0.05);
  for (auto it = moving; it != stop; ++it) {
    EXPECT_LE(it->first, 0.05) << "it never moved with older perceptions";
  }
  EXPECT_EQ(
    log.count({"The controller is held (its perceptions are too old): stopping the robot"}), 1u);

  // The recovery system may still move it: its commands do not need the controller.
  auto published = run(
    *node, 5, [&](crom::Cycle & cycle) {
      (void)node->cycle_rt(cycle);
      propose(VelocitySource::TAKEOVER, command(-0.1));
    });
  ASSERT_TRUE(published.back().has_value());
  EXPECT_NEAR(published.back()->linear.x, -0.1, 1e-9);
  ASSERT_NE(node->held_by(), nullptr);

  // The sensors are back: the controller commands again.
  sent.clear();
  drive(10, 10);
  ASSERT_FALSE(sent.empty());
  EXPECT_NEAR(sent.back().second, 0.5, 1e-9);
  EXPECT_EQ(node->held_by(), nullptr);
}

TEST_F(ControllerNodeTest, WithoutRecentPerceptionsTheRobotIsBrakedWithinItsLimits)
{
  // (A message of this kind may have gone out less than a second ago, in another test.)
  std::this_thread::sleep_for(1100ms);
  easynav::testing::LogCapture log;
  // Gentle decelerations: 0.2 m/s take 200 ms to stop.
  auto node = active(
    with_controller().set("perceptions_max_age", 0.1).set("cmd_timeout", 10.0)
    .set("dummy.rt_freq", 1000.0).set("robot_limits.max_linear_acc", 1000.0));
  std::optional<crom::Time> perceptions;
  node->set_perceptions_stamp([&](const easynav::NavState &) {return perceptions;});
  std::vector<double> speeds;
  bool held_seen = false;
  const auto start = std::chrono::steady_clock::now();
  in_rt_cycles(
    *node, [&](crom::Cycle & cycle) {
      // The sensors give data for 20 cycles and then stop.
      if (cycle.number() <= 20) {
        perceptions = cycle.now();
      }
      parts_->pose(cycle.now());
      parts_->plugin_commands(0.2, cycle.now());
      (void)node->cycle_rt(cycle);
      node->publish_cmd_vel_rt(cycle);
      held_seen = held_seen || node->held_by() != nullptr;
      if (held_seen && cmd_vel_.updated()) {
        speeds.push_back(cmd_vel_.get()->linear.x);
      }
    }, 700);
  const auto took = std::chrono::steady_clock::now() - start;
  ASSERT_TRUE(held_seen);
  EXPECT_STREQ(node->held_by(), "its perceptions are too old");
  ASSERT_GT(speeds.size(), 3u);
  double previous = 0.2;
  for (const double speed : speeds) {
    EXPECT_LE(speed, previous + 1e-12) << "it only brakes";
    EXPECT_LE(previous - speed, 1.0 * 0.1 + 1e-9) << "within the deceleration limit";
    previous = speed;
  }
  EXPECT_LT(speeds.front(), 0.2);
  EXPECT_GT(speeds.front(), 0.05) << "it does not stop dead";
  if (took > 500ms) {
    // (A ramp nobody renews ends when the smoother is within its tolerance of the target.)
    EXPECT_NEAR(speeds.back(), 0.0, 1e-6);
  }
  EXPECT_EQ(
    log.count({"The controller is held (its perceptions are too old): stopping the robot"}), 1u);
}

// ─── The command timeout when the time starts again (official CommandGuardTest) ──────────────

TEST_F(ControllerNodeTest, AZeroTargetNeverTimesOut)
{
  easynav::testing::LogCapture log;
  auto node = with_timeout(0.05);
  // Nothing ever proposed, for much longer than the timeout.
  auto seen = drive(*node, 150, [](std::size_t, crom::Cycle &) {});
  EXPECT_GT(seen.back().now - seen.front().now, crom::Duration::from_seconds(0.05));
  for (const auto & cycle : seen) {
    EXPECT_FALSE(cycle.published.has_value());
  }
  // A zero command, and then silence.
  seen = drive(
    *node, 150, [&](std::size_t n, crom::Cycle &) {
      if (n == 1) {propose(VelocitySource::CONTROLLER, command(0.0));}
    });
  EXPECT_GT(seen.back().now - seen.front().now, crom::Duration::from_seconds(0.05));
  std::size_t said = 0;
  for (const auto & cycle : seen) {
    if (!cycle.published) {continue;}
    ++said;
    EXPECT_EQ(*cycle.published, Twist());
  }
  EXPECT_LE(said, 1u) << "the zero, once at most";
  EXPECT_EQ(log.count({"No new velocity command"}, "ERROR"), 0u) <<
    "a robot at rest has nothing to expire";
  EXPECT_FALSE(parts_->cmd_vel_diagnostic());
}

TEST_F(ControllerNodeTest, AfterTheClockJumpsBackTheTimeoutCountsFromTheJump)
{
  const crom::Duration timeout = crom::Duration::from_seconds(0.3);
  auto node = with_timeout(0.3);
  // The controller commands for 10 cycles; 100 ms later the time starts again (a simulator
  // that restarts, a recording played from its start).
  std::optional<crom::Time> last_command;
  bool restarted = false;
  const auto seen = drive(
    *node, 600, [&](std::size_t n, crom::Cycle & cycle) {
      if (n <= 10) {
        propose(VelocitySource::CONTROLLER, command(0.5));
        last_command = cycle.now();
      } else if (!restarted && cycle.now() - *last_command >= crom::Duration::from_seconds(0.1)) {
        crom::clock::restart();
        restarted = true;
      }
    });
  const auto jumps = resets(seen);
  ASSERT_EQ(jumps.size(), 1u);
  const std::size_t jump = jumps.front();
  ASSERT_TRUE(seen[9].published.has_value());
  EXPECT_NEAR(seen[9].published->linear.x, 0.5, 1e-9);

  const auto stop = stopped(seen, 10);
  ASSERT_TRUE(stop.has_value()) << "held for ever after the jump";
  // Not stopped by the jump itself...
  ASSERT_GT(*stop, jump);
  for (std::size_t i = 10; i < *stop; ++i) {
    EXPECT_FALSE(seen[i].published.has_value()) << "cycle " << i << ": it went on at its command";
  }
  // ...but cmd_timeout after it: not earlier (by the time of before), and not later.
  EXPECT_GT(seen[*stop].now - seen[jump].now, timeout);
  EXPECT_LE(seen[*stop - 1].now - seen[jump].now, timeout);
  EXPECT_EQ(stopped(seen, *stop + 1), std::nullopt) << "said once";
}

TEST_F(ControllerNodeTest, RepeatedJumpsBackStillTimeOut)
{
  const crom::Duration timeout = crom::Duration::from_seconds(0.3);
  auto node = with_timeout(0.3);
  // Three times the time starts again, 100 ms after the command and after each other.
  std::optional<crom::Time> since;
  int restarts = 0;
  const auto seen = drive(
    *node, 900, [&](std::size_t n, crom::Cycle & cycle) {
      if (n <= 10) {
        propose(VelocitySource::CONTROLLER, command(0.5));
        since = cycle.now();
      } else if (restarts < 3 && cycle.now() - *since >= crom::Duration::from_seconds(0.1)) {
        crom::clock::restart();
        ++restarts;
        since = cycle.now();
      }
    });
  const auto jumps = resets(seen);
  ASSERT_EQ(jumps.size(), 3u);
  const std::size_t last = jumps.back();

  const auto stop = stopped(seen, 10);
  ASSERT_TRUE(stop.has_value()) << "held for ever after the jumps";
  ASSERT_GT(*stop, last) << "each jump starts the count again";
  for (std::size_t i = 10; i < *stop; ++i) {
    EXPECT_FALSE(seen[i].published.has_value()) << "cycle " << i << ": it went on at its command";
  }
  EXPECT_GT(seen[*stop].now - seen[last].now, timeout);
  EXPECT_LE(seen[*stop - 1].now - seen[last].now, timeout);
}

TEST_F(ControllerNodeTest, ACommandAfterTheJumpRestartsTheTimeout)
{
  const crom::Duration timeout = crom::Duration::from_seconds(0.3);
  auto node = with_timeout(0.3);
  // A new command comes in the cycle that finds the time started again.
  std::optional<crom::Time> last_command;
  bool restarted = false;
  const auto seen = drive(
    *node, 600, [&](std::size_t n, crom::Cycle & cycle) {
      if (n <= 10) {
        propose(VelocitySource::CONTROLLER, command(0.5));
        last_command = cycle.now();
      } else if (cycle.time_reset()) {
        propose(VelocitySource::CONTROLLER, command(0.3));
      } else if (!restarted && cycle.now() - *last_command >= crom::Duration::from_seconds(0.1)) {
        crom::clock::restart();
        restarted = true;
      }
    });
  const auto jumps = resets(seen);
  ASSERT_EQ(jumps.size(), 1u);
  const std::size_t jump = jumps.front();

  const auto stop = stopped(seen, 10);
  ASSERT_TRUE(stop.has_value());
  ASSERT_GT(*stop, jump + 1);
  // It is followed: the last thing the robot was sent before the stop is that command.
  std::optional<Twist> followed;
  for (std::size_t i = jump; i < *stop; ++i) {
    if (seen[i].published) {followed = seen[i].published;}
  }
  ASSERT_TRUE(followed.has_value());
  EXPECT_NEAR(followed->linear.x, 0.3, 1e-9);
  // And it expires cmd_timeout after it.
  EXPECT_GT(seen[*stop].now - seen[jump].now, timeout);
  EXPECT_LE(seen[*stop - 1].now - seen[jump].now, timeout);
}

// ─── The command timeout (official CommandGuardTest and ControllerNodeVelocityTest) ──────────

TEST_F(ControllerNodeTest, AHeldNonZeroTargetIsZeroedAfterTheTimeout)
{
  const crom::Duration timeout = crom::Duration::from_seconds(0.3);
  auto node = with_timeout(0.3);
  auto seen = drive(
    *node, 500, [&](std::size_t n, crom::Cycle &) {
      if (n <= 10) {propose(VelocitySource::CONTROLLER, command(0.5));}
    });
  // Kept up to the timeout, counted from the last command, and braked right after it.
  auto stop = stopped(seen, 10);
  ASSERT_TRUE(stop.has_value());
  EXPECT_GT(seen[*stop].now - seen[9].now, timeout);
  EXPECT_LE(seen[*stop - 1].now - seen[9].now, timeout);
  for (std::size_t i = 10; i < seen.size(); ++i) {
    // Followed without a word until then, and stopped without one after.
    EXPECT_EQ(seen[i].published.has_value(), i == *stop) << "cycle " << i;
  }

  // A new command ends it, and the timeout counts again from it.
  seen = drive(
    *node, 500, [&](std::size_t n, crom::Cycle &) {
      if (n == 1) {propose(VelocitySource::CONTROLLER, command(0.3));}
    });
  stop = stopped(seen, 1);
  ASSERT_TRUE(stop.has_value());
  ASSERT_GT(*stop, 1u);
  std::optional<Twist> followed;
  for (std::size_t i = 0; i < *stop; ++i) {
    if (seen[i].published) {followed = seen[i].published;}
  }
  ASSERT_TRUE(followed.has_value());
  EXPECT_NEAR(followed->linear.x, 0.3, 1e-9);
  EXPECT_GT(seen[*stop].now - seen[0].now, timeout);
  EXPECT_LE(seen[*stop - 1].now - seen[0].now, timeout);
}

TEST_F(ControllerNodeTest, AnySourceKeepsTheCommandAlive)
{
  const crom::Duration timeout = crom::Duration::from_seconds(0.3);
  const crom::Duration later = crom::Duration::from_seconds(0.2);
  auto node = with_timeout(0.3);
  // The controller, 200 ms later a takeover, 200 ms later an override, and then nobody.
  const std::vector<std::pair<VelocitySource, double>> script {
    {VelocitySource::CONTROLLER, 0.5}, {VelocitySource::TAKEOVER, 0.1},
    {VelocitySource::OVERRIDE, 0.2}};
  std::optional<crom::Time> last;
  std::size_t proposals = 0, last_cycle = 0;
  const auto seen = drive(
    *node, 900, [&](std::size_t n, crom::Cycle & cycle) {
      if (proposals == script.size() || (last && cycle.now() - *last < later)) {return;}
      propose(script[proposals].first, command(script[proposals].second));
      ++proposals;
      last = cycle.now();
      last_cycle = n - 1;
    });
  ASSERT_EQ(proposals, script.size());
  // Each one started the count again: the robot went on until cmd_timeout after the last.
  const auto stop = stopped(seen, 1);
  ASSERT_TRUE(stop.has_value());
  ASSERT_GT(*stop, last_cycle);
  ASSERT_TRUE(seen[last_cycle].published.has_value());
  EXPECT_DOUBLE_EQ(seen[last_cycle].published->linear.x, 0.2) << "an override, as it is";
  for (std::size_t i = last_cycle + 1; i < *stop; ++i) {
    EXPECT_FALSE(seen[i].published.has_value()) << "cycle " << i;
  }
  EXPECT_GT(seen[*stop].now - seen[last_cycle].now, timeout);
  EXPECT_LE(seen[*stop - 1].now - seen[last_cycle].now, timeout);
}

TEST_F(ControllerNodeTest, TheDefaultTimeoutStopsAStaleCommand)
{
  // cmd_timeout: half a second unless told otherwise.
  auto node = active(
    with_controller().set("robot_limits.max_linear_acc", 1e6)
    .set("robot_limits.max_linear_decel", 1e6));
  const auto seen = drive(
    *node, 900, [&](std::size_t n, crom::Cycle &) {
      if (n == 1) {propose(VelocitySource::CONTROLLER, command(0.5));}
    });
  const auto stop = stopped(seen, 1);
  ASSERT_TRUE(stop.has_value());
  ASSERT_GT(*stop, 1u);
  const crom::Duration timeout = crom::Duration::from_seconds(0.5);
  EXPECT_GT(seen[*stop].now - seen[0].now, timeout);
  EXPECT_LE(seen[*stop - 1].now - seen[0].now, timeout);
}

TEST_F(ControllerNodeTest, ReconfigurationStartsWithNoTimeoutState)
{
  const crom::Duration timeout = crom::Duration::from_seconds(0.05);
  for (const bool reconfigured : {false, true}) {
    auto node = with_timeout(0.05);
    // A command that expired.
    auto seen = drive(
      *node, 200, [&](std::size_t n, crom::Cycle &) {
        if (n <= 10) {propose(VelocitySource::CONTROLLER, command(0.5));}
      });
    ASSERT_TRUE(stopped(seen, 10).has_value());
    ASSERT_TRUE(parts_->cmd_vel_diagnostic());

    ASSERT_TRUE(easynav::make_transition(*node, crom::Transition::Deactivate));
    if (reconfigured) {
      ASSERT_TRUE(easynav::make_transition(*node, crom::Transition::Cleanup));
      ASSERT_TRUE(easynav::make_transition(*node, crom::Transition::Configure));
    }
    ASSERT_TRUE(easynav::make_transition(*node, crom::Transition::Activate));
    (void)cmd_vel_.updated();
    ASSERT_NE(cmd_vel_.get(), nullptr);
    ASSERT_EQ(*cmd_vel_.get(), Twist()) << "the stop of the deactivation";

    // Nothing of before: at rest, with nothing to say for longer than the timeout.
    seen = drive(*node, 100, [](std::size_t, crom::Cycle &) {});
    EXPECT_GT(seen.back().now - seen.front().now, timeout);
    EXPECT_TRUE(speeds(seen).empty());
    // The ERROR said before is still in the navigation state until commands flow.
    auto diag = parts_->cmd_vel_diagnostic();
    ASSERT_TRUE(diag);
    EXPECT_EQ(diag->level, DiagnosticStatus::ERROR);

    // It commands again, and its command expires as any other, counted from it.
    seen = drive(
      *node, 200, [&](std::size_t n, crom::Cycle &) {
        if (n <= 10) {propose(VelocitySource::CONTROLLER, command(0.5));}
      });
    ASSERT_TRUE(seen[9].published.has_value());
    EXPECT_NEAR(seen[9].published->linear.x, 0.5, 1e-9);
    const auto stop = stopped(seen, 10);
    ASSERT_TRUE(stop.has_value());
    EXPECT_GT(seen[*stop].now - seen[9].now, timeout);
    EXPECT_LE(seen[*stop - 1].now - seen[9].now, timeout);
    // And while it commands the diagnostic is OK again: no stale ERROR.
    seen = drive(
      *node, 5, [&](std::size_t, crom::Cycle &) {
        propose(VelocitySource::CONTROLLER, command(0.5));
      });
    diag = parts_->cmd_vel_diagnostic();
    ASSERT_TRUE(diag);
    EXPECT_EQ(diag->level, DiagnosticStatus::OK) << "no stale ERROR";
    node.reset();
  }
}

TEST_F(ControllerNodeTest, NoNewCommandsBrakesToZeroAfterTheTimeoutAndResumes)
{
  auto diagnostics = robot_.connect_in<DiagnosticArray>("diagnostics");
  auto node = active(
    with_official_limits().set("dummy.rt_freq", 100.0).set("cmd_timeout", 0.2));
  auto seen = drive(
    *node, 700, [&](std::size_t, crom::Cycle &) {
      propose(VelocitySource::CONTROLLER, command(1.0));
    });
  ASSERT_FALSE(speeds(seen).empty());
  ASSERT_NEAR(speeds(seen).back(), 1.0, 1e-9);
  EXPECT_FALSE(parts_->cmd_vel_diagnostic()) << "nothing to report while all is fine";
  EXPECT_EQ(diagnostics.get(), nullptr) << "nor on the topic";

  // The controller goes silent: still 1.0 before the timeout, then a ramp down to zero.
  seen = drive(*node, 700, [](std::size_t, crom::Cycle &) {});
  const auto sent = speeds(seen);
  ASSERT_GT(sent.size(), 3u);
  // (A ramp nobody renews ends when the smoother has reached its target, to its tolerance.)
  EXPECT_LT(std::abs(sent.back()), 1e-6);
  EXPECT_GT(sent.front(), 0.0) << "it must not stop dead in one step";
  expect_within_limits(seen, 2.0, 4.0);

  auto diag = parts_->cmd_vel_diagnostic();
  ASSERT_TRUE(diag);
  EXPECT_EQ(diag->level, DiagnosticStatus::ERROR);
  EXPECT_EQ(diag->name, "cmd_vel");
  EXPECT_EQ(diag->hardware_id, "controller_node");
  EXPECT_EQ(diag->message, "No new velocity command in 0.2 s: stopping");
  parts_->reader.begin_cycle();
  const auto group = parts_->reader.get_group_keys("diagnostics");
  EXPECT_EQ(std::count(group.begin(), group.end(), "diagnostics.cmd_vel"), 1);
  // The same on the topic "diagnostics".
  const auto * array = diagnostics.get();
  ASSERT_NE(array, nullptr);
  ASSERT_EQ(array->status.size(), 1u);
  EXPECT_EQ(array->status[0], *diag);

  // Commands again: it moves and the diagnostic goes back to OK.
  seen = drive(
    *node, 500, [&](std::size_t, crom::Cycle &) {
      propose(VelocitySource::CONTROLLER, command(0.5));
    });
  ASSERT_FALSE(speeds(seen).empty());
  EXPECT_NEAR(speeds(seen).back(), 0.5, 1e-9);
  diag = parts_->cmd_vel_diagnostic();
  ASSERT_TRUE(diag);
  EXPECT_EQ(diag->level, DiagnosticStatus::OK);
  EXPECT_EQ(diag->message, "Receiving velocity commands");
  array = diagnostics.get();
  ASSERT_NE(array, nullptr);
  ASSERT_EQ(array->status.size(), 1u);
  EXPECT_EQ(array->status[0], *diag);
  parts_->reader.begin_cycle();
  const auto keys = parts_->reader.get_group_keys("diagnostics");
  EXPECT_EQ(std::count(keys.begin(), keys.end(), "diagnostics.cmd_vel"), 1);
}

TEST_F(ControllerNodeTest, ZeroTimeoutDisablesIt)
{
  easynav::testing::LogCapture log;
  auto node = with_timeout(0.0);
  // One command and then nobody, for much longer than the default timeout.
  const auto seen = drive(
    *node, 900, [&](std::size_t n, crom::Cycle &) {
      if (n == 1) {propose(VelocitySource::CONTROLLER, command(0.5));}
    });
  ASSERT_GT(seen.back().now - seen.front().now, crom::Duration::from_seconds(0.6));
  EXPECT_EQ(stopped(seen, 1), std::nullopt) << "held for ever";
  ASSERT_NE(cmd_vel_.get(), nullptr);
  EXPECT_NEAR(cmd_vel_.get()->linear.x, 0.5, 1e-9);
  EXPECT_FALSE(parts_->cmd_vel_diagnostic());
  EXPECT_EQ(log.count({"No new velocity command"}, "ERROR"), 0u);
}

TEST_F(ControllerNodeTest, NegativeOrNonFiniteTimeoutsFailToConfigure)
{
  const double inf = std::numeric_limits<double>::infinity();
  for (const std::string name : {"cmd_timeout", "cmd_vel_keepalive_period"}) {
    for (const double bad : {-0.1, -1.0, inf, -inf}) {
      easynav::testing::LogCapture log;
      ControllerNode node(with_official_limits().set(name, bad).arguments());
      EXPECT_FALSE(easynav::make_transition(node, crom::Transition::Configure)) << name << bad;
      EXPECT_EQ(node.state(), State::Unconfigured) << name << " = " << bad;
      EXPECT_EQ(
        log.count(
          {"cmd_timeout (", "cmd_vel_keepalive_period (", "must be finite and >= 0"},
          "ERROR"), 1u);

      // Fixed, it configures.
      node.param(name, 0.0).set(0.0);
      EXPECT_TRUE(easynav::make_transition(node, crom::Transition::Configure)) << name;
      EXPECT_EQ(node.state(), State::Inactive) << name << " = " << bad;
    }
  }
}

// ─── The keepalive (official ControllerNodeVelocityTest) ─────────────────────────────────────

namespace
{
// The times between consecutive commands of `seen`, in seconds.
template<typename Seen>
std::vector<double> gaps(const std::vector<Seen> & seen)
{
  std::vector<double> between;
  std::optional<crom::Time> last;
  for (const auto & cycle : seen) {
    if (!cycle.published) {continue;}
    if (last) {between.push_back((cycle.now - *last).seconds());}
    last = cycle.now;
  }
  return between;
}
}  // namespace

TEST_F(ControllerNodeTest, WithoutAKeepaliveAHeldCommandIsNotRepublished)
{
  // The default: cmd_vel_keepalive_period is 0.
  auto node = with_timeout(0.0);
  auto seen = drive(
    *node, 20, [&](std::size_t, crom::Cycle &) {
      propose(VelocitySource::CONTROLLER, command(1.0));
    });
  ASSERT_NEAR(speeds(seen).back(), 1.0, 1e-9);
  seen = drive(*node, 300, [](std::size_t, crom::Cycle &) {});
  EXPECT_TRUE(speeds(seen).empty());
  // And what was said stays good for its readers.
  ASSERT_NE(cmd_vel_.get(), nullptr);
  EXPECT_DOUBLE_EQ(cmd_vel_.get()->linear.x, 1.0);
}

TEST_F(ControllerNodeTest, KeepaliveRepublishesTheHeldCommand)
{
  auto node = active(
    with_official_limits().set("cmd_timeout", 0.0).set("cmd_vel_keepalive_period", 0.05));
  auto seen = drive(
    *node, 700, [&](std::size_t, crom::Cycle &) {
      propose(VelocitySource::CONTROLLER, command(1.0));
    });
  ASSERT_NEAR(speeds(seen).back(), 1.0, 1e-9);
  const double held = speeds(seen).back();

  // ~0.5 s with nothing new: republished every 0.05 s, not every cycle.
  seen = drive(*node, 500, [](std::size_t, crom::Cycle &) {});
  const auto sent = speeds(seen);
  const double span = (seen.back().now - seen.front().now).seconds();
  EXPECT_GE(sent.size(), 5u);
  EXPECT_LE(sent.size(), static_cast<std::size_t>(span / 0.05) + 2) << "only when due";
  for (const auto v : sent) {
    EXPECT_DOUBLE_EQ(v, held);
  }
  for (const double gap : gaps(seen)) {
    EXPECT_GE(gap, 0.05) << "not before it is due";
  }
}

TEST_F(ControllerNodeTest, KeepalivePublishesZeroAtRest)
{
  auto node = active(with_official_limits().set("cmd_vel_keepalive_period", 0.05));
  const auto seen = drive(*node, 300, [](std::size_t, crom::Cycle &) {});
  const auto sent = speeds(seen);
  EXPECT_GE(sent.size(), 3u);
  ASSERT_TRUE(seen.front().published.has_value()) << "due from the first cycle";
  for (const auto & cycle : seen) {
    if (cycle.published) {
      EXPECT_EQ(*cycle.published, Twist());
    }
  }
  for (const double gap : gaps(seen)) {
    EXPECT_GE(gap, 0.05);
  }
  EXPECT_FALSE(parts_->cmd_vel_diagnostic()) << "a keepalive is not a problem";
}

TEST_F(ControllerNodeTest, AtRestTheKeepaliveStillRepublishesTheRestampedZero)
{
  auto node = active(with_official_limits().set("cmd_vel_keepalive_period", 0.05));
  const auto seen = drive(
    *node, 300, [&](std::size_t, crom::Cycle & cycle) {
      auto stop = command(0.0);
      stop.header.stamp = easynav::to_stamp(cycle.now());
      propose(VelocitySource::CONTROLLER, stop);
    });
  const auto sent = speeds(seen);
  const double span = (seen.back().now - seen.front().now).seconds();
  EXPECT_GE(sent.size(), 3u);
  EXPECT_LE(sent.size(), static_cast<std::size_t>(span / 0.05) + 2) <<
    "only when the keepalive is due";
  for (const auto v : sent) {
    EXPECT_DOUBLE_EQ(v, 0.0);
  }
}

TEST_F(ControllerNodeTest, TheKeepaliveGoesOnAfterATimeoutAndWhilePausedOrInhibited)
{
  auto node = active(
    with_controller().set("dummy.rt_freq", 100.0).set("cmd_timeout", 0.05)
    .set("cmd_vel_keepalive_period", 0.02).set("robot_limits.max_linear_acc", 1e6)
    .set("robot_limits.max_linear_decel", 1e6));
  // A command that expires: the stop is said again and again.
  auto seen = drive(
    *node, 300, [&](std::size_t n, crom::Cycle &) {
      if (n <= 10) {propose(VelocitySource::CONTROLLER, command(0.5));}
    });
  const auto stop = stopped(seen, 10);
  ASSERT_TRUE(stop.has_value());
  std::size_t zeros = 0;
  for (std::size_t i = *stop; i < seen.size(); ++i) {
    if (!seen[i].published) {continue;}
    EXPECT_EQ(*seen[i].published, Twist()) << "timed out: never the stale command again";
    ++zeros;
  }
  EXPECT_GE(zeros, 3u);

  for (const bool paused : {true, false}) {
    paused ? parts_->pause(true) : parts_->inhibit(true);
    seen = drive(
      *node, 150, [&](std::size_t, crom::Cycle &) {
        propose(VelocitySource::CONTROLLER, command(0.5));
      });
    ASSERT_GE(speeds(seen).size(), 3u);
    for (std::size_t i = 100; i < seen.size(); ++i) {
      if (seen[i].published) {
        EXPECT_EQ(*seen[i].published, Twist());
      }
    }
    paused ? parts_->pause(false) : parts_->inhibit(false);
  }
}

TEST_F(ControllerNodeTest, ReceiverDetectsThatCommandsStopped)
{
  // E.g. the RT cycle hangs: with a keepalive each command is good for twice its period.
  auto node = active(with_official_limits().set("cmd_vel_keepalive_period", 0.05));
  auto seen = drive(*node, 200, [](std::size_t, crom::Cycle &) {});
  ASSERT_GE(speeds(seen).size(), 2u);
  EXPECT_NE(cmd_vel_.get(), nullptr) << "commands keep arriving in time";

  std::this_thread::sleep_for(300ms);  // No RT cycles.
  EXPECT_EQ(cmd_vel_.get(), nullptr) << "the last command is not good any more";

  // Cycles again: commands again.
  seen = drive(*node, 100, [](std::size_t, crom::Cycle &) {});
  EXPECT_NE(cmd_vel_.get(), nullptr);
}

TEST_F(ControllerNodeTest, AfterTheTimeStartsAgainTheKeepaliveIsDueAtOnce)
{
  auto node = active(
    with_official_limits().set("cmd_timeout", 0.0).set("cmd_vel_keepalive_period", 2.0));
  bool restarted = false;
  const auto seen = drive(
    *node, 150, [&](std::size_t n, crom::Cycle &) {
      // Some 50 ms after the first keepalive, long before the next one.
      if (n == 50 && !restarted) {
        crom::clock::restart();
        restarted = true;
      }
    });
  const auto jumps = resets(seen);
  ASSERT_EQ(jumps.size(), 1u);
  ASSERT_TRUE(seen.front().published.has_value());
  for (std::size_t i = 1; i < jumps.front(); ++i) {
    EXPECT_FALSE(seen[i].published.has_value()) << "cycle " << i;
  }
  EXPECT_TRUE(seen[jumps.front()].published.has_value()) << "not a period of the time before";
}

// ─── Smoothing, end to end (official ControllerNodeVelocityTest) ─────────────────────────────

TEST_F(ControllerNodeTest, ControllerAskingToStopDeadIsBrakedWithinTheDecelerationLimit)
{
  // What makes a robot "stick": its controller jumps from its speed to zero.
  auto node = active(with_official_limits());
  auto seen = drive(
    *node, 400, [&](std::size_t, crom::Cycle &) {
      propose(VelocitySource::CONTROLLER, command(0.6));  // 300 ms at 2 m/s2
    });
  ASSERT_FALSE(speeds(seen).empty());
  ASSERT_DOUBLE_EQ(speeds(seen).back(), 0.6);
  expect_within_limits(seen, 2.0, 4.0);

  seen = drive(
    *node, 300, [&](std::size_t, crom::Cycle &) {
      propose(VelocitySource::CONTROLLER, command(0.0));  // 150 ms at 4 m/s2
    });
  const auto sent = speeds(seen);
  ASSERT_GT(sent.size(), 3u);
  EXPECT_GT(sent.front(), 0.0) << "it must not stop dead in one step";
  EXPECT_DOUBLE_EQ(sent.back(), 0.0);
  for (std::size_t i = 1; i < sent.size(); ++i) {
    EXPECT_LE(sent[i], sent[i - 1]);
  }
  expect_within_limits(seen, 2.0, 4.0);
}

TEST_F(ControllerNodeTest, KeepsRampingWithoutNewCommandsAndThenStopsPublishing)
{
  // (Within cmd_timeout, half a second: with no timeout a node is not configured.)
  const crom::Duration timeout = crom::Duration::from_seconds(0.5);
  auto node = active(with_official_limits());
  // A single command, and then no new ones: 100 ms at 2 m/s2.
  const auto seen = drive(
    *node, 300, [&](std::size_t n, crom::Cycle &) {
      if (n == 1) {propose(VelocitySource::CONTROLLER, command(0.2));}
    });
  // (A ramp nobody renews ends when the smoother is within its tolerance of the target.)
  std::optional<std::size_t> reached;
  for (std::size_t i = 0; i < seen.size() && !reached; ++i) {
    if (seen[i].published && std::abs(seen[i].published->linear.x - 0.2) < 1e-6) {reached = i;}
  }
  ASSERT_TRUE(reached.has_value()) << "the ramp still reaches it";
  ASSERT_GT(*reached, 3u);
  double previous = 0.0;
  for (std::size_t i = 0; i <= *reached; ++i) {
    ASSERT_TRUE(seen[i].published.has_value()) << "cycle " << i << ": it keeps ramping";
    EXPECT_GE(seen[i].published->linear.x, previous);
    previous = seen[i].published->linear.x;
  }
  expect_within_limits(seen, 2.0, 4.0);
  // Target reached and nothing new: nothing else is published.
  std::size_t quiet = 0;
  for (std::size_t i = *reached + 1; i < seen.size(); ++i) {
    if (seen[i].now - seen[0].now > timeout) {break;}
    EXPECT_FALSE(seen[i].published.has_value()) << "cycle " << i;
    ++quiet;
  }
  EXPECT_GT(quiet, 20u);
}

TEST_F(ControllerNodeTest, TakeoverIsPreferredAndSmoothedThenControlReturns)
{
  auto node = active(with_official_limits());
  auto seen = drive(
    *node, 300, [&](std::size_t, crom::Cycle &) {
      propose(VelocitySource::CONTROLLER, command(0.4));
    });
  ASSERT_FALSE(speeds(seen).empty());
  ASSERT_DOUBLE_EQ(speeds(seen).back(), 0.4);

  // A takeover (a recovery backing up) wins over the controller, within the limits.
  seen = drive(
    *node, 300, [&](std::size_t, crom::Cycle &) {
      propose(VelocitySource::CONTROLLER, command(0.4));
      propose(VelocitySource::TAKEOVER, command(-0.2));
    });
  auto sent = speeds(seen);
  ASSERT_GT(sent.size(), 3u);
  EXPECT_GT(sent.front(), 0.0) << "smoothed: no jump to the command of the takeover";
  EXPECT_DOUBLE_EQ(sent.back(), -0.2);
  expect_within_limits(seen, 2.0, 4.0);

  // The takeover ends: the command of the controller applies again, also in a ramp.
  seen = drive(
    *node, 400, [&](std::size_t, crom::Cycle &) {
      propose(VelocitySource::CONTROLLER, command(0.4));
    });
  sent = speeds(seen);
  ASSERT_GT(sent.size(), 3u);
  EXPECT_LE(sent.front(), 0.0) << "no sign jump: through zero first";
  EXPECT_DOUBLE_EQ(sent.back(), 0.4);
  expect_within_limits(seen, 2.0, 4.0);
}

TEST_F(ControllerNodeTest, PublishesTheVerticalVelocityWithinItsLimits)
{
  auto node = active(
    with_official_limits().set("robot_limits.max_vertical_vel", 0.6)
    .set("robot_limits.max_vertical_acc", 1.0));
  auto up = command(0.0);
  up.twist.linear.z = 2.0;
  const auto seen = drive(
    *node, 800, [&](std::size_t, crom::Cycle &) {propose(VelocitySource::CONTROLLER, up);});
  const Seen * previous = nullptr;
  std::size_t sent = 0;
  for (const auto & cycle : seen) {
    if (!cycle.published) {continue;}
    ++sent;
    EXPECT_LE(cycle.published->linear.z, 0.6 + 1e-12);
    if (previous != nullptr) {
      const double dt = (cycle.now - previous->now).seconds();
      const double dz = cycle.published->linear.z - previous->published->linear.z;
      EXPECT_GE(dz, 0.0);
      EXPECT_LE(dz, 1.0 * dt + 1e-6) << "max_vertical_acc";
    }
    previous = &cycle;
  }
  ASSERT_GT(sent, 10u);
  EXPECT_NEAR(previous->published->linear.z, 0.6, 1e-9) << "max_vertical_vel";
}

// ─── The robot limits (official ControllerNodeVelocityTest) ──────────────────────────────────

TEST_F(ControllerNodeTest, SetRobotLimitsAppliesToTheSmoother)
{
  auto node = active(with_official_limits());
  auto limits = node->get_robot_limits();
  limits.max_linear_vel = 0.3;
  node->set_robot_limits(limits);
  EXPECT_DOUBLE_EQ(node->get_robot_limits().max_linear_vel, 0.3);

  const auto published = run(
    *node, 300, [&](crom::Cycle &) {propose(VelocitySource::CONTROLLER, command(5.0));});
  ASSERT_TRUE(published.back().has_value());
  EXPECT_DOUBLE_EQ(published.back()->linear.x, 0.3);
}

TEST_F(ControllerNodeTest, ControllerPluginsQueryTheRobotLimitsFromTheNode)
{
  auto node = active(with_limits_reader(with_official_limits()));
  const auto given = limits_given(*node, *parts_);
  for (const auto & limits : {given.at_initialize, given.in_update}) {
    EXPECT_DOUBLE_EQ(limits.max_linear_vel, 1.0);
    EXPECT_DOUBLE_EQ(limits.min_linear_vel, -0.2);
    EXPECT_DOUBLE_EQ(limits.max_angular_vel, 1.5);
    EXPECT_DOUBLE_EQ(limits.max_linear_acc, 2.0);
    EXPECT_DOUBLE_EQ(limits.max_linear_decel, 4.0);
    EXPECT_DOUBLE_EQ(limits.max_angular_acc, 3.0);
    EXPECT_DOUBLE_EQ(limits.max_angular_decel, 6.0);
  }

  // Outside a controller node (a plain component of a test), the defaults.
  crom::Component plain("plain_parent", "/", Parameters().arguments());
  LimitsReadingController orphan;
  easynav::testing::initialize(orphan, plain, "limits_reader");
  EXPECT_DOUBLE_EQ(orphan.get_robot_limits().max_linear_vel, RobotLimits().max_linear_vel);
}

TEST_F(ControllerNodeTest, ConfiguredLateralLimitsAreTheirOwn)
{
  auto node = active(
    with_limits_reader(with_official_limits()).set("robot_limits.max_lateral_vel", 0.3)
    .set("robot_limits.max_lateral_decel", RobotLimits().max_lateral_decel));
  const auto given = limits_given(*node, *parts_);
  for (const auto & limits : {given.at_initialize, given.in_update}) {
    EXPECT_DOUBLE_EQ(limits.max_lateral_vel, 0.3);
    EXPECT_DOUBLE_EQ(limits.max_lateral_acc, 2.0) << "not configured: max_linear_acc";
    EXPECT_DOUBLE_EQ(limits.max_lateral_decel, RobotLimits().max_lateral_decel) <<
      "given, even if default";
  }
  EXPECT_DOUBLE_EQ(node->get_robot_limits().max_lateral_vel, 0.3);
  EXPECT_TRUE(node->is_robot_limit_configured("max_lateral_vel"));
  EXPECT_TRUE(node->is_robot_limit_configured("max_lateral_decel"));
  EXPECT_FALSE(node->is_robot_limit_configured("max_lateral_acc"));

  // Zero: a robot that cannot move sideways.
  ControllerNode diff(with_official_limits().set("robot_limits.max_lateral_vel", 0.0).arguments());
  EXPECT_TRUE(easynav::make_transition(diff, crom::Transition::Configure));
  EXPECT_EQ(diff.state(), State::Inactive);
  EXPECT_DOUBLE_EQ(diff.get_robot_limits().max_lateral_vel, 0.0);
}

TEST_F(ControllerNodeTest, ConfiguredVerticalLimitsAndTurningRadiusReachThePlugins)
{
  auto node = active(
    with_limits_reader(with_official_limits()).set("robot_limits.max_vertical_vel", 1.5)
    .set("robot_limits.max_vertical_acc", 0.8).set("robot_limits.max_vertical_decel", 1.2)
    .set("robot_limits.min_turning_radius", 4.5));
  const auto given = limits_given(*node, *parts_);
  for (const auto & limits : {given.at_initialize, given.in_update, node->get_robot_limits()}) {
    EXPECT_DOUBLE_EQ(limits.max_vertical_vel, 1.5);
    EXPECT_DOUBLE_EQ(limits.max_vertical_acc, 0.8);
    EXPECT_DOUBLE_EQ(limits.max_vertical_decel, 1.2);
    EXPECT_DOUBLE_EQ(limits.min_turning_radius, 4.5);
  }
  EXPECT_TRUE(node->is_robot_limit_configured("min_turning_radius"));
  EXPECT_TRUE(node->is_robot_limit_configured("max_vertical_vel"));
}

TEST_F(ControllerNodeTest, ReconfigureRestoresTheConfiguredLimits)
{
  // Limits changed with set_robot_limits() (deprecated values) last until the next configure.
  ControllerNode node(with_official_limits().arguments());
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure));
  auto limits = node.get_robot_limits();
  limits.max_linear_vel = 0.1;
  node.set_robot_limits(limits);
  EXPECT_DOUBLE_EQ(node.get_robot_limits().max_linear_vel, 0.1);

  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Cleanup));
  EXPECT_DOUBLE_EQ(node.get_robot_limits().max_linear_vel, 0.1) << "until it is configured";
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure));
  EXPECT_DOUBLE_EQ(node.get_robot_limits().max_linear_vel, 1.0);
}

TEST_F(ControllerNodeTest, ZeroVelocityLimitsAreValid)
{
  // A robot that cannot reverse, or that only turns in place.
  ControllerNode node(
    with_official_limits().set("robot_limits.max_linear_vel", 0.0)
    .set("robot_limits.min_linear_vel", 0.0).set("robot_limits.max_angular_vel", 0.0)
    .set("robot_limits.max_linear_acc", 1e-6).arguments());
  EXPECT_TRUE(easynav::make_transition(node, crom::Transition::Configure));
  EXPECT_EQ(node.state(), State::Inactive);
  EXPECT_DOUBLE_EQ(node.get_robot_limits().max_linear_vel, 0.0);
}

// ─── Deprecated limits of a controller (official ControllerNodeVelocityTest) ─────────────────

TEST_F(ControllerNodeTest, DeprecatedLimitsApplyWhenRobotLimitsAreNotConfigured)
{
  ControllerNode node(
    with_limits_reader().set("ctrl.old_max_speed", 0.8).set("ctrl.old_max_acc", 1.5).arguments());
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure));
  // What the node enforces (the smoother), since its controller initialized.
  EXPECT_DOUBLE_EQ(node.get_robot_limits().max_linear_vel, 0.8);
  EXPECT_DOUBLE_EQ(node.get_robot_limits().max_linear_acc, 1.5);
  EXPECT_FALSE(node.param_given("ctrl.old_max_turn"));

  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Activate));
  Parts parts(node);
  const auto given = limits_given(node, parts);
  for (const auto & limits : {given.at_initialize, given.in_update, node.get_robot_limits()}) {
    EXPECT_DOUBLE_EQ(limits.max_linear_vel, 0.8);
    EXPECT_DOUBLE_EQ(limits.max_linear_acc, 1.5);
    EXPECT_DOUBLE_EQ(limits.max_angular_vel, RobotLimits().max_angular_vel) <<
      "not configured under its old name either: default";
  }
}

TEST_F(ControllerNodeTest, DeprecatedLinearLimitsReachTheUnconfiguredLateralOnes)
{
  ControllerNode node(
    with_limits_reader().set("ctrl.old_max_speed", 0.8).set("ctrl.old_max_acc", 1.5)
    .set("robot_limits.max_lateral_acc", 0.2).arguments());
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure));
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Activate));
  Parts parts(node);
  const auto given = limits_given(node, parts);
  for (const auto & limits : {given.at_initialize, given.in_update, node.get_robot_limits()}) {
    EXPECT_DOUBLE_EQ(limits.max_lateral_vel, 0.8);
    EXPECT_DOUBLE_EQ(limits.max_lateral_acc, 0.2) << "configured: kept";
  }
}

TEST_F(ControllerNodeTest, RobotLimitsTakePrecedenceOverDeprecatedOnes)
{
  ControllerNode node(
    with_limits_reader().set("robot_limits.max_linear_vel", 0.6).set("ctrl.old_max_speed", 0.8)
    .set("ctrl.old_max_turn", 2.0).arguments());
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure));
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Activate));
  Parts parts(node);
  const auto given = limits_given(node, parts);
  for (const auto & limits : {given.at_initialize, given.in_update, node.get_robot_limits()}) {
    EXPECT_DOUBLE_EQ(limits.max_linear_vel, 0.6) << "both given: the new one wins";
    EXPECT_DOUBLE_EQ(limits.max_angular_vel, 2.0) << "only the old one given: applied";
  }
}

TEST_F(ControllerNodeTest, DeprecatedLimitsSurviveReconfiguration)
{
  ControllerNode node(with_limits_reader().set("ctrl.old_max_speed", 0.8).arguments());
  Parts parts(node);
  for (int i = 0; i < 3; ++i) {
    // Configuring reads "robot_limits" again, and the controller applies its own again.
    ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure)) << "round " << i;
    EXPECT_DOUBLE_EQ(node.get_robot_limits().max_linear_vel, 0.8) << "round " << i;
    ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Activate)) << "round " << i;
    const auto given = limits_given(node, parts);
    EXPECT_DOUBLE_EQ(given.at_initialize.max_linear_vel, 0.8) << "round " << i;
    EXPECT_DOUBLE_EQ(given.in_update.max_linear_vel, 0.8) << "round " << i;
    EXPECT_DOUBLE_EQ(node.get_robot_limits().max_linear_vel, 0.8) << "round " << i;
    ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Deactivate)) << "round " << i;
    ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Cleanup)) << "round " << i;
  }
}

TEST_F(ControllerNodeTest, DeprecatedLimitsOutsideAControllerNode)
{
  crom::Component plain(
    "plain_legacy_parent", "/", Parameters().set("ctrl.old_max_speed", 0.8).arguments());
  LimitsReadingController controller;
  easynav::testing::initialize(controller, plain, "ctrl");
  const auto limits = controller.get_robot_limits(kLegacy);
  EXPECT_DOUBLE_EQ(limits.max_linear_vel, 0.8);
  EXPECT_DOUBLE_EQ(limits.max_linear_acc, RobotLimits().max_linear_acc) << "not given";
  EXPECT_DOUBLE_EQ(limits.max_angular_vel, RobotLimits().max_angular_vel);
}

// ─── Its life cycle and its controllers (official ControllerNodeTestCase) ────────────────────

TEST_F(ControllerNodeTest, controller_change_takes_effect_after_cleanup_and_configure)
{
  ControllerNode node(two_controllers().arguments());
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure));
  EXPECT_EQ(node.get_loaded_controller(), "first_ctrl");

  // Changed while it is configured: nothing happens until it is configured again.
  use_controller(node, "second_ctrl");
  EXPECT_EQ(node.get_loaded_controller(), "first_ctrl");
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Cleanup));
  ASSERT_EQ(node.state(), State::Unconfigured);
  EXPECT_EQ(node.get_loaded_controller(), "");
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure));
  ASSERT_EQ(node.state(), State::Inactive);
  EXPECT_EQ(node.get_loaded_controller(), "second_ctrl");

  // And the new one computes.
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Activate));
  ASSERT_EQ(node.state(), State::Active);
  Parts parts(node);
  in_rt_cycles(
    node, [&](crom::Cycle & cycle) {
      parts.pose(cycle.now());
      parts.plugin_commands(0.4, cycle.now());
      EXPECT_TRUE(node.cycle_rt(cycle).has_value());
      EXPECT_EQ(node.held_by(), nullptr);
    });
}

TEST_F(ControllerNodeTest, controller_change_while_unconfigured_and_switch_back)
{
  ControllerNode node(two_controllers().arguments());
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure));
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Cleanup));
  ASSERT_EQ(node.state(), State::Unconfigured);

  use_controller(node, "second_ctrl");
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure));
  ASSERT_EQ(node.state(), State::Inactive);
  EXPECT_EQ(node.get_loaded_controller(), "second_ctrl");

  // Back to the first one: its parameters were read before and must not clash.
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Cleanup));
  use_controller(node, "first_ctrl");
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure));
  ASSERT_EQ(node.state(), State::Inactive);
  EXPECT_EQ(node.get_loaded_controller(), "first_ctrl");
}

TEST_F(ControllerNodeTest, parameters_of_not_yet_loaded_controller_come_from_overrides)
{
  ControllerNode node(two_controllers().set("second_ctrl.cycle_time_rt", 0.5).arguments());
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure));
  // Given, but not declared until its controller is loaded; nothing else is affected.
  EXPECT_FALSE(node.param_values().contains("second_ctrl.cycle_time_rt"));
  EXPECT_DOUBLE_EQ(node.param("first_ctrl.cycle_time_rt", 0.0).get(), 0.0);

  use_controller(node, "second_ctrl");
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Cleanup));
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure));
  EXPECT_EQ(node.get_loaded_controller(), "second_ctrl");
  // The plugin declared it now, and the value it was given is the one it starts with.
  ASSERT_TRUE(node.param_values().contains("second_ctrl.cycle_time_rt"));
  EXPECT_DOUBLE_EQ(node.param("second_ctrl.cycle_time_rt", 0.0).get(), 0.5);
}

TEST_F(ControllerNodeTest, controller_parameters_keep_runtime_value_after_cleanup)
{
  ControllerNode node(two_controllers().set("first_ctrl.cycle_time_rt", 0.5).arguments());
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure));
  EXPECT_DOUBLE_EQ(node.param("first_ctrl.cycle_time_rt", 0.0).get(), 0.5);
  node.param("first_ctrl.cycle_time_rt", 0.0).set(0.9);

  // Its parameters stay after a cleanup, and the next load of the controller uses them.
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Cleanup));
  ASSERT_EQ(node.state(), State::Unconfigured);
  EXPECT_EQ(
    node.param("first_ctrl.plugin", std::string()).get(), "easynav_controller/DummyController");
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure));
  ASSERT_EQ(node.state(), State::Inactive);
  EXPECT_EQ(node.get_loaded_controller(), "first_ctrl");
  EXPECT_DOUBLE_EQ(node.param("first_ctrl.cycle_time_rt", 0.0).get(), 0.9);
}

TEST_F(ControllerNodeTest, failed_configure_can_be_retried_with_another_controller)
{
  ControllerNode node(
    Parameters().set("controller_types", std::vector<std::string>{"broken_ctrl"})
    .set("broken_ctrl.plugin", "easynav_controller/NoSuchController")
    .set("first_ctrl.plugin", "easynav_controller/DummyController").arguments());
  EXPECT_FALSE(easynav::make_transition(node, crom::Transition::Configure));
  ASSERT_EQ(node.state(), State::Unconfigured);
  EXPECT_EQ(node.get_loaded_controller(), "");

  use_controller(node, "first_ctrl");
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure));
  ASSERT_EQ(node.state(), State::Inactive);
  EXPECT_EQ(node.get_loaded_controller(), "first_ctrl");
}

TEST_F(ControllerNodeTest, lifecycle_shutdown_from_inactive)
{
  // Without a controller, as official, and with one.
  for (const auto & parameters : {Parameters(), with_controller()}) {
    ControllerNode node(parameters.arguments());
    ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure));
    ASSERT_EQ(node.state(), State::Inactive);
    easynav::make_transition(node, crom::Transition::Shutdown);
    EXPECT_EQ(node.state(), State::Finalized);
    EXPECT_EQ(node.get_loaded_controller(), "");
  }
}

// ─── The safety channel ──────────────────────────────────────────────────────────────────────

TEST_F(ControllerNodeTest, SafelyLimitedSpeedLimitsTheLateralVelocityToo)
{
  RobotLimits limits;
  limits.max_lateral_vel = 0.8;
  easynav::SafetyChannelState state;
  state.max_linear_vel = 0.25;
  EXPECT_DOUBLE_EQ(easynav::limited_by(limits, state).max_lateral_vel, 0.25);
  state.max_linear_vel = 2.0;
  EXPECT_DOUBLE_EQ(easynav::limited_by(limits, state).max_lateral_vel, 0.8);
}

TEST_F(ControllerNodeTest, SafelyLimitedSpeedLimitsTheVerticalVelocityToo)
{
  RobotLimits limits;
  limits.max_vertical_vel = 1.5;
  easynav::SafetyChannelState state;
  state.max_linear_vel = 0.25;
  EXPECT_DOUBLE_EQ(easynav::limited_by(limits, state).max_vertical_vel, 0.25);
  state.max_linear_vel = 2.0;
  EXPECT_DOUBLE_EQ(easynav::limited_by(limits, state).max_vertical_vel, 1.5);
  limits.max_vertical_vel = 0.0;
  EXPECT_DOUBLE_EQ(easynav::limited_by(limits, state).max_vertical_vel, 0.0);
}

// The official fixture: 1 m/s, reached at 2 m/s2 and braked at 4 m/s2.
class ControllerNodeSafetyChannelTest : public ControllerNodeTest
{
protected:
  static easynav::SafetyChannelState protective_stop(bool lost = false)
  {
    easynav::SafetyChannelState state;
    state.protective_stop = true;
    state.status_lost = lost;
    return state;
  }

  static easynav::SafetyChannelState speed_limit(double linear, double angular)
  {
    easynav::SafetyChannelState state;
    state.max_linear_vel = linear;
    state.max_angular_vel = angular;
    return state;
  }

  // Cycles with the controller commanding `vx` in each.
  std::vector<Seen> commanding(ControllerNode & node, double vx, int cycles)
  {
    return drive(
      node, cycles, [&](std::size_t, crom::Cycle &) {
        propose(VelocitySource::CONTROLLER, command(vx));
      });
  }

  // (Half a second to 1 m/s at 2 m/s2.)
  void reach(ControllerNode & node, double vx)
  {
    const auto sent = speeds(commanding(node, vx, 700));
    ASSERT_FALSE(sent.empty());
    ASSERT_DOUBLE_EQ(sent.back(), vx);
  }

  static void expect_all_zero(const std::vector<double> & sent)
  {
    for (const double v : sent) {
      EXPECT_EQ(v, 0.0);
    }
  }
};

TEST_F(ControllerNodeSafetyChannelTest, AProtectiveStopCommandsZeroAtOnceAndResumesFromZero)
{
  auto node = active(with_official_limits());
  reach(*node, 1.0);

  // The safety channel stops the robot: zero at once, not a ramp from 1.0.
  parts_->safety(protective_stop());
  auto seen = commanding(*node, 1.0, 50);
  ASSERT_FALSE(seen.empty());
  ASSERT_TRUE(seen.front().published) << "in the first cycle";
  expect_all_zero(speeds(seen));

  // Released: from zero, within the acceleration limit.
  parts_->safety(easynav::SafetyChannelState());
  seen = commanding(*node, 1.0, 700);
  const auto sent = speeds(seen);
  ASSERT_GT(sent.size(), 3u);
  EXPECT_LE(sent.front(), 2.0 * 0.1 + 1e-6) << "one step of the ramp at most, not back to 1.0";
  EXPECT_DOUBLE_EQ(sent.back(), 1.0);
  expect_within_limits(seen, 2.0, 4.0);
}

TEST_F(ControllerNodeSafetyChannelTest, AProtectiveStopIsPublishedEvenWithoutCommands)
{
  auto node = active(with_official_limits().set("cmd_timeout", 0.0));
  reach(*node, 1.0);

  // A stop with no source commanding (e.g. the controller died): the zero still goes out.
  parts_->safety(protective_stop());
  const auto sent = speeds(drive(*node, 20, [](std::size_t, crom::Cycle &) {}));
  ASSERT_EQ(sent.size(), 1u) << "once";
  EXPECT_EQ(sent.front(), 0.0);
}

TEST_F(ControllerNodeSafetyChannelTest, NoSourceMovesTheRobotDuringAProtectiveStop)
{
  auto node = active(with_official_limits());
  parts_->safety(protective_stop(true));
  const auto seen = drive(
    *node, 50, [&](std::size_t, crom::Cycle &) {
      propose(VelocitySource::CONTROLLER, command(1.0));
      propose(VelocitySource::TAKEOVER, command(-0.1));
      propose(VelocitySource::OVERRIDE, command(0.2));
    });
  ASSERT_FALSE(speeds(seen).empty());
  expect_all_zero(speeds(seen));
}

TEST_F(ControllerNodeSafetyChannelTest, ASpeedLimitCutsTheLimitsAndIsReachedBraking)
{
  auto node = active(with_official_limits());
  reach(*node, 1.0);

  parts_->safety(speed_limit(0.4, 0.5));
  auto seen = commanding(*node, 1.0, 400);
  auto sent = speeds(seen);
  ASSERT_GT(sent.size(), 3u);
  EXPECT_GT(sent.front(), 0.4) << "it must not drop to the limit in one step";
  EXPECT_DOUBLE_EQ(sent.back(), 0.4);
  expect_within_limits(seen, 2.0, 4.0);

  const auto limits = node->get_robot_limits();
  EXPECT_DOUBLE_EQ(limits.max_linear_vel, 0.4);
  EXPECT_DOUBLE_EQ(limits.min_linear_vel, -0.2) << "already below the limit";
  EXPECT_DOUBLE_EQ(limits.max_angular_vel, 0.5);
  EXPECT_DOUBLE_EQ(limits.max_linear_decel, 4.0) << "accelerations are not cut";

  // Lifted: back to the configured limits.
  parts_->safety(easynav::SafetyChannelState());
  seen = commanding(*node, 1.0, 500);
  sent = speeds(seen);
  ASSERT_FALSE(sent.empty());
  EXPECT_DOUBLE_EQ(sent.back(), 1.0);
  expect_within_limits(seen, 2.0, 4.0);
  EXPECT_DOUBLE_EQ(node->get_robot_limits().max_linear_vel, 1.0);
  EXPECT_DOUBLE_EQ(node->get_robot_limits().max_angular_vel, 1.5);
}

TEST_F(ControllerNodeSafetyChannelTest, ASpeedLimitAlsoCutsReversing)
{
  auto node = active(with_official_limits());
  parts_->safety(speed_limit(0.1, 0.5));
  const auto sent = speeds(commanding(*node, -1.0, 200));
  ASSERT_FALSE(sent.empty());
  EXPECT_DOUBLE_EQ(sent.back(), -0.1);
  EXPECT_DOUBLE_EQ(node->get_robot_limits().min_linear_vel, -0.1);
}

TEST_F(ControllerNodeSafetyChannelTest, ASpeedLimitOfZeroHoldsTheRobot)
{
  auto node = active(with_official_limits());
  reach(*node, 1.0);
  parts_->safety(speed_limit(0.0, 0.0));
  const auto seen = commanding(*node, 1.0, 500);
  ASSERT_FALSE(speeds(seen).empty());
  EXPECT_EQ(speeds(seen).back(), 0.0);
  expect_within_limits(seen, 2.0, 4.0);
}

TEST_F(ControllerNodeSafetyChannelTest, ASpeedLimitAboveTheRobotLimitsChangesNothing)
{
  auto node = active(with_official_limits());
  const auto configured = node->get_robot_limits();
  parts_->safety(speed_limit(5.0, 5.0));
  (void)commanding(*node, 1.0, 1);
  EXPECT_DOUBLE_EQ(node->get_robot_limits().max_linear_vel, configured.max_linear_vel);
  EXPECT_DOUBLE_EQ(node->get_robot_limits().min_linear_vel, configured.min_linear_vel);
  EXPECT_DOUBLE_EQ(node->get_robot_limits().max_angular_vel, configured.max_angular_vel);
}

TEST_F(ControllerNodeSafetyChannelTest, NewRobotLimitsKeepTheSpeedLimit)
{
  auto node = active(with_official_limits());
  parts_->safety(speed_limit(0.4, 0.5));
  (void)commanding(*node, 1.0, 1);

  auto limits = node->get_robot_limits();
  limits.max_linear_vel = 2.0;  // E.g. a deprecated per-controller limit.
  node->set_robot_limits(limits);
  EXPECT_DOUBLE_EQ(node->get_robot_limits().max_linear_vel, 0.4);
  EXPECT_DOUBLE_EQ(speeds(commanding(*node, 1.0, 400)).back(), 0.4) << "and what is commanded";
}

TEST_F(ControllerNodeSafetyChannelTest, LimitsGivenBackWhileTheyAreCutAreNotCutForGood)
{
  // A controller that applies its deprecated limits in its first update, with the safety
  // channel already limiting the speed: only what it changed is new.
  auto node = active(with_official_limits());
  parts_->safety(speed_limit(0.1, 0.5));
  (void)commanding(*node, 1.0, 1);
  auto limits = node->get_robot_limits();
  ASSERT_DOUBLE_EQ(limits.max_linear_vel, 0.1);
  limits.max_angular_vel = 1.2;
  limits.max_linear_acc = 3.0;
  node->set_robot_limits(limits);
  EXPECT_DOUBLE_EQ(node->get_robot_limits().max_linear_vel, 0.1) << "still limited";
  EXPECT_DOUBLE_EQ(node->get_robot_limits().max_angular_vel, 0.5);

  parts_->safety(easynav::SafetyChannelState());
  (void)commanding(*node, 1.0, 1);
  limits = node->get_robot_limits();
  EXPECT_DOUBLE_EQ(limits.max_linear_vel, 1.0);
  EXPECT_DOUBLE_EQ(limits.min_linear_vel, -0.2);
  EXPECT_DOUBLE_EQ(limits.max_lateral_vel, 1.0);
  EXPECT_DOUBLE_EQ(limits.max_angular_vel, 1.2) << "what it changed";
  EXPECT_DOUBLE_EQ(limits.max_linear_acc, 3.0);
}

TEST_F(ControllerNodeSafetyChannelTest, ReconfiguringStartsWithoutTheSpeedLimit)
{
  auto node = active(with_official_limits());
  parts_->safety(speed_limit(0.4, 0.5));
  (void)commanding(*node, 1.0, 1);
  ASSERT_DOUBLE_EQ(node->get_robot_limits().max_linear_vel, 0.4);

  ASSERT_TRUE(easynav::make_transition(*node, crom::Transition::Deactivate));
  ASSERT_TRUE(easynav::make_transition(*node, crom::Transition::Cleanup));
  ASSERT_TRUE(easynav::make_transition(*node, crom::Transition::Configure));
  EXPECT_DOUBLE_EQ(node->get_robot_limits().max_linear_vel, 1.0)
    << "the configured limits, until the real-time cycle applies the safety channel again";
  EXPECT_DOUBLE_EQ(node->get_robot_limits().max_angular_vel, 1.5);
}

TEST_F(ControllerNodeSafetyChannelTest, AStopInTheMiddleOfAnyRampIsAnExactZeroAtOnce)
{
  // Speeding up, braking to a speed limit, and following an override.
  auto node = active(with_official_limits());
  for (int round = 0; round < 3; ++round) {
    parts_->safety(round == 1 ? speed_limit(0.1, 0.1) : easynav::SafetyChannelState());
    auto seen = drive(
      *node, 120, [&](std::size_t, crom::Cycle &) {
        propose(VelocitySource::CONTROLLER, command(1.0, 1.0));
        if (round == 2) {propose(VelocitySource::OVERRIDE, command(0.15));}
      });
    ASSERT_GT(speeds(seen).back(), 0.0) << round;
    parts_->safety(protective_stop());
    seen = commanding(*node, 1.0, 10);
    ASSERT_TRUE(seen.front().published) << round;
    for (const auto & cycle : seen) {
      if (cycle.published) {EXPECT_EQ(*cycle.published, Twist()) << round;}
    }
  }
}

TEST_F(ControllerNodeSafetyChannelTest, AFlappingStopNeverResumesAtMoreThanOneStepFromZero)
{
  auto node = active(with_official_limits());
  reach(*node, 1.0);
  // Stopped and released in alternate cycles: never faster than what one cycle speeds up.
  const auto seen = drive(
    *node, 200, [&](std::size_t n, crom::Cycle &) {
      parts_->safety(n % 2 == 1 ? protective_stop() : easynav::SafetyChannelState());
      propose(VelocitySource::CONTROLLER, command(1.0));
    });
  for (std::size_t i = 0; i < seen.size(); ++i) {
    if (!seen[i].published) {continue;}
    if (i % 2 == 0) {
      EXPECT_EQ(seen[i].published->linear.x, 0.0) << i;
    } else {
      const double dt = (seen[i].now - seen[i - 1].now).seconds();
      EXPECT_LE(seen[i].published->linear.x, 2.0 * dt + 1e-6) << i;
    }
  }
}

TEST_F(ControllerNodeSafetyChannelTest, AKeepaliveRepeatsTheZeroDuringAProtectiveStop)
{
  auto node = active(with_official_limits().set("cmd_vel_keepalive_period", 0.02));
  parts_->safety(protective_stop());
  const auto sent = speeds(commanding(*node, 1.0, 200));
  EXPECT_GE(sent.size(), 5u);
  expect_all_zero(sent);
}

TEST_F(ControllerNodeSafetyChannelTest, AStopIsNotACommandTimeoutWhileTheControllerIsAlive)
{
  auto node = active(with_official_limits().set("dummy.rt_freq", 100.0).set("cmd_timeout", 0.05));
  parts_->safety(protective_stop());
  (void)commanding(*node, 1.0, 200);
  EXPECT_FALSE(parts_->cmd_vel_diagnostic()) << "nothing wrong with the commands";
}

TEST_F(ControllerNodeSafetyChannelTest, ASpeedLimitAppliesWithNoNewCommand)
{
  // The last target is followed while it is recent: within the new limit too.
  auto node = active(with_official_limits().set("cmd_timeout", 0.0));
  reach(*node, 1.0);
  parts_->safety(speed_limit(0.3, 0.3));
  const auto seen = drive(*node, 400, [](std::size_t, crom::Cycle &) {});
  ASSERT_FALSE(speeds(seen).empty());
  EXPECT_DOUBLE_EQ(speeds(seen).back(), 0.3);
  expect_within_limits(seen, 2.0, 4.0);
}
