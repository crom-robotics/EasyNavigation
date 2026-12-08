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

#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "gtest/gtest.h"

#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"

#include "easynav_common/TFInfo.hpp"
#include "easynav_common/Time.hpp"
#include "easynav_common/testing/Domain.hpp"
#include "easynav_common/testing/LogCapture.hpp"
#include "easynav_common/types/NavState.hpp"
#include "easynav_controller/ControllerNode.hpp"
#include "easynav_core/VelocityCommand.hpp"

using easynav::ControllerNode;
using easynav::VelocitySource;
using easynav::testing::in_rt_cycles;
using easynav::testing::Parameters;
using geometry_msgs::msg::Twist;
using geometry_msgs::msg::TwistStamped;
using State = easynav::NodeBase::State;
using namespace std::chrono_literals;
namespace vc = easynav::velocity_command;

namespace
{

TwistStamped command(double vx, double wz = 0.0)
{
  TwistStamped cmd;
  cmd.twist.linear.x = vx;
  cmd.twist.angular.z = wz;
  return cmd;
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

  std::unique_ptr<ControllerNode> active(const Parameters & parameters)
  {
    auto node = std::make_unique<ControllerNode>(parameters.arguments());
    EXPECT_TRUE(node->configure());
    EXPECT_TRUE(node->activate());
    return node;
  }

  // Runs `cycles` real-time cycles of the command stage, every millisecond; `propose` is
  // called first in each one, as the controller and the recovery system would. Returns
  // what was published in each cycle (nothing: no value).
  template<typename Propose>
  std::vector<std::optional<Twist>> run(ControllerNode & node, int cycles, Propose && propose)
  {
    std::vector<std::optional<Twist>> published;
    in_rt_cycles(
      node.component(), [&](crom::Cycle & cycle) {
        propose(cycle);
        node.publish_cmd_vel_rt(cycle, nav_state_);
        const bool news = cmd_vel_.updated();
        const auto * twist = cmd_vel_.get();
        published.push_back(news && twist ? std::optional<Twist>(*twist) : std::nullopt);
      }, cycles);
    return published;
  }

  easynav::testing::Domain domain_;
  easynav::NavState nav_state_;
  crom::Component robot_ {"robot", "/", Parameters().arguments()};
  // What the robot is sent.
  crom::In<Twist> cmd_vel_ {robot_.connect<Twist>("cmd_vel")};
};

TEST_F(ControllerNodeTest, ItIsTheComponentControllerNode)
{
  ControllerNode node(Parameters().arguments());
  EXPECT_EQ(node.get_name(), "controller_node");
  EXPECT_EQ(node.get_loaded_controller(), "");
  EXPECT_TRUE(node.configure()) << "without a controller it does nothing";
}

TEST_F(ControllerNodeTest, ItLoadsOneControllerAndRunsItAtItsRate)
{
  ControllerNode node(with_controller().set("dummy.rt_freq", 30.0).arguments());
  EXPECT_DOUBLE_EQ(node.get_rt_frequency(), 30.0);
  ASSERT_TRUE(node.configure());
  EXPECT_EQ(node.get_loaded_controller(), "dummy");
  ControllerNode two(
    with_controller().set("controller_types", std::vector<std::string>{"dummy", "other"})
    .set("other.plugin", "easynav_controller/DummyController").arguments());
  EXPECT_FALSE(two.configure());
  ControllerNode missing(with_controller().set("dummy.plugin", "no/Such").arguments());
  EXPECT_FALSE(missing.configure());
  EXPECT_EQ(missing.get_state(), State::UNCONFIGURED);
}

TEST_F(ControllerNodeTest, TheRobotLimitsAreItsParameters)
{
  ControllerNode node(with_controller().set("robot_limits.min_linear_vel", -0.1).arguments());
  const auto limits = node.get_robot_limits();
  EXPECT_DOUBLE_EQ(limits.max_linear_vel, 1.0);
  EXPECT_DOUBLE_EQ(limits.min_linear_vel, -0.1);
  EXPECT_DOUBLE_EQ(limits.max_lateral_vel, 1.0) << "the lateral ones default to the linear";
  EXPECT_TRUE(node.is_robot_limit_configured("max_linear_vel"));
  EXPECT_FALSE(node.is_robot_limit_configured("max_lateral_vel"));
  EXPECT_FALSE(node.is_robot_limit_configured("no_such_limit"));
  // By default, the ones of RobotLimits, and none counts as configured.
  ControllerNode plain(Parameters().arguments());
  EXPECT_DOUBLE_EQ(plain.get_robot_limits().max_linear_vel, easynav::RobotLimits().max_linear_vel);
  EXPECT_FALSE(plain.is_robot_limit_configured("max_linear_vel"));
}

TEST_F(ControllerNodeTest, LimitsThatMakeNoSenseRefuseTheConfiguration)
{
  for (const auto & [name, value] : std::vector<std::pair<std::string, double>>{
    {"robot_limits.max_linear_vel", -1.0}, {"robot_limits.max_linear_acc", 0.0},
    {"robot_limits.min_linear_vel", 0.5}, {"robot_limits.max_angular_decel", -2.0},
    {"cmd_timeout", 0.0}, {"cmd_timeout", -1.0}})
  {
    ControllerNode node(with_controller().set(name, value).arguments());
    EXPECT_FALSE(node.configure()) << name << " = " << value;
    EXPECT_EQ(node.get_state(), State::UNCONFIGURED);
    EXPECT_EQ(node.get_loaded_controller(), "") << "nothing is left loaded";
  }
}

TEST_F(ControllerNodeTest, WhatTheControllerWritesIsProposedOnceForEachCommand)
{
  auto node = active(with_controller());
  // The dummy controller writes no command: nothing is proposed.
  in_rt_cycles(
    node->component(), [&](crom::Cycle & cycle) {node->cycle_rt(cycle, nav_state_);}, 2);
  EXPECT_FALSE(vc::peek(nav_state_, VelocitySource::CONTROLLER).has_value());

  // A command in the NavState, as a controller leaves it.
  auto cmd = command(0.5);
  cmd.header.stamp = easynav::to_stamp(1'000'000'000);
  nav_state_.set("cmd_vel", cmd);
  in_rt_cycles(
    node->component(), [&](crom::Cycle & cycle) {node->cycle_rt(cycle, nav_state_);});
  auto proposed = vc::take(nav_state_, VelocitySource::CONTROLLER);
  ASSERT_TRUE(proposed.has_value());
  EXPECT_DOUBLE_EQ(proposed->twist.linear.x, 0.5);
  // The same command again is nothing new.
  in_rt_cycles(
    node->component(), [&](crom::Cycle & cycle) {node->cycle_rt(cycle, nav_state_);}, 3);
  EXPECT_FALSE(vc::peek(nav_state_, VelocitySource::CONTROLLER).has_value());
  // A new stamp is a new command, even with the same velocities.
  cmd.header.stamp = easynav::to_stamp(1'100'000'000);
  nav_state_.set("cmd_vel", cmd);
  in_rt_cycles(
    node->component(), [&](crom::Cycle & cycle) {node->cycle_rt(cycle, nav_state_);});
  EXPECT_TRUE(vc::peek(nav_state_, VelocitySource::CONTROLLER).has_value());
}

TEST_F(ControllerNodeTest, ACommandIsReachedWithinTheAccelerationLimits)
{
  auto node = active(with_controller());
  const auto published = run(
    *node, 200, [&](crom::Cycle &) {
      vc::propose(nav_state_, VelocitySource::CONTROLLER, command(0.1, 0.2));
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
      vc::propose(nav_state_, VelocitySource::CONTROLLER, command(5.0, -9.0));
    });
  ASSERT_TRUE(published.back().has_value());
  EXPECT_NEAR(published.back()->linear.x, 1.0, 1e-9);
  EXPECT_GE(published.back()->angular.z, -2.0 - 1e-9);
}

TEST_F(ControllerNodeTest, WithNothingNewAndTheRobotAtItsTargetNothingIsPublished)
{
  auto node = active(with_controller().set("robot_limits.max_linear_acc", 1000.0));
  // Nobody ever proposed: nothing to say.
  auto published = run(*node, 5, [](crom::Cycle &) {});
  for (const auto & twist : published) {
    EXPECT_FALSE(twist.has_value());
  }
  // A stop restamped in every cycle, as controllers do, is said once.
  published = run(
    *node, 10, [&](crom::Cycle & cycle) {
      auto stop = command(0.0);
      stop.header.stamp = easynav::to_stamp(cycle.now_ns());
      vc::propose(nav_state_, VelocitySource::CONTROLLER, stop);
    });
  std::size_t said = 0;
  for (const auto & twist : published) {
    said += twist.has_value() ? 1 : 0;
  }
  EXPECT_LE(said, 1u);
}

TEST_F(ControllerNodeTest, AnOverrideIsPublishedAsItIsAndWinsOverEverybody)
{
  auto node = active(with_controller());
  const auto published = run(
    *node, 3, [&](crom::Cycle & cycle) {
      vc::propose(nav_state_, VelocitySource::CONTROLLER, command(0.5));
      vc::propose(nav_state_, VelocitySource::TAKEOVER, command(0.2));
      if (cycle.number() == 2) {
        vc::propose(nav_state_, VelocitySource::OVERRIDE, command(-0.3, 1.5));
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
      vc::propose(nav_state_, VelocitySource::CONTROLLER, command(0.8));
      vc::propose(nav_state_, VelocitySource::TAKEOVER, command(-0.1));
    });
  ASSERT_TRUE(published.back().has_value());
  EXPECT_NEAR(published.back()->linear.x, -0.1, 1e-9);
}

TEST_F(ControllerNodeTest, PausedOrInhibitedTheRobotBrakesWhateverTheControllerSays)
{
  for (const char * key : {"navigation_paused", easynav::kInhibitMotionKey}) {
    easynav::testing::Domain domain;
    crom::Component robot("robot", "/", Parameters().arguments());
    auto cmd_vel = robot.connect<Twist>("cmd_vel");
    easynav::NavState nav_state;
    ControllerNode node(with_controller().arguments());
    ASSERT_TRUE(node.configure());
    ASSERT_TRUE(node.activate());
    std::vector<double> speeds;
    in_rt_cycles(
      node.component(), [&](crom::Cycle & cycle) {
        vc::propose(nav_state, VelocitySource::CONTROLLER, command(1.0));
        if (cycle.number() == 100) {
          nav_state.set(key, true);
        }
        node.publish_cmd_vel_rt(cycle, nav_state);
        if (const auto * twist = cmd_vel.get()) {
          speeds.push_back(twist->linear.x);
        }
      }, 400);
    ASSERT_FALSE(speeds.empty()) << key;
    const double top = *std::max_element(speeds.begin(), speeds.end());
    EXPECT_GT(top, 0.05) << key;
    EXPECT_DOUBLE_EQ(speeds.back(), 0.0) << key << ": braked to a stop, within the limits";
  }
}

TEST_F(ControllerNodeTest, ACommandThatIsNotFiniteNeverReachesTheRobot)
{
  easynav::testing::LogCapture log;
  auto node = active(with_controller().set("robot_limits.max_linear_acc", 1000.0)
      .set("robot_limits.max_linear_decel", 1000.0));
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  int n = 0;
  const auto published = run(
    *node, 40, [&](crom::Cycle &) {
      ++n;
      if (n <= 10) {
        vc::propose(nav_state_, VelocitySource::CONTROLLER, command(0.5));
      } else if (n % 3 == 0) {
        vc::propose(nav_state_, VelocitySource::OVERRIDE, command(nan));
      } else if (n % 3 == 1) {
        vc::propose(nav_state_, VelocitySource::CONTROLLER, command(0.2, inf));
      } else {
        vc::propose(nav_state_, VelocitySource::TAKEOVER, command(-inf));
      }
    });
  for (const auto & twist : published) {
    if (twist) {
      EXPECT_TRUE(std::isfinite(twist->linear.x) && std::isfinite(twist->angular.z));
    }
  }
  ASSERT_TRUE(cmd_vel_.get() != nullptr);
  EXPECT_DOUBLE_EQ(cmd_vel_.get()->linear.x, 0.0) << "stopped instead";
  EXPECT_GE(log.count({"not finite was discarded"}, "ERROR"), 1u);
}

TEST_F(ControllerNodeTest, WhenNobodyRenewsTheCommandTheRobotIsBraked)
{
  easynav::testing::LogCapture log;
  auto node = active(
    with_controller().set("cmd_timeout", 0.05).set("robot_limits.max_linear_acc", 1000.0)
    .set("robot_limits.max_linear_decel", 1000.0));
  auto published = run(
    *node, 300, [&](crom::Cycle & cycle) {
      // The controller commands for a while and then says nothing more.
      if (cycle.number() <= 20) {
        vc::propose(nav_state_, VelocitySource::CONTROLLER, command(0.5));
      }
    });
  ASSERT_TRUE(cmd_vel_.get() != nullptr);
  EXPECT_DOUBLE_EQ(cmd_vel_.get()->linear.x, 0.0);
  // It went on at its command while the command was recent.
  ASSERT_TRUE(published[19].has_value());
  EXPECT_NEAR(published[19]->linear.x, 0.5, 1e-9);
  EXPECT_EQ(log.count({"No velocity command for more than 0.05 s: stopping the robot"}), 1u);
  // And it moves again as soon as somebody commands it.
  published = run(
    *node, 5, [&](crom::Cycle &) {
      vc::propose(nav_state_, VelocitySource::CONTROLLER, command(0.3));
    });
  ASSERT_TRUE(published.back().has_value());
  EXPECT_NEAR(published.back()->linear.x, 0.3, 1e-9);
}

TEST_F(ControllerNodeTest, DeactivatedOrShutDownTheRobotIsBrakedAndTheLastWordIsAnExactZero)
{
  for (const bool shut_down : {false, true}) {
    easynav::testing::Domain domain;
    crom::Component robot("robot", "/", Parameters().arguments());
    crom::Options keeping;
    keeping.history = 64;
    easynav::NavState nav_state;
    // Its decelerations are gentle: half a metre per second takes half a second to stop.
    ControllerNode node(
      with_controller().set("robot_limits.max_linear_acc", 1000.0).arguments());
    ASSERT_TRUE(node.configure());
    ASSERT_TRUE(node.activate());
    auto cmd_vel = robot.connect<Twist>("cmd_vel");
    in_rt_cycles(
      node.component(), [&](crom::Cycle & cycle) {
        vc::propose(nav_state, VelocitySource::CONTROLLER, command(0.5));
        node.publish_cmd_vel_rt(cycle, nav_state);
      }, 20);
    ASSERT_NE(cmd_vel.get(), nullptr);
    EXPECT_NEAR(cmd_vel.get()->linear.x, 0.5, 1e-9);

    const auto start = std::chrono::steady_clock::now();
    if (shut_down) {
      node.shutdown();
      EXPECT_EQ(node.get_state(), State::FINALIZED);
    } else {
      ASSERT_TRUE(node.deactivate());
    }
    const auto took = std::chrono::steady_clock::now() - start;
    EXPECT_GE(took, 400ms) << "it does not stop dead";
    EXPECT_LT(took, 2s);
    ASSERT_NE(cmd_vel.get(), nullptr);
    EXPECT_EQ(*cmd_vel.get(), Twist()) << "an exact zero";
  }
}

TEST_F(ControllerNodeTest, WithStampedCommandsTheTimeOfTheCycleGoesWithThem)
{
  auto stamped = robot_.connect<TwistStamped>("cmd_vel_stamped");
  auto node = active(
    with_controller().set("use_cmd_vel_stamped", true).set("robot_limits.max_linear_acc", 1000.0));
  std::int64_t now = 0;
  in_rt_cycles(
    node->component(), [&](crom::Cycle & cycle) {
      now = cycle.now_ns();
      auto cmd = command(0.4);
      cmd.header.frame_id = "base_link";
      vc::propose(nav_state_, VelocitySource::CONTROLLER, cmd);
      node->publish_cmd_vel_rt(cycle, nav_state_);
    }, 3);
  const auto * cmd = stamped.get();
  ASSERT_NE(cmd, nullptr);
  EXPECT_NEAR(cmd->twist.linear.x, 0.4, 1e-9);
  EXPECT_EQ(cmd->header.frame_id, "base_link");
  EXPECT_EQ(easynav::to_ns(cmd->header.stamp), now);
  EXPECT_EQ(cmd_vel_.get(), nullptr) << "one topic or the other";
}

TEST_F(ControllerNodeTest, EveryPathOfItsLifeCanBeRepeated)
{
  ControllerNode node(with_controller().arguments());
  for (int i = 0; i < 3; ++i) {
    ASSERT_TRUE(node.configure()) << "round " << i;
    ASSERT_TRUE(node.activate()) << "round " << i;
    in_rt_cycles(
      node.component(), [&](crom::Cycle & cycle) {
        node.cycle_rt(cycle, nav_state_);
        node.publish_cmd_vel_rt(cycle, nav_state_);
      }, 3);
    ASSERT_TRUE(node.deactivate()) << "round " << i;
    ASSERT_TRUE(node.cleanup()) << "round " << i;
    EXPECT_EQ(node.get_loaded_controller(), "");
  }
  // Never configured, a node that is shut down commands nothing.
  ControllerNode never(with_controller().arguments());
  never.shutdown();
  EXPECT_EQ(cmd_vel_.get(), nullptr);
}
