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
#include <string>
#include <thread>
#include <vector>

#include "gtest/gtest.h"

#include "crom/geometry_msgs/msg/twist.hpp"
#include "crom/geometry_msgs/msg/twist_stamped.hpp"
#include "crom/nav_msgs/msg/odometry.hpp"

#include "easynav_common/TFInfo.hpp"
#include "easynav_common/Time.hpp"
#include "easynav_common/testing/Domain.hpp"
#include "easynav_common/testing/LogCapture.hpp"
#include "easynav_controller/ControllerNode.hpp"
#include "easynav_core/VelocityCommand.hpp"
#include "crom/easynav_interfaces/msg/navigation_state.hpp"

using easynav::ControllerNode;
using easynav::VelocitySource;
using easynav::testing::in_rt_cycles;
using easynav::testing::Parameters;
using crom::geometry_msgs::msg::Twist;
using crom::geometry_msgs::msg::TwistStamped;
using State = crom::State;
using namespace std::chrono_literals;
using crom::easynav_interfaces::msg::NavigationState;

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
    EXPECT_TRUE(easynav::make_transition(*node, crom::Transition::Configure));
    EXPECT_TRUE(easynav::make_transition(*node, crom::Transition::Activate));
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
      node, [&](crom::Cycle & cycle) {
        propose(cycle);
        node.publish_cmd_vel_rt(cycle);
        const bool news = cmd_vel_.updated();
        const auto * twist = cmd_vel_.get();
        published.push_back(news && twist ? std::optional<Twist>(*twist) : std::nullopt);
      }, cycles);
    return published;
  }

  easynav::testing::Domain domain_;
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
  EXPECT_TRUE(node.is_robot_limit_configured("max_linear_vel"));
  EXPECT_FALSE(node.is_robot_limit_configured("max_lateral_vel"));
  EXPECT_FALSE(node.is_robot_limit_configured("no_such_limit"));
  // By default, the ones of RobotLimits, and none counts as configured.
  ControllerNode plain(Parameters().arguments());
  EXPECT_DOUBLE_EQ(plain.get_robot_limits().max_linear_vel, easynav::RobotLimits().max_linear_vel);
  EXPECT_FALSE(plain.is_robot_limit_configured("max_linear_vel"));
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
  // Without a controller there is no period to compare with.
  ControllerNode none(Parameters().set("cmd_timeout", 0.001).arguments());
  EXPECT_TRUE(easynav::make_transition(none, crom::Transition::Configure));
}

TEST_F(ControllerNodeTest, LimitsThatMakeNoSenseRefuseTheConfiguration)
{
  for (const auto & [name, value] : std::vector<std::pair<std::string, double>>{
    {"robot_limits.max_linear_vel", -1.0}, {"robot_limits.max_linear_acc", 0.0},
    {"robot_limits.min_linear_vel", 0.5}, {"robot_limits.max_angular_decel", -2.0},
    {"cmd_timeout", 0.0}, {"cmd_timeout", -1.0}, {"pose_max_age", 0.0},
    {"pose_max_age", -0.5}, {"pose_max_age", std::numeric_limits<double>::infinity()},
    {"perceptions_max_age", -0.1},
    {"perceptions_max_age", std::numeric_limits<double>::infinity()}})
  {
    ControllerNode node(with_controller().set(name, value).arguments());
    EXPECT_FALSE(easynav::make_transition(node,
      crom::Transition::Configure)) << name << " = " << value;
    EXPECT_EQ(node.state(), State::Unconfigured);
    EXPECT_EQ(node.get_loaded_controller(), "") << "nothing is left loaded";
  }
}

TEST_F(ControllerNodeTest, AControllerThatGivesNoCommandProposesNothing)
{
  auto node = active(with_controller());
  // The dummy controller gives no command: nothing to publish.
  std::size_t said = 0;
  in_rt_cycles(
    *node, [&](crom::Cycle & cycle) {
      EXPECT_FALSE(node->cycle_rt(cycle).has_value());
      node->publish_cmd_vel_rt(cycle);
      said += cmd_vel_.updated() ? 1 : 0;
    }, 5);
  EXPECT_EQ(said, 0u);
  EXPECT_EQ(cmd_vel_.get(), nullptr);
}

TEST_F(ControllerNodeTest, ACommandIsReachedWithinTheAccelerationLimits)
{
  auto node = active(with_controller());
  const auto published = run(
    *node, 200, [&](crom::Cycle &) {
      node->propose(VelocitySource::CONTROLLER, command(0.1, 0.2));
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
      node->propose(VelocitySource::CONTROLLER, command(5.0, -9.0));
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
      stop.header.stamp = easynav::to_stamp(cycle.now());
      node->propose(VelocitySource::CONTROLLER, stop);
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
      node->propose(VelocitySource::CONTROLLER, command(0.5));
      node->propose(VelocitySource::TAKEOVER, command(0.2));
      if (cycle.number() == 2) {
        node->propose(VelocitySource::OVERRIDE, command(-0.3, 1.5));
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
      node->propose(VelocitySource::CONTROLLER, command(0.8));
      node->propose(VelocitySource::TAKEOVER, command(-0.1));
    });
  ASSERT_TRUE(published.back().has_value());
  EXPECT_NEAR(published.back()->linear.x, -0.1, 1e-9);
}

TEST_F(ControllerNodeTest, PausedTheRobotBrakesWhateverTheControllerSaysAndThenGoesOn)
{
  auto navigation = robot_.connect_out<NavigationState>("/navigation_state");
  auto node = active(with_controller());
  NavigationState state;
  state.state = NavigationState::ACTIVE;
  navigation.set(state);
  std::vector<double> speeds;
  const auto drive = [&](int cycles) {
      in_rt_cycles(
        *node, [&](crom::Cycle & cycle) {
          node->propose(VelocitySource::CONTROLLER, command(1.0));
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
  state.paused = true;
  navigation.set(state);
  speeds.clear();
  drive(300);
  ASSERT_FALSE(speeds.empty());
  for (std::size_t i = 1; i < speeds.size(); ++i) {
    EXPECT_LE(speeds[i], speeds[i - 1] + 1e-12) << "it never speeds up while paused";
    EXPECT_LE(speeds[i - 1] - speeds[i], 1.0 * 0.01 + 1e-9) << "nor stops dead";
  }
  EXPECT_DOUBLE_EQ(speeds.back(), 0.0);

  // Resumed: the controller commands again.
  state.paused = false;
  navigation.set(state);
  speeds.clear();
  drive(100);
  ASSERT_FALSE(speeds.empty());
  EXPECT_GT(speeds.back(), 0.05);
}

TEST_F(ControllerNodeTest, WithNoNavigationStateYetItIsNotPaused)
{
  auto node = active(with_controller().set("robot_limits.max_linear_acc", 1000.0));
  const auto published = run(
    *node, 10, [&](crom::Cycle &) {node->propose(VelocitySource::CONTROLLER, command(0.3));});
  ASSERT_TRUE(published.back().has_value());
  EXPECT_NEAR(published.back()->linear.x, 0.3, 1e-9);
}

TEST_F(ControllerNodeTest, TakeoverAndOverrideArriveOnTheirTopicsEachOnce)
{
  auto takeover = robot_.connect_out<TwistStamped>(easynav::kTakeoverVelocityTopic);
  auto override_out = robot_.connect_out<TwistStamped>(easynav::kOverrideVelocityTopic);
  auto node = active(
    with_controller().set("dummy.rt_freq", 100.0).set("cmd_timeout", 0.05)
    .set("robot_limits.max_linear_acc", 1000.0)
    .set("robot_limits.max_linear_decel", 1000.0));

  // A takeover, renewed in every cycle as the recovery does, wins over the controller.
  auto published = run(
    *node, 5, [&](crom::Cycle &) {
      takeover.set(command(-0.2));
      node->propose(VelocitySource::CONTROLLER, command(0.8));
    });
  ASSERT_TRUE(published.back().has_value());
  EXPECT_NEAR(published.back()->linear.x, -0.2, 1e-9);

  // An override wins over both, and is not smoothed.
  published = run(
    *node, 1, [&](crom::Cycle &) {
      takeover.set(command(-0.2));
      override_out.set(command(0.1, -1.5));
      node->propose(VelocitySource::CONTROLLER, command(0.8));
    });
  ASSERT_TRUE(published.back().has_value());
  EXPECT_DOUBLE_EQ(published.back()->linear.x, 0.1);
  EXPECT_DOUBLE_EQ(published.back()->angular.z, -1.5);

  // Each message is proposed once: a takeover nobody renews is not followed forever.
  easynav::testing::LogCapture log;
  takeover.set(command(0.4));
  published = run(*node, 200, [](crom::Cycle &) {});
  ASSERT_NE(cmd_vel_.get(), nullptr);
  EXPECT_DOUBLE_EQ(cmd_vel_.get()->linear.x, 0.0) << "braked when it was not renewed";
  EXPECT_GE(log.count({"No velocity command for more than 0.05 s"}), 1u);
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
        node->propose(VelocitySource::CONTROLLER, command(0.5));
      } else if (n % 3 == 0) {
        node->propose(VelocitySource::OVERRIDE, command(nan));
      } else if (n % 3 == 1) {
        node->propose(VelocitySource::CONTROLLER, command(0.2, inf));
      } else {
        node->propose(VelocitySource::TAKEOVER, command(-inf));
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
  // (A message of this kind may have gone out less than a second ago, in another test.)
  std::this_thread::sleep_for(1100ms);
  easynav::testing::LogCapture log;
  auto node = active(
    with_controller().set("dummy.rt_freq", 100.0).set("cmd_timeout", 0.05)
    .set("robot_limits.max_linear_acc", 1000.0)
    .set("robot_limits.max_linear_decel", 1000.0));
  auto published = run(
    *node, 300, [&](crom::Cycle & cycle) {
      // The controller commands for a while and then says nothing more.
      if (cycle.number() <= 20) {
        node->propose(VelocitySource::CONTROLLER, command(0.5));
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
      node->propose(VelocitySource::CONTROLLER, command(0.3));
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
    // Its decelerations are gentle: half a metre per second takes half a second to stop.
    ControllerNode node(
      with_controller().set("robot_limits.max_linear_acc", 1000.0).arguments());
    ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure));
    ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Activate));
    auto cmd_vel = robot.connect_in<Twist>("cmd_vel");
    in_rt_cycles(
      node, [&](crom::Cycle & cycle) {
        node.propose(VelocitySource::CONTROLLER, command(0.5));
        node.publish_cmd_vel_rt(cycle);
      }, 20);
    ASSERT_NE(cmd_vel.get(), nullptr);
    EXPECT_NEAR(cmd_vel.get()->linear.x, 0.5, 1e-9);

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
  }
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
      node->propose(VelocitySource::CONTROLLER, cmd);
      node->publish_cmd_vel_rt(cycle);
    }, 3);
  const auto * cmd = stamped.get();
  ASSERT_NE(cmd, nullptr);
  EXPECT_NEAR(cmd->twist.linear.x, 0.4, 1e-9);
  EXPECT_EQ(cmd->header.frame_id, "base_link");
  EXPECT_EQ(easynav::to_time(cmd->header.stamp), now);
  EXPECT_EQ(cmd_vel_.get(), nullptr) << "one topic or the other";
}

TEST_F(ControllerNodeTest, WithoutARecentRobotPoseTheControllerStageIsHeld)
{
  // 50 ms of pose at most, cycles of 1 ms.
  auto node = active(with_controller().set("pose_max_age", 0.05));
  EXPECT_EQ(node->pose_contract().max_age(), std::chrono::milliseconds(50));
  auto pose = robot_.connect_out<crom::nav_msgs::msg::Odometry>("/odometry/filtered");
  // Both active, as the system leaves them before its sequences run.
  for (crom::Component * component : {&robot_, static_cast<crom::Component *>(node.get())}) {
    easynav::testing::in_cycles(*component, [](crom::Cycle &) {});
  }
  int ran = 0;
  // A localizer that gives the pose of its cycle when `gives` says so, and the controller.
  auto run = [&](int cycles, const std::function<bool(std::uint64_t)> & gives) {
      crom::Sequence sequence;
      sequence.add(
        robot_, crom::Inputs(), [&](crom::Cycle & cycle) {
          if (gives(cycle.number())) {
            crom::nav_msgs::msg::Odometry odom;
            odom.header.stamp = easynav::to_stamp(cycle.now());
            pose.set(odom);
          }
        });
      sequence.add(
        *node, crom::Inputs(node->pose_contract()), [&](crom::Cycle & cycle) {
          ++ran;
          (void)node->cycle_rt(cycle);
        }).cycle("rt");
      return sequence.run(crom::Schedule::hz(1000.0).max_cycles(cycles)).stages.at(1);
    };

  // No localizer: it never computes.
  auto stage = run(20, [](std::uint64_t) {return false;});
  EXPECT_EQ(stage.steps, 0u);
  EXPECT_EQ(stage.held, 20u);
  EXPECT_EQ(ran, 0);

  // A pose in every cycle: it computes in every one.
  ran = 0;
  stage = run(20, [](std::uint64_t) {return true;});
  EXPECT_EQ(stage.steps, 20u);
  EXPECT_EQ(stage.held, 0u);
  EXPECT_EQ(ran, 20);

  // The localizer stops: it goes on while the last pose is recent, and then it is held.
  ran = 0;
  stage = run(300, [](std::uint64_t number) {return number == 1;});
  EXPECT_GE(stage.steps, 20u);
  EXPECT_LE(stage.steps, 80u) << "about 50 ms of cycles";
  EXPECT_GE(stage.held, 200u);
  EXPECT_EQ(stage.steps + stage.held, 300u);
}

TEST_F(ControllerNodeTest, ItAsksForRecentPerceptionsOnlyIfToldTo)
{
  // By default no contract on the perceptions: a robot without sensors of points moves.
  auto node = active(with_controller());
  EXPECT_FALSE(node->perceptions_contract().max_age().has_value());
  EXPECT_EQ(node->perceptions_contract().topic(), "/perceptions/points");
  auto told = active(with_controller().set("perceptions_max_age", 0.25));
  EXPECT_EQ(told->perceptions_contract().max_age(), std::chrono::milliseconds(250));
}

TEST_F(ControllerNodeTest, WhenItsStageIsHeldTheRobotIsBrakedAtOnce)
{
  // (A message of this kind may have gone out less than a second ago, in another test.)
  std::this_thread::sleep_for(1100ms);
  easynav::testing::LogCapture log;
  // A pose of 50 ms at most, a controller at 1 kHz, and a command timeout that never comes
  // into it: what brakes the robot is the held stage of the controller.
  auto node = active(
    with_controller().set("pose_max_age", 0.05).set("cmd_timeout", 10.0)
    .set("dummy.rt_freq", 1000.0).set("robot_limits.max_linear_acc", 1000.0)
    .set("robot_limits.max_linear_decel", 1000.0));
  auto pose = robot_.connect_out<crom::nav_msgs::msg::Odometry>("/odometry/filtered");
  for (crom::Component * component : {&robot_, static_cast<crom::Component *>(node.get())}) {
    easynav::testing::in_cycles(*component, [](crom::Cycle &) {});
  }
  // (cycle, linear velocity) of what the robot was sent.
  std::vector<std::pair<std::uint64_t, double>> sent;
  crom::Sequence sequence;
  // The localizer gives a pose for 20 cycles, and then dies.
  sequence.add(
    robot_, crom::Inputs(), [&](crom::Cycle & cycle) {
      if (cycle.number() <= 20) {
        crom::nav_msgs::msg::Odometry odom;
        odom.header.stamp = easynav::to_stamp(cycle.now());
        pose.set(odom);
      }
    });
  // The controller commands half a metre per second while it computes.
  sequence.add(
    *node, crom::Inputs(node->pose_contract()), [&](crom::Cycle & cycle) {
      (void)node->cycle_rt(cycle);
      node->propose(VelocitySource::CONTROLLER, command(0.5));
    }).cycle("rt");
  sequence.add(
    *node, crom::Inputs(), [&](crom::Cycle & cycle) {
      node->publish_cmd_vel_rt(cycle);
      if (cmd_vel_.updated()) {
        sent.emplace_back(cycle.number(), cmd_vel_.get()->linear.x);
      }
    }).cycle("cmd_vel");
  const auto report = sequence.run(crom::Schedule::hz(1000.0).max_cycles(300));
  ASSERT_GT(report.stages.at(1).held, 0u);
  ASSERT_FALSE(sent.empty());
  // It moved while its pose was recent...
  const auto moving = std::find_if(
    sent.begin(), sent.end(), [](const auto & s) {return std::abs(s.second - 0.5) < 1e-9;});
  ASSERT_NE(moving, sent.end());
  EXPECT_DOUBLE_EQ(sent.back().second, 0.0) << "and was braked";
  // ...and was braked within a few cycles of being held (50 ms of pose after the last one,
  // two controller periods), not after cmd_timeout.
  const auto stop = std::find_if(moving, sent.end(), [](const auto & s) {return s.second == 0.0;});
  ASSERT_NE(stop, sent.end());
  EXPECT_LT(stop->first, 20u + 50u + 30u) << "braked at cycle " << stop->first;
  EXPECT_EQ(log.count({"The controller is held", "stopping the robot"}), 1u);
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
  // Never configured, a node that is shut down commands nothing.
  ControllerNode never(with_controller().arguments());
  easynav::make_transition(never, crom::Transition::Shutdown);
  EXPECT_EQ(cmd_vel_.get(), nullptr);
}
