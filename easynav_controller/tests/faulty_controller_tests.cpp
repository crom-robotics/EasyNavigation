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
/// \brief How ControllerNode copes with a controller plugin that misbehaves (FaultyController).

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "gtest/gtest.h"

#include "crom/diagnostic_msgs/msg/diagnostic_status.hpp"
#include "crom/geometry_msgs/msg/twist.hpp"
#include "crom/geometry_msgs/msg/twist_stamped.hpp"
#include "crom/nav_msgs/msg/odometry.hpp"

#include "easynav_common/Cycles.hpp"
#include "easynav_common/TFInfo.hpp"
#include "easynav_common/testing/Domain.hpp"
#include "easynav_common/Time.hpp"
#include "easynav_common/types/NavState.hpp"
#include "easynav_controller/ControllerNode.hpp"
#include "easynav_controller/fault_injection/FaultyController.hpp"
#include "easynav_core/VelocityCommand.hpp"
#include "easynav_common/testing/Initialize.hpp"

using namespace std::chrono_literals;
using easynav::ControllerNode;
using easynav::NavState;
using easynav::testing::in_cycles;
using easynav::testing::Parameters;
using crom::diagnostic_msgs::msg::DiagnosticStatus;
using crom::geometry_msgs::msg::Twist;
using crom::geometry_msgs::msg::TwistStamped;
using crom::nav_msgs::msg::Odometry;
using State = crom::State;

namespace
{

const char kCmdVel[] = "cmd_vel";
const char kFaulty[] = "easynav_controller/FaultyController";

}  // namespace

// ─── In its node: the robot is never sent what a faulty controller commands ──────────────────

class FaultyControllerTest : public ::testing::Test
{
protected:
  void SetUp() override {easynav::set_tf_info(easynav::TFInfo());}

  // The parameters of the official tests.
  static Parameters options(const std::string & fault, int fault_after)
  {
    return Parameters().set("controller_types", std::vector<std::string>{"ctrl"})
           .set("ctrl.plugin", kFaulty).set("ctrl.fault", fault)
           .set("ctrl.fault_after", fault_after).set("ctrl.linear_vel", 0.5)
           .set("ctrl.angular_vel", 0.0).set("robot_limits.max_linear_vel", 1.0)
           .set("robot_limits.max_angular_vel", 1.5).set("robot_limits.max_linear_acc", 2.0)
           .set("robot_limits.max_linear_decel", 4.0).set("use_cmd_vel_stamped", true)
           .set("cmd_timeout", 0.3);
  }

  void make_active_node(const Parameters & parameters)
  {
    node_ = std::make_unique<ControllerNode>(parameters.arguments());
    ASSERT_TRUE(easynav::make_transition(*node_, crom::Transition::Configure));
    ASSERT_TRUE(easynav::make_transition(*node_, crom::Transition::Activate));
    ASSERT_EQ(node_->state(), State::Active);
    localizer_.emplace(node_->nav_state().rt().view("localizer_node"));
    reader_.emplace(node_->nav_state().rt().view("test"));
  }

  void make_active_node(const std::string & fault, int fault_after)
  {
    make_active_node(options(fault, fault_after));
  }

  // One RT cycle, as SystemNode runs it: a fresh robot pose, the controller, then the
  // velocity output. What the robot is sent goes to linear_ and angular_.
  void step(crom::Cycle & cycle)
  {
    Odometry pose;
    pose.header.stamp = easynav::to_stamp(cycle.now());
    localizer_->set("robot_pose", pose);
    (void)node_->cycle_rt(cycle);
    node_->publish_cmd_vel_rt(cycle);
    if (!cmd_vel_.updated()) {return;}
    if (const auto * cmd = cmd_vel_.get()) {
      linear_.push_back(cmd->twist.linear.x);
      angular_.push_back(cmd->twist.angular.z);
      sent_at_ = cycle.now();
    }
  }

  // `n` RT cycles, one every `period`, late beyond `deadline` (by default, never). Only in
  // real time is "in time" promised (CROM 16.18), and there the deadline is at most the period.
  crom::RunReport cycles(
    std::uint64_t n, std::chrono::nanoseconds period = 1ms,
    std::chrono::nanoseconds deadline = 10s, crom::Realtime realtime = crom::Realtime::Off)
  {
    crom::RunReport total;
    // Cycles that were skipped (a loaded machine, a hang) are run all the same.
    for (int tries = 0; tries < 100 && total.steps < n; ++tries) {
      auto schedule = crom::Schedule::every(period);
      schedule.deadline(deadline).max_cycles(n - total.steps).handle_signals(false)
      .realtime(realtime);
      node_->activity(easynav::kRealTimeCycle, schedule, [this](crom::Cycle & cycle) {
          step(cycle);
        });
      const auto report = crom::run(*node_).activities.at(0);
      total.steps += report.steps;
      total.deadline_misses += report.deadline_misses;
      total.max_step = std::max(total.max_step, report.max_step);
      total.realtime = report.realtime;
    }
    EXPECT_EQ(total.steps, n);
    return total;
  }

  // The command the controller left in the navigation state.
  const TwistStamped & command()
  {
    reader_->begin_cycle();
    return reader_->get<TwistStamped>(kCmdVel);
  }

  // What the command guard says of the commands ("diagnostics.cmd_vel"), once it said it.
  std::optional<DiagnosticStatus> diagnostic()
  {
    reader_->begin_cycle();
    if (!reader_->has("diagnostics.cmd_vel")) {return std::nullopt;}
    return reader_->get<DiagnosticStatus>("diagnostics.cmd_vel");
  }

  void expect_everything_sent_is_finite() const
  {
    for (size_t i = 0; i < linear_.size(); ++i) {
      EXPECT_TRUE(std::isfinite(linear_[i]) && std::isfinite(angular_[i])) << i;
    }
  }

  void expect_nothing_but_stops_sent() const
  {
    for (size_t i = 0; i < linear_.size(); ++i) {
      EXPECT_DOUBLE_EQ(linear_[i], 0.0) << i;
      EXPECT_DOUBLE_EQ(angular_[i], 0.0) << i;
    }
  }

  easynav::testing::Domain domain_;
  crom::Component robot_ {"robot", "/", Parameters().arguments()};
  // What the robot is sent.
  crom::In<TwistStamped> cmd_vel_ {robot_.connect_in<TwistStamped>("cmd_vel_stamped")};
  std::unique_ptr<ControllerNode> node_;
  std::optional<NavState> localizer_;
  std::optional<NavState> reader_;
  std::vector<double> linear_;
  std::vector<double> angular_;
  crom::Time sent_at_;
};

TEST_F(FaultyControllerTest, NoFaultReachesTheCommandedVelocity)
{
  make_active_node("none", 0);
  cycles(600);
  ASSERT_FALSE(linear_.empty());
  EXPECT_DOUBLE_EQ(linear_.back(), 0.5);
  EXPECT_DOUBLE_EQ(angular_.back(), 0.0);
  ASSERT_GT(linear_.size(), 3u);
  EXPECT_LT(linear_[1], 0.5) << "a ramp, not a jump";
  for (size_t i = 1; i < linear_.size(); ++i) {
    EXPECT_GE(linear_[i], linear_[i - 1]) << i;
  }
  EXPECT_EQ(node_->held_by(), nullptr);
  EXPECT_FALSE(diagnostic()) << "nothing to say while all is fine";
}

TEST_F(FaultyControllerTest, NominalAngularVelocityIsCommandedWithinTheLimits)
{
  make_active_node(
    options("none", 0).set("ctrl.angular_vel", -0.8).set("robot_limits.max_angular_acc", 3.0));
  cycles(600);
  ASSERT_GT(angular_.size(), 3u);
  EXPECT_GT(angular_.front(), -0.8) << "a ramp, not a jump";
  EXPECT_DOUBLE_EQ(angular_.back(), -0.8);
  EXPECT_DOUBLE_EQ(linear_.back(), 0.5);
}

TEST_F(FaultyControllerTest, TheCommandIsLeftInTheNavStateStampedWithItsCycle)
{
  make_active_node(options("none", 0).set("ctrl.linear_vel", 0.3).set("ctrl.angular_vel", 0.2));
  crom::Time now;
  in_cycles(*node_, [](crom::Cycle &) {});
  auto schedule = crom::Schedule::every(1ms);
  schedule.max_cycles(3).handle_signals(false);
  node_->activity(
    easynav::kRealTimeCycle, schedule, [&](crom::Cycle & cycle) {
      now = cycle.now();
      step(cycle);
    });
  crom::run(*node_);
  EXPECT_DOUBLE_EQ(command().twist.linear.x, 0.3);
  EXPECT_DOUBLE_EQ(command().twist.angular.z, 0.2);
  EXPECT_EQ(easynav::to_time(command().header.stamp), now);
  EXPECT_EQ(command().header.frame_id, "base_link");
  // Written as its node: nobody else may.
  NavState other = reader_->view("recovery_manager_node");
  EXPECT_THROW(other.set(kCmdVel, TwistStamped()), std::runtime_error);
}

TEST_F(FaultyControllerTest, ByDefaultItCommandsHalfAMetrePerSecondWithoutFault)
{
  make_active_node(
    Parameters().set("controller_types", std::vector<std::string>{"ctrl"})
    .set("ctrl.plugin", kFaulty).set("use_cmd_vel_stamped", true));
  cycles(50);
  EXPECT_DOUBLE_EQ(command().twist.linear.x, 0.5);
  EXPECT_DOUBLE_EQ(command().twist.angular.z, 0.0);
  EXPECT_EQ(node_->param("ctrl.fault", std::string()).get(), "none");
  EXPECT_EQ(node_->param("ctrl.fault_after", std::int64_t{-1}).get(), 0);
  EXPECT_DOUBLE_EQ(node_->param("ctrl.hang_time", 0.0).get(), 1.0);
}

TEST_F(FaultyControllerTest, FreezingBeforeAnyCommandNeverMovesTheRobot)
{
  // Frozen from the start: the only command ever written is an unstamped zero.
  make_active_node("freeze", 0);
  cycles(600);
  expect_nothing_but_stops_sent();
  EXPECT_EQ(command(), TwistStamped());
  EXPECT_EQ(node_->state(), State::Active);
  EXPECT_FALSE(diagnostic()) << "a zero target does not time out";
}

TEST_F(FaultyControllerTest, UnknownFaultFailsToConfigure)
{
  for (const char * fault : {"melt", "", "Throw", "stop_publishing", "jump"}) {
    ControllerNode node(options(fault, 0).arguments());
    EXPECT_FALSE(easynav::make_transition(node, crom::Transition::Configure)) << fault;
    EXPECT_EQ(node.state(), State::Unconfigured) << fault;
    EXPECT_EQ(node.get_loaded_controller(), "") << "nothing is left loaded";
  }
}

TEST_F(FaultyControllerTest, EveryKnownFaultConfigures)
{
  for (const char * fault :
    {"none", "throw", "hang", "stop_proposing", "freeze", "max_velocity", "nan"})
  {
    ControllerNode node(options(fault, 0).arguments());
    EXPECT_TRUE(easynav::make_transition(node, crom::Transition::Configure)) << fault;
    EXPECT_EQ(node.get_loaded_controller(), "ctrl") << fault;
  }
}

// Regression: ControllerNode used to repropose the last "cmd_vel" in NavState, so a silent
// controller kept the robot moving forever.
TEST_F(FaultyControllerTest, ControllerThatStopsProposingIsStopped)
{
  make_active_node("stop_proposing", 600);
  cycles(600);
  ASSERT_FALSE(linear_.empty());
  ASSERT_DOUBLE_EQ(linear_.back(), 0.5);
  const auto last_good = easynav::to_time(command().header.stamp);

  cycles(600);  // ~0.6 s, longer than cmd_timeout
  EXPECT_DOUBLE_EQ(linear_.back(), 0.0);
  expect_everything_sent_is_finite();
  EXPECT_EQ(easynav::to_time(command().header.stamp), last_good) << "nothing written since";
  EXPECT_DOUBLE_EQ(command().twist.linear.x, 0.5) << "the last command stays, unfollowed";
  EXPECT_EQ(node_->state(), State::Active);
  const auto diag = diagnostic();
  ASSERT_TRUE(diag);
  EXPECT_EQ(diag->level, DiagnosticStatus::ERROR);
  EXPECT_EQ(diag->name, "cmd_vel");
  EXPECT_EQ(diag->hardware_id, "controller_node");
  EXPECT_NE(diag->message.find("0.3"), std::string::npos) << diag->message;
}

TEST_F(FaultyControllerTest, TheRobotKeepsItsSpeedUntilTheTimeoutOfASilentController)
{
  make_active_node("stop_proposing", 600);
  cycles(600);
  ASSERT_DOUBLE_EQ(linear_.back(), 0.5);
  const auto sent = linear_.size();
  cycles(150);  // Half the timeout: nobody says otherwise yet.
  EXPECT_EQ(linear_.size(), sent) << "nothing new to send";
  EXPECT_FALSE(diagnostic()) << "nor anything wrong to say";
  cycles(450);
  ASSERT_GT(linear_.size(), sent);
  for (size_t i = sent + 1; i < linear_.size(); ++i) {
    EXPECT_LE(linear_[i], linear_[i - 1]) << "braked, never sped up: " << i;
  }
  EXPECT_DOUBLE_EQ(linear_.back(), 0.0);
  ASSERT_TRUE(diagnostic());
  EXPECT_EQ(diagnostic()->level, DiagnosticStatus::ERROR);
}

TEST_F(FaultyControllerTest, ControllerThatFreezesIsStopped)
{
  // The same command, with the same stamp, again and again.
  make_active_node("freeze", 600);
  cycles(600);
  ASSERT_DOUBLE_EQ(linear_.back(), 0.5);
  const auto last_good = easynav::to_time(command().header.stamp);

  cycles(600);
  EXPECT_DOUBLE_EQ(linear_.back(), 0.0);
  EXPECT_EQ(easynav::to_time(command().header.stamp), last_good) << "its old stamp";
  EXPECT_DOUBLE_EQ(command().twist.linear.x, 0.5);
  EXPECT_EQ(node_->state(), State::Active);
  const auto diag = diagnostic();
  ASSERT_TRUE(diag);
  EXPECT_EQ(diag->level, DiagnosticStatus::ERROR);
}

TEST_F(FaultyControllerTest, ControllerThatThrowsIsStoppedAndEasyNavSurvives)
{
  make_active_node("throw", 600);
  cycles(600);
  ASSERT_DOUBLE_EQ(linear_.back(), 0.5);

  ASSERT_NO_THROW(cycles(600));
  EXPECT_DOUBLE_EQ(linear_.back(), 0.0);
  EXPECT_EQ(node_->state(), State::Active);
  // The base left a stop in the navigation state, in the frame of the robot.
  EXPECT_EQ(command().twist, Twist());
  EXPECT_EQ(command().header.frame_id, "base_link");
  expect_everything_sent_is_finite();
  EXPECT_FALSE(diagnostic()) << "a stop is commanded: nothing times out";
}

TEST_F(FaultyControllerTest, AThrowStopsTheRobotAtOnceNotAfterTheTimeout)
{
  make_active_node(options("throw", 600).set("cmd_timeout", 5.0));
  cycles(600);
  ASSERT_DOUBLE_EQ(linear_.back(), 0.5);
  cycles(250);  // 0.5 m/s at 4 m/s2: 0.125 s.
  EXPECT_DOUBLE_EQ(linear_.back(), 0.0);
}

TEST_F(FaultyControllerTest, ThrowingFromTheFirstUpdateNeverMovesTheRobot)
{
  make_active_node("throw", 0);
  ASSERT_NO_THROW(cycles(400));
  expect_nothing_but_stops_sent();
  EXPECT_EQ(command().twist, Twist());
  EXPECT_EQ(node_->state(), State::Active);
}

TEST_F(FaultyControllerTest, NaNCommandsAreNeverPublishedAndEndInAStop)
{
  make_active_node("nan", 600);
  cycles(1200);
  ASSERT_FALSE(linear_.empty());
  expect_everything_sent_is_finite();
  EXPECT_DOUBLE_EQ(linear_.back(), 0.0) << "only NaN: as silent as no command";
  EXPECT_TRUE(std::isnan(command().twist.linear.x)) << "it is in the navigation state";
  EXPECT_TRUE(std::isnan(command().twist.angular.z));
  EXPECT_EQ(node_->state(), State::Active);
  const auto diag = diagnostic();
  ASSERT_TRUE(diag);
  EXPECT_EQ(diag->level, DiagnosticStatus::ERROR);
}

TEST_F(FaultyControllerTest, NaNFromTheFirstUpdateNeverMovesTheRobot)
{
  make_active_node("nan", 0);
  cycles(400);
  expect_everything_sent_is_finite();
  expect_nothing_but_stops_sent();
}

TEST_F(FaultyControllerTest, ANaNIsAsNoCommandTheRobotBrakesAfterTheTimeout)
{
  // A command that is not finite is discarded (CommandGuard): the robot goes on with the last
  // valid one, as with a silent controller, and only the timeout brakes it.
  make_active_node("nan", 600);
  cycles(600);
  ASSERT_DOUBLE_EQ(linear_.back(), 0.5);
  const auto sent = linear_.size();
  cycles(150);  // Half the timeout: nothing valid says otherwise yet.
  EXPECT_EQ(linear_.size(), sent) << "nothing new to send";
  cycles(450);
  ASSERT_GT(linear_.size(), sent);
  for (size_t i = sent + 1; i < linear_.size(); ++i) {
    EXPECT_LE(linear_[i], linear_[i - 1]) << "braked, never sped up: " << i;
  }
  EXPECT_DOUBLE_EQ(linear_.back(), 0.0);
  expect_everything_sent_is_finite();
  ASSERT_TRUE(diagnostic());
  EXPECT_EQ(diagnostic()->level, DiagnosticStatus::ERROR);
}

TEST_F(FaultyControllerTest, HugeCommandsAreClampedToTheRobotLimits)
{
  make_active_node(options("max_velocity", 0).set("robot_limits.max_angular_acc", 3.0));
  cycles(1000);
  ASSERT_FALSE(linear_.empty());
  for (size_t i = 0; i < linear_.size(); ++i) {
    EXPECT_LE(std::abs(linear_[i]), 1.0) << i;
    EXPECT_LE(std::abs(angular_[i]), 1.5) << i;
  }
  EXPECT_DOUBLE_EQ(linear_.back(), 1.0);
  EXPECT_DOUBLE_EQ(angular_.back(), 1.5);
  EXPECT_DOUBLE_EQ(command().twist.linear.x, 1e3) << "what it asked for";
  EXPECT_DOUBLE_EQ(command().twist.angular.z, 1e3);
  EXPECT_FALSE(diagnostic()) << "clamped, not refused";
}

TEST_F(FaultyControllerTest, AHugeCommandAfterGoodOnesSpeedsUpOnlyWithinTheLimits)
{
  make_active_node(options("max_velocity", 600).set("robot_limits.max_angular_acc", 3.0));
  cycles(600);
  ASSERT_DOUBLE_EQ(linear_.back(), 0.5);
  const auto sent = linear_.size();
  cycles(100);
  ASSERT_GT(linear_.size(), sent);
  // 0.1 s at 2 m/s2: far from a jump to the limit (slack for a loaded machine).
  EXPECT_GT(linear_.back(), 0.5);
  EXPECT_LT(linear_[sent], 0.6) << "the first command after the fault";
  cycles(700);
  EXPECT_DOUBLE_EQ(linear_.back(), 1.0);
  EXPECT_DOUBLE_EQ(angular_.back(), 1.5);
}

TEST_F(FaultyControllerTest, HangingControllerIsDetectedByTheReceiverDeadline)
{
  // The controller blocks the RT cycle: nothing is published, the receiver notices. With a
  // keepalive each command is good for two of its periods: older, the receiver has none.
  make_active_node(
    options("hang", 30).set("ctrl.hang_time", 0.5).set("cmd_vel_keepalive_period", 0.05));
  crom::Component plc("plc", "/", Parameters().arguments());
  auto watchdog = plc.connect_in<TwistStamped>("cmd_vel_stamped");

  // The RT cycle runs in its own thread, as in EasyNav; the receiver looks meanwhile.
  bool real_time = false;
  const auto missed_during = [&](std::uint64_t n) {
      std::atomic<bool> done {false};
      std::thread rt([&] {
          real_time = cycles(n, 10ms, 10ms, crom::Realtime::IfPermitted).realtime.has_value();
          done = true;
        });
      int seen = 0;
      int missed = 0;
      while (!done) {
        if (watchdog.get() != nullptr) {
          ++seen;
          // (Looked at once the first command is out.)
        } else if (seen > 0) {
          ++missed;
        }
        std::this_thread::sleep_for(5ms);
      }
      rt.join();
      EXPECT_GT(seen, 0);
      return missed;
    };
  const int before = missed_during(30);
  if (real_time) {
    EXPECT_EQ(before, 0) << "in time before the fault";
  }
  ASSERT_FALSE(linear_.empty());
  ASSERT_DOUBLE_EQ(linear_.back(), 0.5);

  EXPECT_GT(missed_during(3), 0) << "every update hangs for ten periods of the keepalive";

  // After each hang the controller commands again: not a stale command, nothing timed out.
  EXPECT_DOUBLE_EQ(linear_.back(), 0.5);
  EXPECT_FALSE(diagnostic());
  EXPECT_EQ(node_->state(), State::Active);
}

// The same hang, as CROM tells it: the real-time cycles that end after their deadline.
TEST_F(FaultyControllerTest, HangingControllerIsDetectedByTheCycleDeadline)
{
  // The controller blocks the RT cycle: nothing is published meanwhile.
  make_active_node(options("hang", 30).set("ctrl.hang_time", 0.12));
  const auto before = cycles(30, 10ms, 10ms, crom::Realtime::IfPermitted);
  if (before.realtime) {
    EXPECT_EQ(before.deadline_misses, 0u) << "in time before the fault";
    EXPECT_LT(before.max_step, 10ms);
  }
  ASSERT_FALSE(linear_.empty());
  ASSERT_DOUBLE_EQ(linear_.back(), 0.5);
  const auto sent = linear_.size();

  const auto start = std::chrono::steady_clock::now();
  const auto during = cycles(3, 10ms, 10ms, crom::Realtime::IfPermitted);
  const auto taken = std::chrono::steady_clock::now() - start;
  EXPECT_GT(during.deadline_misses, 0u);
  EXPECT_GE(during.max_step, 120ms);
  EXPECT_GE(taken, 360ms) << "every update hangs";
  EXPECT_LT(taken, 2s);

  // After each hang the controller commands again: not a stale command, nothing timed out.
  ASSERT_GT(linear_.size(), sent);
  for (size_t i = sent; i < linear_.size(); ++i) {
    EXPECT_DOUBLE_EQ(linear_[i], 0.5) << i;
  }
  EXPECT_EQ(node_->state(), State::Active);
}

TEST_F(FaultyControllerTest, FaultAfterLetsTheFirstUpdatesThrough)
{
  make_active_node("stop_proposing", 10000);
  cycles(1000);
  EXPECT_DOUBLE_EQ(linear_.back(), 0.5);
  EXPECT_EQ(easynav::to_time(command().header.stamp), sent_at_) << "still commanding";
  EXPECT_FALSE(diagnostic());
}

TEST_F(FaultyControllerTest, ReconfiguringRestartsTheFaultCount)
{
  make_active_node("stop_proposing", 300);
  cycles(1000);
  ASSERT_DOUBLE_EQ(linear_.back(), 0.0);

  ASSERT_TRUE(easynav::make_transition(*node_, crom::Transition::Deactivate));
  ASSERT_TRUE(easynav::make_transition(*node_, crom::Transition::Cleanup));
  ASSERT_TRUE(easynav::make_transition(*node_, crom::Transition::Configure));
  ASSERT_TRUE(easynav::make_transition(*node_, crom::Transition::Activate));
  ASSERT_EQ(node_->state(), State::Active);

  linear_.clear();
  cycles(200);
  ASSERT_FALSE(linear_.empty());
  EXPECT_GT(linear_.back(), 0.0) << "it moves again until the fault comes back";

  cycles(800);
  EXPECT_DOUBLE_EQ(linear_.back(), 0.0) << "and it comes back";
}

TEST_F(FaultyControllerTest, DeactivatingAFaultyControllerLeavesTheRobotStopped)
{
  for (const char * fault : {"none", "max_velocity", "nan", "throw", "freeze"}) {
    linear_.clear();
    angular_.clear();
    make_active_node(options(fault, 100));
    cycles(150);
    ASSERT_TRUE(easynav::make_transition(*node_, crom::Transition::Deactivate)) << fault;
    // The stop of the transition is the last thing the robot was sent.
    ASSERT_TRUE(cmd_vel_.updated()) << fault;
    ASSERT_NE(cmd_vel_.get(), nullptr) << fault;
    EXPECT_EQ(cmd_vel_.get()->twist, Twist()) << fault;
    EXPECT_EQ(command().twist, Twist()) << fault;
    node_.reset();
  }
}

// ─── The plugin alone: what each fault writes, and from which update ─────────────────────────

class FaultyControllerPluginTest : public ::testing::Test
{
protected:
  void SetUp() override {easynav::set_tf_info(easynav::TFInfo());}

  static Parameters options(const std::string & fault, int fault_after = 0)
  {
    return Parameters().set("ctrl.fault", fault).set("ctrl.fault_after", fault_after)
           .set("ctrl.linear_vel", 0.4).set("ctrl.angular_vel", -0.3)
           .set("ctrl.hang_time", 0.05);
  }

  void make(const Parameters & parameters)
  {
    nav_state_ = NavState();
    reader_ = nav_state_.view("test");
    host_ = std::make_unique<crom::Component>(
      "faulty_controller_test", "/", parameters.arguments());
    controller_ = std::make_unique<easynav::FaultyController>();
    easynav::testing::initialize(*controller_, *host_, "ctrl");
  }

  void make(const std::string & fault, int fault_after = 0) {make(options(fault, fault_after));}

  // One update in a cycle of its own, without the base that contains its faults; returns
  // the time of that cycle.
  crom::Time update_rt()
  {
    crom::Time now;
    std::exception_ptr thrown;
    const auto report = in_cycles(
      *host_, [&](crom::Cycle & cycle) {
        const easynav::CycleInProgress in_progress(cycle);
        now = cycle.now();
        try {
          controller_->update_rt(nav_state_);
        } catch (...) {
          thrown = std::current_exception();
        }
      });
    last_step_ = report.max_step;
    if (thrown) {std::rethrow_exception(thrown);}
    return now;
  }

  bool has_command()
  {
    reader_.begin_cycle();
    return reader_.has(kCmdVel);
  }

  const TwistStamped & command()
  {
    reader_.begin_cycle();
    return reader_.get<TwistStamped>(kCmdVel);
  }

  crom::Time stamp() {return easynav::to_time(command().header.stamp);}

  easynav::testing::Domain domain_;
  std::unique_ptr<crom::Component> host_;
  std::unique_ptr<easynav::FaultyController> controller_;
  NavState nav_state_;
  NavState reader_ {nav_state_.view("test")};
  std::chrono::nanoseconds last_step_ {0};
};

TEST_F(FaultyControllerPluginTest, UnknownFaultsFailToInitialize)
{
  EXPECT_THROW(make("explode"), std::invalid_argument);
  try {
    make("explode");
    FAIL() << "it initialized";
  } catch (const std::invalid_argument & e) {
    EXPECT_STREQ(e.what(), "[ctrl] unknown fault: explode");
  }
}

TEST_F(FaultyControllerPluginTest, WithoutFaultItCommandsTheConfiguredVelocityStampedNow)
{
  make("none");
  for (int i = 0; i < 10; ++i) {
    const auto now = update_rt();
    EXPECT_EQ(stamp(), now) << i;
  }
  EXPECT_DOUBLE_EQ(command().twist.linear.x, 0.4);
  EXPECT_DOUBLE_EQ(command().twist.angular.z, -0.3);
  EXPECT_DOUBLE_EQ(command().twist.linear.y, 0.0);
  EXPECT_EQ(command().header.frame_id, "base_link");
}

TEST_F(FaultyControllerPluginTest, TheFrameIsTheOneOfTheRobot)
{
  easynav::TFInfo tf_info;
  tf_info.robot_frame = "chassis";
  easynav::set_tf_info(tf_info);
  make("none");
  update_rt();
  EXPECT_EQ(command().header.frame_id, "chassis");
  easynav::set_tf_info(easynav::TFInfo());
}

TEST_F(FaultyControllerPluginTest, TheFaultStartsExactlyAtItsUpdateWhateverTheCount)
{
  for (const int after : {-5, 0, 1, 2, 7}) {
    make("throw", after);
    const int nominal = after < 0 ? 0 : after;
    for (int i = 0; i < nominal; ++i) {
      ASSERT_NO_THROW(update_rt()) << after << ": " << i;
    }
    EXPECT_EQ(has_command(), nominal > 0) << after;
    for (int i = 0; i < 3; ++i) {
      try {
        update_rt();
        ADD_FAILURE() << after << ": no fault in update " << nominal + i;
      } catch (const std::runtime_error & e) {
        EXPECT_STREQ(e.what(), "injected fault");
      }
    }
  }
}

TEST_F(FaultyControllerPluginTest, ThrowWritesNothing)
{
  make("throw", 1);
  const auto last_good = update_rt();
  EXPECT_THROW(update_rt(), std::runtime_error);
  EXPECT_EQ(stamp(), last_good);
  EXPECT_DOUBLE_EQ(command().twist.linear.x, 0.4);
}

TEST_F(FaultyControllerPluginTest, HangBlocksAndThenCommands)
{
  make("hang", 2);
  for (int i = 0; i < 2; ++i) {
    update_rt();
    EXPECT_LT(last_step_, 40ms) << "in time before the fault: " << i;
  }
  for (int i = 0; i < 2; ++i) {
    const auto now = update_rt();
    EXPECT_GE(last_step_, 50ms) << i;
    EXPECT_LT(last_step_, 1s) << i;
    EXPECT_EQ(stamp(), now) << "stamped with its cycle, which started before the hang";
    EXPECT_DOUBLE_EQ(command().twist.linear.x, 0.4);
  }
}

TEST_F(FaultyControllerPluginTest, StopProposingWritesNothing)
{
  make("stop_proposing");
  for (int i = 0; i < 5; ++i) {
    EXPECT_NO_THROW(update_rt());
                                                            }
  EXPECT_FALSE(has_command());

  make("stop_proposing", 2);
  update_rt();
  const auto last_good = update_rt();
  for (int i = 0; i < 5; ++i) {
    EXPECT_NO_THROW(update_rt());
                                                            }
  EXPECT_EQ(stamp(), last_good);
  EXPECT_DOUBLE_EQ(command().twist.linear.x, 0.4);
}

TEST_F(FaultyControllerPluginTest, FreezeKeepsTheLastCommandAndItsStamp)
{
  make("freeze", 2);
  update_rt();
  const auto last_good = update_rt();
  for (int i = 0; i < 5; ++i) {
    EXPECT_GT(update_rt(), last_good) << "time goes on";
    EXPECT_EQ(stamp(), last_good) << i;
  }
  EXPECT_DOUBLE_EQ(command().twist.linear.x, 0.4);
  EXPECT_DOUBLE_EQ(command().twist.angular.z, -0.3);
}

TEST_F(FaultyControllerPluginTest, FrozenFromTheStartItWritesAnUnstampedStop)
{
  make("freeze");
  update_rt();
  ASSERT_TRUE(has_command());
  EXPECT_EQ(command(), TwistStamped());
}

TEST_F(FaultyControllerPluginTest, MaxVelocityCommandsAHugeVelocity)
{
  make("max_velocity", 1);
  update_rt();
  EXPECT_DOUBLE_EQ(command().twist.linear.x, 0.4);
  for (int i = 0; i < 3; ++i) {
    const auto now = update_rt();
    EXPECT_DOUBLE_EQ(command().twist.linear.x, 1e3) << i;
    EXPECT_DOUBLE_EQ(command().twist.angular.z, 1e3) << i;
    EXPECT_EQ(stamp(), now) << "stamped as a good one";
  }
}

TEST_F(FaultyControllerPluginTest, NanCommandsNaN)
{
  make("nan", 1);
  update_rt();
  EXPECT_TRUE(std::isfinite(command().twist.linear.x));
  for (int i = 0; i < 3; ++i) {
    const auto now = update_rt();
    EXPECT_TRUE(std::isnan(command().twist.linear.x)) << i;
    EXPECT_TRUE(std::isnan(command().twist.angular.z)) << i;
    EXPECT_EQ(stamp(), now) << "stamped as a good one";
    EXPECT_EQ(command().header.frame_id, "base_link");
  }
}

TEST_F(FaultyControllerPluginTest, InitializingAgainRestartsTheFaultCount)
{
  make("throw", 2);
  update_rt();
  update_rt();
  EXPECT_THROW(update_rt(), std::runtime_error);
  easynav::testing::initialize(*controller_, *host_, "ctrl");
  EXPECT_NO_THROW(update_rt());
  EXPECT_NO_THROW(update_rt());
  EXPECT_THROW(update_rt(), std::runtime_error);
}

TEST_F(FaultyControllerPluginTest, TheBaseContainsTheThrowAndLeavesAStop)
{
  make("throw", 1);
  crom::Time now;
  for (int i = 0; i < 3; ++i) {
    EXPECT_NO_THROW(
      in_cycles(
        *host_, [&](crom::Cycle & cycle) {
          now = cycle.now();
          controller_->internal_update_rt(cycle, nav_state_);
        })) << i;
    EXPECT_EQ(stamp(), now) << i;
    EXPECT_DOUBLE_EQ(command().twist.linear.x, i == 0 ? 0.4 : 0.0) << i;
    EXPECT_DOUBLE_EQ(command().twist.angular.z, i == 0 ? -0.3 : 0.0) << i;
  }
}
