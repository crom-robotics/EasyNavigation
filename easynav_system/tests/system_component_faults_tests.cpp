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
/// \brief The whole of EasyNav, running, with a localizer, a planner or a maps manager that
/// misbehaves (FaultyLocalizer, FaultyPlanner, FaultyMapsManager).

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "gtest/gtest.h"

#include "crom/nav_msgs/msg/path.hpp"

#include "easynav_common/Time.hpp"
#include "easynav_common/testing/LogCapture.hpp"
#include "easynav_system/SystemNode.hpp"

#include "SystemHarness.hpp"

using namespace std::chrono_literals;
using namespace easynav_system_tests;  // NOLINT(build/namespaces)
using crom::nav_msgs::msg::Path;
using State = crom::State;

namespace
{
// The stages of the real-time loop (the safety one goes first) and of the slow one, in order.
constexpr std::size_t kLocalizerRtStage = 2;
constexpr std::size_t kControllerStage = 3;
constexpr std::size_t kMapsStage = 1;
constexpr std::size_t kPlannerStage = 3;
// Updates of the localizer before its fault: 0.3 s at 100 Hz.
constexpr int kFaultAfter = 30;
}  // namespace

// EasyNav with a healthy controller that commands 0.5 m/s at 50 Hz, a localizer that knows
// where the robot is at 100 Hz, and the faults each test gives; and a robot that keeps every
// command it is sent.
class SystemComponentFaultsTest : public SystemTest
{
protected:
  static std::vector<std::string> parameters(const std::vector<std::string> & more = {})
  {
    return arguments(
      together(
    {
      faulty("controller", "none", 0, {"linear_vel:=0.5", "rt_freq:=50.0"}),
      faulty("localizer", "none", 0, {"rt_freq:=100.0"}),
      {"controller_node:robot_limits.max_linear_acc:=10.0",
        "controller_node:use_cmd_vel_stamped:=true"},
      more}));
  }

  // EasyNav running and active with these faults.
  void start(const std::vector<std::string> & more = {})
  {
    system_ = std::make_unique<SystemNode>(parameters(more));
    seen_.emplace(*system_, "reader");
    run_ = std::make_unique<Running>(*system_);
    ASSERT_TRUE(run_->wait_for(State::Active));
  }

  void expect_still_running() const
  {
    EXPECT_EQ(system_->state(), State::Active);
    EXPECT_FALSE(system_->is_shutdown_requested()) << system_->get_shutdown_reason();
  }

  // The robot pose now, if there is one.
  std::optional<Odometry> pose()
  {
    if (!look(*seen_).has("robot_pose")) {return std::nullopt;}
    return seen_->get<Odometry>("robot_pose");
  }

  // Waits until the robot pose is reported as an error that says `what`.
  bool pose_is_reported(const std::string & what)
  {
    return until(
      [&] {
        const auto told = diagnostic(*seen_, "diagnostics.robot_pose");
        return told && told->level == DiagnosticStatus::ERROR &&
               told->message.find(what) != std::string::npos;
      });
  }

  // Waits until the pose is the same one, stamp and all, for 300 ms (30 periods of its
  // localizer): that pose.
  std::optional<Odometry> pose_once_it_stays()
  {
    std::optional<Odometry> last;
    const bool stays = until(
      [&] {
        last = pose();
        std::this_thread::sleep_for(300ms);
        return last && pose() == last;
      });
    return stays ? last : std::nullopt;
  }

  // Waits until the path is as `wanted` says.
  bool path_is(const std::function<bool(const Path &)> & wanted)
  {
    return until([&] {return look(*seen_).has("path") && wanted(seen_->get<Path>("path"));});
  }

  // From the command `from` on, every command sent is to go at 0.5 m/s.
  void expect_moving_all_along(std::size_t from)
  {
    const auto & sent = robot_.listen();
    ASSERT_GT(sent.size(), from);
    for (std::size_t i = from; i < sent.size(); ++i) {
      EXPECT_DOUBLE_EQ(sent[i].twist.linear.x, 0.5) << i;
      EXPECT_DOUBLE_EQ(sent[i].twist.angular.z, 0.0) << i;
    }
  }

  // Nothing the robot was sent is beyond what its controller wants, or not a number.
  void expect_sent_sane()
  {
    const auto & sent = robot_.listen();
    for (std::size_t i = 0; i < sent.size(); ++i) {
      const auto & twist = sent[i].twist;
      for (const double v : {twist.linear.x, twist.linear.y, twist.linear.z, twist.angular.x,
          twist.angular.y, twist.angular.z})
      {
        EXPECT_TRUE(std::isfinite(v)) << i;
      }
      EXPECT_GE(twist.linear.x, 0.0) << i;
      EXPECT_LE(twist.linear.x, 0.5 + 1e-9) << i;
      EXPECT_DOUBLE_EQ(twist.angular.z, 0.0) << i;
    }
  }

  // EasyNav ends in order, and the last word to the robot is an exact stop.
  SystemNode::Result expect_ends_stopped()
  {
    expect_sent_sane();
    const auto result = run_->end();
    EXPECT_TRUE(result.ok) << result.reason;
    const auto & sent = robot_.listen();
    EXPECT_FALSE(sent.empty());
    if (!sent.empty()) {
      EXPECT_TRUE(stopped(sent.back().twist)) << sent.back().twist.linear.x;
    }
    return result;
  }

  CommandedRobot robot_;
  std::unique_ptr<SystemNode> system_;
  std::optional<TestView> seen_;
  std::unique_ptr<Running> run_;
};

// ─── Localizer ──────────────────────────────────────────────────────────────────────────────

// Official. What CROM counts is asserted here; "diagnostics.rt_cycle" comes with the
// reaction to late cycles.
TEST_F(SystemComponentFaultsTest, AHangingLocalizerMakesTheRtCyclesLate)
{
  // Each update blocks the real-time loop (10 ms a cycle) for 30 ms.
  start(faulty("localizer", "hang", 20, {"rt_freq:=100.0", "hang_time:=0.03"}));
  ASSERT_TRUE(robot_.is_sent(moving_at(0.5)));
  const auto reached = robot_.sent().size() - 1;
  ASSERT_TRUE(robot_.listen_over(reached, 600ms));
  // Late, not lost: after each hang there is a pose of now, and the controller commands.
  expect_moving_all_along(reached);
  expect_still_running();
  const auto result = expect_ends_stopped();
  // Each hang is longer than the period: late on any load.
  EXPECT_GT(result.rt.whole.deadline_misses, 0u);
  EXPECT_GE(result.rt.stages.at(kLocalizerRtStage).max_step, 30ms);
}

// A localizer failing with the fault of the test after kFaultAfter updates.
class LocalizerFaultTest
  : public SystemComponentFaultsTest, public ::testing::WithParamInterface<const char *>
{
protected:
  std::vector<std::string> faulty_localizer(const std::vector<std::string> & more = {}) const
  {
    return together(
      {faulty("localizer", GetParam(), kFaultAfter, {"rt_freq:=100.0", "jump_distance:=5.0"}),
        more});
  }
};

TEST_F(SystemComponentFaultsTest, AHealthyLocalizerIsNotReported)
{
  // A pose never older than 0.2 s is a promise of real time only (CROM 16.18).
  start({"system_node:safety.max_pose_age:=0.2", "system_node:use_real_time:=true"});
  ASSERT_TRUE(robot_.is_sent(moving_at(0.5)));
  const auto reached = robot_.sent().size() - 1;
  ASSERT_TRUE(robot_.listen_over(reached, 600ms));
  if (real_time()) {
    EXPECT_FALSE(diagnostic(*seen_, "diagnostics.robot_pose"));
  }
  expect_moving_all_along(reached);
  expect_ends_stopped();
}

TEST_F(SystemComponentFaultsTest, ANanPoseIsReported)
{
  start(faulty("localizer", "nan", 0, {"rt_freq:=100.0"}));
  EXPECT_TRUE(pose_is_reported("not finite"));
  expect_still_running();
  expect_ends_stopped();
}

TEST_F(SystemComponentFaultsTest, AJumpingPoseIsStillUpToDate)
{
  // Detecting jumps is the localizer's own business (e.g. AMCL's convergence evaluator).
  start(faulty("localizer", "jump", 0, {"rt_freq:=100.0"}));
  ASSERT_TRUE(until([&] {return pose().has_value();}));
  robot_.listen_for(300ms);
  EXPECT_FALSE(diagnostic(*seen_, "diagnostics.robot_pose"));
  expect_ends_stopped();
}

// The faults that leave EasyNav without a pose of now.
class LocalizerLosesThePoseTest : public LocalizerFaultTest {};

TEST_P(LocalizerLosesThePoseTest, ItIsContainedAndTheLastPoseStays)
{
  easynav::testing::LogCapture log;
  start(faulty_localizer());
  ASSERT_TRUE(robot_.is_sent(moving_at(0.5)));
  const auto last = pose_once_it_stays();
  ASSERT_TRUE(last);
  EXPECT_DOUBLE_EQ(last->pose.pose.position.x, 0.0);
  EXPECT_EQ(last->header.frame_id, "map");

  robot_.listen_for(500ms);
  expect_still_running();
  EXPECT_EQ(pose(), last) << "nobody wrote another pose";
  if (std::string(GetParam()) == "throw") {
    EXPECT_GE(
      log.count({"Exception in update_rt() of localizer [dummy]: injected fault"}, "ERROR"), 1u);
  }
  const auto result = expect_ends_stopped();
  EXPECT_GT(result.rt.stages.at(kLocalizerRtStage).steps, kFaultAfter) <<
    "its stage ran on after its fault";
  EXPECT_EQ(pose(), last);
}

// Outside safety mode it is only told: the robot goes on (official rule).
TEST_P(LocalizerLosesThePoseTest, TheOldPoseIsAnErrorAndTheRobotGoesOn)
{
  start(faulty_localizer({"system_node:safety.max_pose_age:=0.2"}));
  ASSERT_TRUE(robot_.is_sent(moving_at(0.5)));
  const auto reached = robot_.sent().size() - 1;
  ASSERT_TRUE(pose_is_reported("s old"));
  ASSERT_TRUE(robot_.listen_over(reached, 300ms));
  expect_moving_all_along(reached);
  EXPECT_FALSE(value_of<bool>(*seen_, "inhibit_motion"));
  expect_still_running();
  expect_ends_stopped();
}

// In safety mode it stops the robot, which stays stopped.
TEST_P(LocalizerLosesThePoseTest, InSafetyModeTheRobotIsBrakedOnceThePoseIsTooOld)
{
  if (!real_time()) {GTEST_SKIP() << "needs real-time scheduling, not allowed here";}
  SafetyChannel channel(channel_status(false));
  start(
    together(
      {safe(), faulty_localizer({"system_node:safety.max_pose_age:=0.2"}),
        {"system_node:safety.rt_monitor.max_late_cycles:=64"}}));
  ASSERT_TRUE(robot_.is_sent(moving_at(0.5)));
  const auto moving = robot_.sent().size() - 1;
  ASSERT_TRUE(robot_.is_sent(stopped));
  const auto & sent = robot_.listen();
  for (std::size_t i = moving + 1; i < sent.size(); ++i) {
    EXPECT_LE(sent[i].twist.linear.x, sent[i - 1].twist.linear.x) << "only braked: " << i;
  }
  EXPECT_TRUE(pose_is_reported("s old"));
  EXPECT_TRUE(value_of<bool>(*seen_, "inhibit_motion"));
  const auto braked = sent.size();
  robot_.listen_for(400ms);
  for (std::size_t i = braked; i < robot_.sent().size(); ++i) {
    EXPECT_TRUE(stopped(robot_.sent()[i].twist)) << i;
  }
  expect_still_running();
  expect_ends_stopped();
}

TEST_P(LocalizerLosesThePoseTest, ConfiguredAgainItLocalizesUntilTheFaultComesBack)
{
  start(faulty_localizer());
  auto last = pose_once_it_stays();
  ASSERT_TRUE(last);
  for (int round = 0; round < 2; ++round) {
    ASSERT_TRUE(run_->reconfigure()) << run_->why();
    // A pose of now again...
    ASSERT_TRUE(
      until(
        [&] {
          const auto now = pose();
          return now && easynav::to_time(now->header.stamp) > easynav::to_time(last->header.stamp);
        })) << round;
    // ...until its count of updates gets to the fault again.
    const auto again = pose_once_it_stays();
    ASSERT_TRUE(again) << round;
    EXPECT_GT(easynav::to_time(again->header.stamp), easynav::to_time(last->header.stamp));
    last = again;
    expect_still_running();
  }
  expect_ends_stopped();
}

INSTANTIATE_TEST_SUITE_P(
  Faults, LocalizerLosesThePoseTest, ::testing::Values("throw", "stop_publishing", "freeze"));

// The faults that leave a pose of now that is wrong.
class LocalizerWrongPoseTest : public LocalizerFaultTest {};

TEST_P(LocalizerWrongPoseTest, ItIsContainedAndTheCommandsStayFinite)
{
  const bool nan = std::string(GetParam()) == "nan";
  const auto wrong = [&](const Odometry & odom) {
      const double x = odom.pose.pose.position.x;
      return nan ? std::isnan(x) : x == 5.0;
    };
  start(faulty_localizer());
  ASSERT_TRUE(robot_.is_sent(moving_at(0.5)));
  ASSERT_TRUE(until([&] {const auto now = pose(); return now && wrong(*now);}));
  const auto first = pose();

  // The pose is of now: the controller goes on, and what it commands is what the robot is sent.
  const auto faulty_from = robot_.listen().size();
  ASSERT_TRUE(robot_.listen_over(faulty_from, 500ms));
  expect_moving_all_along(faulty_from);
  const auto later = pose();
  ASSERT_TRUE(later);
  EXPECT_TRUE(wrong(*later)) << "the fault stays";
  EXPECT_GT(easynav::to_time(later->header.stamp), easynav::to_time(first->header.stamp)) <<
    "stamped again and again";
  expect_still_running();
  expect_ends_stopped();
}

INSTANTIATE_TEST_SUITE_P(Faults, LocalizerWrongPoseTest, ::testing::Values("nan", "jump"));

// Faulty from its first update: there was never a good pose.
class LocalizerFaultyFromTheStartTest
  : public SystemComponentFaultsTest, public ::testing::WithParamInterface<const char *>
{
};

TEST_P(LocalizerFaultyFromTheStartTest, ItIsContainedAndTheCommandsStaySane)
{
  const std::string fault = GetParam();
  start(faulty("localizer", fault, 0, {"rt_freq:=100.0", "hang_time:=0.03"}));
  robot_.listen_for(700ms);
  expect_still_running();
  if (fault == "throw" || fault == "stop_publishing") {
    EXPECT_FALSE(pose()) << "nobody localized";
    // Nothing to compute with: only stops.
    for (const auto & cmd : robot_.sent()) {
      EXPECT_TRUE(stopped(cmd.twist)) << cmd.twist.linear.x;
    }
  } else if (fault == "freeze") {
    // A pose of no time, as if it had not localized yet: not reported (official rule).
    ASSERT_TRUE(pose());
    EXPECT_EQ(easynav::to_time(pose()->header.stamp), crom::Time());
  } else {
    ASSERT_TRUE(pose());
  }
  const auto result = expect_ends_stopped();
  EXPECT_GT(result.rt.stages.at(kLocalizerRtStage).steps, 0u);
}

INSTANTIATE_TEST_SUITE_P(
  Faults, LocalizerFaultyFromTheStartTest,
  ::testing::Values("throw", "stop_publishing", "freeze", "nan", "jump", "hang"));

// ─── Planner and maps manager (the slow loop) ───────────────────────────────────────────────

TEST_F(SystemComponentFaultsTest, AThrowingPlannerOrMapsManagerDoesNotStopEasyNav)
{
  easynav::testing::LogCapture log;
  start(
    together(
      {faulty("planner", "throw", 0, {"freq:=100.0"}),
        faulty("maps_manager", "throw", 0, {"freq:=100.0"})}));
  ASSERT_TRUE(robot_.is_sent(moving_at(0.5)));
  const auto reached = robot_.sent().size() - 1;
  ASSERT_TRUE(robot_.listen_over(reached, 500ms));
  expect_moving_all_along(reached);  // The real-time loop and the controller go on.
  expect_still_running();
  EXPECT_FALSE(look(*seen_).has("path")) << "a planner that throws leaves none";
  const auto result = expect_ends_stopped();
  EXPECT_GT(result.slow.stages.at(kPlannerStage).steps, 0u);
  EXPECT_GT(result.slow.stages.at(kMapsStage).steps, 0u);
  EXPECT_GE(log.count({"Exception in update() of planner [dummy]: injected fault"}, "ERROR"), 1u);
  EXPECT_GE(
    log.count({"Exception in update() of maps manager [dummy]: injected fault"}, "ERROR"), 1u);
}

TEST_F(SystemComponentFaultsTest, ANanPathIsDiscardedSoTheControllerHasNothingToFollow)
{
  start(faulty("planner", "nan", 0, {"freq:=100.0"}));
  // A goal ahead, and a pose: the planner has something to plan.
  Navigator navigator;
  ASSERT_TRUE(navigator.navigate_to(2.0));

  ASSERT_TRUE(
    until([&] {return easynav_system_tests::diagnostic(*seen_, "diagnostics.path").has_value();}));
  ASSERT_TRUE(path_is([](const Path & path) {return path.poses.empty();}));
  const auto diag = easynav_system_tests::diagnostic(*seen_, "diagnostics.path");
  ASSERT_TRUE(diag);
  EXPECT_EQ(diag->level, DiagnosticStatus::ERROR);
  EXPECT_EQ(diag->message, "The planner produced a non-finite path: discarded");
  const auto group = seen_->get_group_keys("diagnostics");
  EXPECT_NE(std::find(group.begin(), group.end(), "diagnostics.path"), group.end());
  expect_still_running();
  expect_ends_stopped();
}

TEST_F(SystemComponentFaultsTest, ANanPathIsReportedUntilAHealthyPlannerIsConfigured)
{
  const auto path_diagnostic = [&] {
      return easynav_system_tests::diagnostic(*seen_, "diagnostics.path");
    };
  // Healthy for its first updates: a path of eleven poses to the goal, and nothing to report.
  start(faulty("planner", "nan", 1000000, {"freq:=100.0"}));
  Navigator navigator;
  ASSERT_TRUE(navigator.navigate_to(2.0));
  ASSERT_TRUE(path_is([](const Path & path) {return path.poses.size() == 11u;}));
  EXPECT_FALSE(path_diagnostic());

  // Faulty from its first update now: discarded and reported.
  ASSERT_TRUE(run_->set_parameter("/planner_node", {"dummy.fault_after", 0})) << run_->why();
  ASSERT_TRUE(run_->reconfigure()) << run_->why();
  ASSERT_TRUE(until([&] {const auto d = path_diagnostic(); return d && d->level == 2;}));
  ASSERT_TRUE(path_is([](const Path & path) {return path.poses.empty();}));

  // Healthy again: the mission was kept, and so there is a path; the report is cleared.
  ASSERT_TRUE(run_->set_parameter("/planner_node", {"dummy.fault", std::string("none")})) <<
    run_->why();
  ASSERT_TRUE(run_->reconfigure()) << run_->why();
  ASSERT_TRUE(until([&] {const auto d = path_diagnostic(); return d && d->level == 0;}));
  ASSERT_TRUE(
    path_is(
      [](const Path & path) {
        return path.poses.size() == 11u && path.poses.back().pose.position.x == 2.0;
      }));
  EXPECT_EQ(path_diagnostic()->message, "Path finite");
  expect_still_running();
  expect_ends_stopped();
}

// A planner that plans for two seconds (200 updates), and then fails with the fault of the test.
class PlannerFaultTest
  : public SystemComponentFaultsTest, public ::testing::WithParamInterface<const char *>
{
protected:
  static bool finite(const Path & path)
  {
    for (const auto & pose : path.poses) {
      if (!std::isfinite(pose.pose.position.x) || !std::isfinite(pose.pose.position.y)) {
        return false;
      }
    }
    return true;
  }

  // Waits until the path is the same one, stamp and all, for 300 ms: that path.
  std::optional<Path> path_once_it_stays()
  {
    std::optional<Path> last;
    const bool stays = until(
      [&] {
        last = look(*seen_).get<Path>("path");
        std::this_thread::sleep_for(300ms);
        return look(*seen_).get<Path>("path") == *last;
      });
    return stays ? last : std::nullopt;
  }
};

TEST_P(PlannerFaultTest, TheRobotKeepsBeingCommandedAndThePathLeftIsFinite)
{
  const std::string fault = GetParam();
  start(faulty("planner", fault, 200, {"freq:=100.0", "hang_time:=0.3"}));
  Navigator navigator;
  ASSERT_TRUE(navigator.navigate_to(2.0));
  ASSERT_TRUE(path_is([](const Path & path) {return path.poses.size() == 11u;}));
  ASSERT_TRUE(robot_.is_sent(moving_at(0.5)));
  const auto reached = robot_.sent().size() - 1;

  // Once it fails: what each fault leaves as the path.
  if (fault == "empty_path" || fault == "nan") {
    ASSERT_TRUE(path_is([](const Path & path) {return path.poses.empty();}));
    std::this_thread::sleep_for(100ms);
    EXPECT_TRUE(look(*seen_).get<Path>("path").poses.empty()) << "and it stays so";
  } else if (fault == "throw" || fault == "freeze") {
    const auto last = path_once_it_stays();
    ASSERT_TRUE(last);
    EXPECT_EQ(last->poses.size(), 11u) << "the last good one";
    EXPECT_TRUE(finite(*last));
  } else {
    // It hangs, and then plans: a path of now, late. Each update a new "path": some past its
    // fault, counted by updates, not by time.
    ASSERT_TRUE(until([&] {return look(*seen_).changes("path") > 205u;}));
    EXPECT_EQ(look(*seen_).get<Path>("path").poses.size(), 11u);
  }
  robot_.listen_for(300ms);
  EXPECT_TRUE(finite(look(*seen_).get<Path>("path")));
  expect_moving_all_along(reached);
  expect_still_running();
  const auto result = expect_ends_stopped();
  EXPECT_GT(result.slow.stages.at(kPlannerStage).steps, 200u) << "it did get to its fault";
}

INSTANTIATE_TEST_SUITE_P(
  Faults, PlannerFaultTest, ::testing::Values("throw", "hang", "empty_path", "freeze", "nan"));

// A planner or a maps manager that blocks the slow loop for `hang_time` in every update.
class SlowLoopHangTest
  : public SystemComponentFaultsTest, public ::testing::WithParamInterface<const char *>
{
protected:
  std::vector<std::string> hanging(const std::string & hang_time) const
  {
    return faulty(GetParam(), "hang", 0, {"freq:=100.0", "hang_time:=" + hang_time});
  }

  std::size_t stage() const
  {
    return std::string(GetParam()) == "planner" ? kPlannerStage : kMapsStage;
  }
};

// Official: AHangingPlannerDoesNotDelayTheRtCycle and AHangingMapsManagerDoesNotDelayTheRtCycle.
TEST_P(SlowLoopHangTest, DoesNotDelayTheRtCycle)
{
  // That nothing is late can only be asserted if the load of the machine cannot delay the cycle.
  if (!real_time()) {
    GTEST_SKIP() << "needs real-time scheduling, not allowed here";
  }
  start(together({hanging("0.2"), {"system_node:use_real_time:=true"}}));
  ASSERT_TRUE(robot_.is_sent(moving_at(0.5)));
  robot_.listen_for(1000ms);
  expect_still_running();
  const auto result = expect_ends_stopped();
  ASSERT_TRUE(result.rt.whole.realtime.has_value());
  EXPECT_GE(result.slow.stages.at(stage()).steps, 2u) << "it did hang the slow loop";
  EXPECT_GE(result.slow.stages.at(stage()).max_step, 200ms);
  EXPECT_GT(result.rt.whole.steps, 80u);
  EXPECT_EQ(result.rt.whole.deadline_misses, 0u) << "no real-time cycle was late";
  EXPECT_EQ(result.rt.whole.skipped, 0u);
}

TEST_P(SlowLoopHangTest, TheOtherLoopsGoOnAndTheRobotKeepsBeingCommanded)
{
  // The real-time loop in real time where it is permitted: then how long its cycles take is
  // asserted too; on any load, that it goes on and the robot keeps being commanded.
  start(together({hanging("0.5"), {"system_node:use_real_time:=true"}}));
  ASSERT_TRUE(robot_.is_sent(moving_at(0.5)));
  const auto reached = robot_.sent().size() - 1;
  // Commanded while the slow loop hung: 1.5 s of the robot's time, by the stamps.
  ASSERT_TRUE(robot_.listen_over(reached, 1500ms));
  expect_moving_all_along(reached);
  expect_still_running();
  const auto result = expect_ends_stopped();
  const auto & hung = result.slow.stages.at(stage());
  EXPECT_GE(hung.steps, 2u);
  EXPECT_GE(hung.max_step, 500ms);
  // How long the other cycles took, and how many there were, is promised in real time only.
  if (result.rt.whole.realtime) {
    EXPECT_LT(result.rt.whole.max_step, 250ms) << "no real-time cycle waited for it";
    EXPECT_GT(result.rt.whole.steps, 10u * hung.steps);
    EXPECT_GT(result.rt.stages.at(kControllerStage).steps, 5u * hung.steps);
  }
}

INSTANTIATE_TEST_SUITE_P(
  Components, SlowLoopHangTest, ::testing::Values("planner", "maps_manager"));

// ─── Faults when it is configured ───────────────────────────────────────────────────────────

class ComponentFailsToConfigureTest
  : public SystemComponentFaultsTest, public ::testing::WithParamInterface<const char *>
{
};

TEST_P(ComponentFailsToConfigureTest, EasyNavDoesNotStartAndWithItFixedItDoes)
{
  {
    // Its plugin throws when it is initialized.
    easynav::testing::LogCapture log;
    SystemNode system(parameters(faulty(GetParam(), "melt")));
    const auto begin = std::chrono::steady_clock::now();
    const auto result = system.run();
    EXPECT_LT(std::chrono::steady_clock::now() - begin, 5s) << "it does not stay waiting";
    EXPECT_FALSE(result.ok);
    EXPECT_EQ(result.reason, "Unable to configure EasyNav");
    EXPECT_GE(log.count({"unknown fault: melt"}, "ERROR"), 1u);
    for (const auto & stage : result.rt.stages) {
      EXPECT_EQ(stage.steps, 0u) << "nothing of EasyNav ever ran";
    }
    EXPECT_EQ(system.state(), State::Finalized);
    for (const auto & cmd : robot_.listen_for(100ms)) {
      EXPECT_TRUE(stopped(cmd.twist)) << "the robot was never sent anything but stops";
    }
  }
  // With the parameter put right, another EasyNav starts and moves the robot.
  SystemNode system(parameters(faulty(GetParam(), "none")));
  Running run(system, 50);
  ASSERT_TRUE(until([&] {robot_.listen(); return system.state() == State::Finalized;}));
  const auto result = run.join();
  EXPECT_TRUE(result.ok) << result.reason;
  const auto & sent = robot_.listen();
  ASSERT_FALSE(sent.empty());
  bool moved = false;
  for (const auto & cmd : sent) {
    moved = moved || moving_at(0.5)(cmd.twist);
  }
  EXPECT_TRUE(moved);
  EXPECT_TRUE(stopped(sent.back().twist)) << "and when it ends, the last word is a stop";
  expect_sent_sane();
}

INSTANTIATE_TEST_SUITE_P(
  Components, ComponentFailsToConfigureTest,
  ::testing::Values("controller", "localizer", "planner", "maps_manager"));

// ─── Everything at once ─────────────────────────────────────────────────────────────────────

TEST_F(SystemComponentFaultsTest, WithEveryComponentThrowingTheRobotIsOnlySentStops)
{
  start(
    together(
      {faulty("controller", "throw", 0, {"rt_freq:=50.0"}),
        faulty("localizer", "throw", 0, {"rt_freq:=100.0"}),
        faulty("planner", "throw", 0, {"freq:=100.0"}),
        faulty("maps_manager", "throw", 0, {"freq:=100.0"})}));
  for (const auto & cmd : robot_.listen_for(700ms)) {
    EXPECT_TRUE(stopped(cmd.twist)) << cmd.twist.linear.x;
  }
  expect_still_running();
  EXPECT_FALSE(pose()) << "nobody localized";
  const auto result = expect_ends_stopped();
  EXPECT_GT(result.rt.stages.at(kLocalizerRtStage).steps, 0u);
  EXPECT_GT(result.rt.stages.at(kControllerStage).steps, 0u);
  EXPECT_GT(result.slow.stages.at(kPlannerStage).steps, 0u);
  EXPECT_GT(result.slow.stages.at(kMapsStage).steps, 0u);
  for (const auto & cmd : robot_.sent()) {
    EXPECT_TRUE(stopped(cmd.twist));
  }
}

TEST_F(SystemComponentFaultsTest, WithEveryComponentFailingInTurnTheRobotIsNeverSentMoreThanAsked)
{
  // All of them healthy at first, and then each with a fault of its own: the maps manager
  // after 0.5 s, the planner after 1 s, the localizer after 2 s, the controller after 3 s.
  start(
    together(
      {faulty("controller", "max_velocity", 150, {"linear_vel:=0.5", "rt_freq:=50.0"}),
        faulty("localizer", "nan", 200, {"rt_freq:=100.0"}),
        faulty("planner", "nan", 100, {"freq:=100.0"}),
        faulty("maps_manager", "throw", 50, {"freq:=100.0"}),
        {"controller_node:robot_limits.max_linear_vel:=0.5"}}));
  Navigator navigator;
  ASSERT_TRUE(navigator.navigate_to(2.0));
  ASSERT_TRUE(robot_.is_sent(moving_at(0.5)));
  // The planner discards its path, the pose is not a number, the controller asks for 1000 m/s.
  ASSERT_TRUE(path_is([](const Path & path) {return path.poses.empty();}));
  ASSERT_TRUE(until([&] {return std::isnan(pose()->pose.pose.position.x);}));
  robot_.listen();
  ASSERT_TRUE(
    until(
      [&] {
        robot_.listen();
        return look(*seen_).get<TwistStamped>("cmd_vel").twist.linear.x == 1e3;
      }));
  robot_.listen_for(500ms);
  expect_still_running();
  // The limits of the robot hold.
  const auto & sent = robot_.listen();
  for (std::size_t i = 0; i < sent.size(); ++i) {
    EXPECT_TRUE(std::isfinite(sent[i].twist.linear.x)) << i;
    EXPECT_TRUE(std::isfinite(sent[i].twist.angular.z)) << i;
    EXPECT_LE(std::abs(sent[i].twist.linear.x), 0.5 + 1e-9) << i;
    EXPECT_LE(std::abs(sent[i].twist.angular.z), 1.0 + 1e-9) << i;
  }
  const auto result = run_->end();
  EXPECT_TRUE(result.ok) << result.reason;
  ASSERT_FALSE(robot_.listen().empty());
  EXPECT_TRUE(stopped(robot_.sent().back().twist));
}
