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
/// \brief FaultyPlanner: each fault does what it says, alone and in PlannerNode.

#include <chrono>
#include <cmath>
#include <cstdint>
#include <exception>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "gtest/gtest.h"

#include "crom/diagnostic_msgs/msg/diagnostic_status.hpp"
#include "crom/geometry_msgs/msg/pose_stamped.hpp"
#include "crom/nav_msgs/msg/goals.hpp"
#include "crom/nav_msgs/msg/odometry.hpp"
#include "crom/nav_msgs/msg/path.hpp"

#include "easynav_common/Cycles.hpp"
#include "easynav_common/testing/Domain.hpp"
#include "easynav_common/testing/LogCapture.hpp"
#include "easynav_common/Time.hpp"
#include "easynav_common/types/NavState.hpp"
#include "easynav_planner/fault_injection/FaultyPlanner.hpp"
#include "easynav_planner/PlannerNode.hpp"
#include "easynav_common/testing/Initialize.hpp"

using namespace std::chrono_literals;
using crom::diagnostic_msgs::msg::DiagnosticStatus;
using easynav::NavState;
using easynav::PlannerNode;
using easynav::testing::in_cycles;
using easynav::testing::Parameters;
using Path = crom::nav_msgs::msg::Path;

namespace
{

const char kPath[] = "path";
const char kDiagnostic[] = "diagnostics.path";
const char kRate[] = "diagnostics.plan.rate";
// The members of the group "diagnostics", declared when the node configures.
const std::vector<std::string> kDeclared {  // NOLINT(runtime/string)
  kDiagnostic, "diagnostics.plan.rt_rate", kRate};
const char kFaulty[] = "easynav_planner/FaultyPlanner";
const char kThrown[] = "Exception in update() of planner [plan]: injected fault";

// Robot at (0, `y`), goal at (`x`, `y`), written as the nodes that own them would.
void navigate_to(NavState & world, double x, double y = 0.0)
{
  crom::nav_msgs::msg::Odometry pose;
  pose.pose.pose.position.y = y;
  world.set("robot_pose", pose);
  crom::nav_msgs::msg::Goals goals;
  crom::geometry_msgs::msg::PoseStamped goal;
  goal.pose.position.x = x;
  goal.pose.position.y = y;
  goal.pose.orientation.w = 1.0;
  goals.goals.push_back(goal);
  world.set("goals", goals);
}

// Where a path ends; NaN for an empty one.
double end_of(const Path & path)
{
  return path.poses.empty() ? std::nan("") : path.poses.back().pose.position.x;
}

}  // namespace

// ─── The plugin alone ────────────────────────────────────────────────────────────────────────

class FaultyPlannerTest : public ::testing::Test
{
protected:
  easynav::FaultyPlanner & make(
    const std::string & fault, int fault_after = 0, std::optional<double> hang_time = 0.05)
  {
    planner_.reset();
    Parameters parameters;
    parameters.set("plan.fault", fault).set("plan.fault_after", fault_after);
    if (hang_time) {parameters.set("plan.hang_time", *hang_time);}
    component_ = std::make_unique<crom::Component>("planner_node", "/", parameters.arguments());
    planner_ = std::make_unique<easynav::FaultyPlanner>();
    easynav::testing::initialize(*planner_, *component_, "plan");
    return *planner_;
  }

  void navigate_to(double x) {::navigate_to(world_, x);}

  // One update in a cycle of its own; throws what the plugin throws. Returns how long it took.
  std::chrono::steady_clock::duration update()
  {
    std::exception_ptr thrown;
    std::chrono::steady_clock::duration taken {};
    in_cycles(
      *component_, [&](crom::Cycle & cycle) {
        const easynav::CycleInProgress in_progress(cycle);
        now_ = cycle.now();
        planner_state_.begin_cycle();
        const auto start = std::chrono::steady_clock::now();
        try {
          planner_->update(planner_state_);
        } catch (...) {
          thrown = std::current_exception();
        }
        taken = std::chrono::steady_clock::now() - start;
      });
    if (thrown) {std::rethrow_exception(thrown);}
    return taken;
  }

  bool has_path()
  {
    reader_.begin_cycle();
    return reader_.has(kPath);
  }

  // What a controller that starts a cycle now reads.
  const Path & path()
  {
    reader_.begin_cycle();
    return reader_.get<Path>(kPath);
  }

  crom::Time stamp() {return easynav::to_time(path().header.stamp);}

  easynav::testing::Domain domain_;
  NavState state_;
  NavState world_ {state_.view("system_node")};
  NavState planner_state_ {state_.view("planner_node")};
  NavState reader_ {state_.view("controller_node")};
  std::unique_ptr<crom::Component> component_;
  std::unique_ptr<easynav::FaultyPlanner> planner_;
  crom::Time now_;  // of the last update
};

// Official.
TEST_F(FaultyPlannerTest, UnknownFaultsFailToInitialize)
{
  EXPECT_THROW(make("explode"), std::invalid_argument);
  // Names are exact.
  for (const char * fault : {"", "Throw", "nan ", "empty", "frozen", "none,throw"}) {
    EXPECT_THROW(make(fault), std::invalid_argument) << fault;
  }
  try {
    make("explode");
    FAIL() << "it did not throw";
  } catch (const std::invalid_argument & e) {
    EXPECT_STREQ(e.what(), "[plan] unknown fault: explode");
  }
}

TEST_F(FaultyPlannerTest, EveryKnownFaultInitializes)
{
  for (const char * fault : {"none", "throw", "hang", "empty_path", "freeze", "nan"}) {
    EXPECT_NO_THROW(make(fault)) << fault;
  }
}

TEST_F(FaultyPlannerTest, WithoutParametersItIsAPlannerWithoutFault)
{
  component_ = std::make_unique<crom::Component>("planner_node", "/", Parameters().arguments());
  planner_ = std::make_unique<easynav::FaultyPlanner>();
  easynav::testing::initialize(*planner_, *component_, "plan");
  EXPECT_EQ(component_->param("plan.fault", std::string("?")).get(), "none");
  EXPECT_EQ(component_->param("plan.fault_after", std::int64_t{-7}).get(), 0);
  EXPECT_DOUBLE_EQ(component_->param("plan.hang_time", -7.0).get(), 1.0);
  navigate_to(2.0);
  for (int i = 0; i < 5; ++i) {
    EXPECT_NO_THROW(update());
    EXPECT_EQ(path().poses.size(), 11u);
  }
}

// Official.
TEST_F(FaultyPlannerTest, WithoutFaultItPlansAStraightLineToTheGoal)
{
  make("none");
  navigate_to(2.0);
  update();
  ASSERT_GT(path().poses.size(), 2u);
  EXPECT_DOUBLE_EQ(path().poses.front().pose.position.x, 0.0);
  EXPECT_DOUBLE_EQ(path().poses.back().pose.position.x, 2.0);
  EXPECT_EQ(path().header.frame_id, "map");
}

TEST_F(FaultyPlannerTest, ThePathIsElevenPosesFromThePoseToTheGoalStampedWithTheCycle)
{
  make("none");
  ::navigate_to(world_, -4.0, 3.0);
  update();
  const Path & planned = path();
  EXPECT_EQ(easynav::to_time(planned.header.stamp), now_) << "the time of the cycle";
  ASSERT_EQ(planned.poses.size(), 11u);
  for (std::size_t i = 0; i < planned.poses.size(); ++i) {
    const auto & pose = planned.poses[i];
    EXPECT_NEAR(pose.pose.position.x, -0.4 * static_cast<double>(i), 1e-12) << i;
    EXPECT_DOUBLE_EQ(pose.pose.position.y, 3.0) << i;
    EXPECT_DOUBLE_EQ(pose.pose.position.z, 0.0) << i;
    EXPECT_DOUBLE_EQ(pose.pose.orientation.w, 1.0) << "the orientation of the goal";
    EXPECT_EQ(pose.header.frame_id, "map");
    EXPECT_EQ(easynav::to_time(pose.header.stamp), now_);
  }
}

// Official.
TEST_F(FaultyPlannerTest, WithoutGoalThePathIsEmpty)
{
  make("none");
  update();
  EXPECT_TRUE(path().poses.empty());
}

TEST_F(FaultyPlannerTest, WithoutPoseOrWithNoGoalsLeftThePathIsEmptyAndStamped)
{
  make("none");
  // Goals, and no pose.
  crom::nav_msgs::msg::Goals goals;
  goals.goals.emplace_back();
  world_.set("goals", goals);
  update();
  EXPECT_TRUE(path().poses.empty());
  EXPECT_EQ(path().header.frame_id, "map");
  EXPECT_EQ(stamp(), now_);
  // A pose, and a list of goals with none.
  world_.set("robot_pose", crom::nav_msgs::msg::Odometry());
  world_.set("goals", crom::nav_msgs::msg::Goals());
  update();
  EXPECT_TRUE(path().poses.empty());
  EXPECT_EQ(stamp(), now_);
  // Both.
  navigate_to(1.0);
  update();
  EXPECT_EQ(path().poses.size(), 11u);
}

TEST_F(FaultyPlannerTest, OnlyTheFirstGoalIsPlanned)
{
  make("none");
  navigate_to(2.0);
  crom::nav_msgs::msg::Goals goals;
  goals.goals.resize(3);
  goals.goals[0].pose.position.x = 1.0;
  goals.goals[1].pose.position.x = 5.0;
  goals.goals[2].pose.position.x = 9.0;
  world_.set("goals", goals);
  update();
  EXPECT_DOUBLE_EQ(end_of(path()), 1.0);
}

TEST_F(FaultyPlannerTest, WithoutFaultFaultAfterChangesNothing)
{
  for (const int fault_after : {-1, 0, 1, 3}) {
    make("none", fault_after);
    for (int i = 1; i <= 6; ++i) {
      navigate_to(static_cast<double>(i));
      EXPECT_NO_THROW(update());
      EXPECT_DOUBLE_EQ(end_of(path()), static_cast<double>(i)) << fault_after;
      EXPECT_EQ(stamp(), now_);
    }
  }
}

// Official.
TEST_F(FaultyPlannerTest, TheFaultStartsAfterFaultAfterUpdates)
{
  make("throw", 2);
  navigate_to(2.0);
  EXPECT_NO_THROW(update());
  EXPECT_NO_THROW(update());
  EXPECT_THROW(update(), std::runtime_error);
}

TEST_F(FaultyPlannerTest, ThrowThrowsFromTheFirstUpdateOfTheFaultOnAndWritesNothing)
{
  for (const int fault_after : {-5, 0, 1, 4}) {
    make("throw", fault_after);
    for (int i = 1; i <= fault_after; ++i) {
      navigate_to(static_cast<double>(i));
      EXPECT_NO_THROW(update()) << fault_after << ", update " << i;
      EXPECT_DOUBLE_EQ(end_of(path()), static_cast<double>(i));
    }
    const std::optional<crom::Time> last = has_path() ? std::optional(stamp()) : std::nullopt;
    navigate_to(50.0);
    for (int i = 0; i < 4; ++i) {
      try {
        update();
        ADD_FAILURE() << "no throw: " << fault_after << ", update " << i;
      } catch (const std::runtime_error & e) {
        EXPECT_STREQ(e.what(), "injected fault");
      }
    }
    // The path is the one before the fault, with its stamp; none if there was none.
    if (fault_after > 0) {
      EXPECT_DOUBLE_EQ(end_of(path()), static_cast<double>(fault_after));
      EXPECT_EQ(stamp(), *last);
    }
  }
}

TEST_F(FaultyPlannerTest, ThrowFromTheStartLeavesNoPath)
{
  make("throw");
  navigate_to(2.0);
  EXPECT_THROW(update(), std::runtime_error);
  EXPECT_THROW(update(), std::runtime_error);
  EXPECT_FALSE(has_path());
}

// Official.
TEST_F(FaultyPlannerTest, HangBlocksAndThenPlans)
{
  make("hang");
  navigate_to(2.0);
  EXPECT_GE(update(), 50ms);
  EXPECT_FALSE(path().poses.empty());
}

TEST_F(FaultyPlannerTest, HangBlocksEveryUpdateOfTheFaultAndNoneBefore)
{
  make("hang", 2, 0.08);
  for (int i = 1; i <= 5; ++i) {
    navigate_to(static_cast<double>(i));
    const auto taken = update();
    if (i <= 2) {
      EXPECT_LT(taken, 40ms) << i;
    } else {
      EXPECT_GE(taken, 80ms) << i;
      EXPECT_LT(taken, 1s) << i;
    }
    // It plans all the same, late: the stamp is that of its cycle.
    EXPECT_DOUBLE_EQ(end_of(path()), static_cast<double>(i));
    EXPECT_EQ(stamp(), now_);
  }
}

TEST_F(FaultyPlannerTest, AHangTimeOfZeroOrLessDoesNotBlock)
{
  for (const double hang_time : {0.0, -1.0}) {
    make("hang", 0, hang_time);
    navigate_to(2.0);
    EXPECT_LT(update(), 40ms) << hang_time;
    EXPECT_DOUBLE_EQ(end_of(path()), 2.0);
  }
}

TEST_F(FaultyPlannerTest, ByDefaultHangBlocksOneSecond)
{
  make("hang", 0, std::nullopt);
  navigate_to(2.0);
  const auto taken = update();
  EXPECT_GE(taken, 1s);
  EXPECT_LT(taken, 2s);
  EXPECT_DOUBLE_EQ(end_of(path()), 2.0);
}

// Official.
TEST_F(FaultyPlannerTest, EmptyPathHasNoPoses)
{
  make("empty_path");
  navigate_to(2.0);
  update();
  EXPECT_TRUE(path().poses.empty());
}

TEST_F(FaultyPlannerTest, EmptyPathKeepsAFreshHeaderAndStartsWhenItIsSaid)
{
  for (const int fault_after : {-1, 0, 1, 3}) {
    make("empty_path", fault_after);
    navigate_to(2.0);
    for (int i = 1; i <= 7; ++i) {
      update();
      EXPECT_EQ(path().poses.size(), i <= fault_after ? 11u : 0u) << fault_after << ", " << i;
      EXPECT_EQ(path().header.frame_id, "map");
      EXPECT_EQ(stamp(), now_) << "a new path each time, with nothing to follow";
    }
  }
}

// Official.
TEST_F(FaultyPlannerTest, FreezeKeepsTheOldPathWhenTheGoalChanges)
{
  make("freeze", 1);
  navigate_to(2.0);
  update();
  const crom::Time stamped = stamp();
  navigate_to(5.0);
  update();
  EXPECT_GT(now_, stamped) << "another cycle, later";
  EXPECT_DOUBLE_EQ(path().poses.back().pose.position.x, 2.0);
  EXPECT_EQ(stamp(), stamped);
}

TEST_F(FaultyPlannerTest, FreezeKeepsThePathOfTheLastUpdateBeforeTheFault)
{
  for (const int fault_after : {1, 2, 5}) {
    make("freeze", fault_after);
    crom::Time last;
    for (int i = 1; i <= fault_after; ++i) {
      navigate_to(static_cast<double>(i));
      update();
      EXPECT_DOUBLE_EQ(end_of(path()), static_cast<double>(i));
      last = stamp();
      EXPECT_EQ(last, now_);
    }
    for (int i = 0; i < 5; ++i) {
      navigate_to(100.0 + i);
      EXPECT_NO_THROW(update());
      const Path & frozen = path();
      ASSERT_EQ(frozen.poses.size(), 11u) << fault_after;
      EXPECT_DOUBLE_EQ(end_of(frozen), static_cast<double>(fault_after));
      EXPECT_EQ(easynav::to_time(frozen.header.stamp), last) << "its old stamp";
      EXPECT_EQ(easynav::to_time(frozen.poses.front().header.stamp), last);
      EXPECT_LT(last, now_);
    }
  }
}

TEST_F(FaultyPlannerTest, FrozenFromTheStartThePathIsTheOneItNeverPlanned)
{
  for (const int fault_after : {0, -2}) {
    make("freeze", fault_after);
    navigate_to(2.0);
    for (int i = 0; i < 3; ++i) {
      update();
      EXPECT_TRUE(path().poses.empty()) << fault_after;
      EXPECT_EQ(path().header.frame_id, "") << "not even a header";
      EXPECT_EQ(path().header.stamp.sec, 0);
      EXPECT_EQ(path().header.stamp.nanosec, 0u);
    }
  }
}

TEST_F(FaultyPlannerTest, AFrozenEmptyPathStaysEmptyWhenAGoalArrives)
{
  make("freeze", 2);
  update();
  update();
  const crom::Time stamped = stamp();
  EXPECT_TRUE(path().poses.empty());
  navigate_to(2.0);
  update();
  EXPECT_TRUE(path().poses.empty());
  EXPECT_EQ(path().header.frame_id, "map");
  EXPECT_EQ(stamp(), stamped);
}

// Official.
TEST_F(FaultyPlannerTest, NanWritesNanPoses)
{
  make("nan");
  navigate_to(2.0);
  update();
  ASSERT_FALSE(path().poses.empty());
  for (const auto & pose : path().poses) {
    EXPECT_TRUE(std::isnan(pose.pose.position.x));
  }
}

TEST_F(FaultyPlannerTest, NanSpoilsXAndYOfEveryPoseAndNothingElse)
{
  for (const int fault_after : {-1, 0, 2}) {
    make("nan", fault_after);
    navigate_to(2.0);
    for (int i = 1; i <= 5; ++i) {
      update();
      const Path & planned = path();
      ASSERT_EQ(planned.poses.size(), 11u);
      EXPECT_EQ(planned.header.frame_id, "map");
      EXPECT_EQ(easynav::to_time(planned.header.stamp), now_);
      for (const auto & pose : planned.poses) {
        EXPECT_EQ(std::isnan(pose.pose.position.x), i > fault_after) << fault_after << ", " << i;
        EXPECT_EQ(std::isnan(pose.pose.position.y), i > fault_after) << fault_after << ", " << i;
        EXPECT_DOUBLE_EQ(pose.pose.position.z, 0.0);
        EXPECT_DOUBLE_EQ(pose.pose.orientation.w, 1.0);
        EXPECT_DOUBLE_EQ(pose.pose.orientation.z, 0.0);
      }
    }
  }
}

TEST_F(FaultyPlannerTest, NanWithoutGoalIsAnEmptyPath)
{
  make("nan");
  update();
  EXPECT_TRUE(path().poses.empty());
  EXPECT_EQ(stamp(), now_);
}

TEST_F(FaultyPlannerTest, InitializingAgainStartsTheCountAgain)
{
  auto & planner = make("throw", 2);
  navigate_to(2.0);
  EXPECT_NO_THROW(update());
  EXPECT_NO_THROW(update());
  EXPECT_THROW(update(), std::runtime_error);
  easynav::testing::initialize(planner, *component_, "plan");
  EXPECT_NO_THROW(update());
  EXPECT_NO_THROW(update());
  EXPECT_THROW(update(), std::runtime_error);
}

TEST_F(FaultyPlannerTest, AFaultOnceStartedNeverEnds)
{
  make("empty_path", 1);
  navigate_to(2.0);
  update();
  EXPECT_EQ(path().poses.size(), 11u);
  for (int i = 0; i < 200; ++i) {
    update();
  }
  EXPECT_TRUE(path().poses.empty());
}

// ─── In its node ─────────────────────────────────────────────────────────────────────────────

class FaultyPlannerNodeTest : public ::testing::Test
{
protected:
  static Parameters with_fault(const std::string & fault, int fault_after = 0)
  {
    return Parameters().set("planner_types", std::vector<std::string>{"plan"})
           .set("plan.plugin", kFaulty).set("plan.fault", fault)
           .set("plan.fault_after", fault_after).set("plan.hang_time", 0.05);
  }

  // Another system: no node, nothing in the navigation state.
  void fresh()
  {
    node_.reset();
    state_ = NavState();
    world_ = state_.view("system_node");
    controller_ = state_.view("controller_node");
  }

  void make(const Parameters & parameters)
  {
    node_.reset();
    node_ = std::make_unique<PlannerNode>(parameters.arguments());
    node_->use_nav_state(state_);
    ASSERT_TRUE(easynav::make_transition(*node_, crom::Transition::Configure));
    ASSERT_TRUE(easynav::make_transition(*node_, crom::Transition::Activate));
  }

  void make(const std::string & fault, int fault_after = 0) {make(with_fault(fault, fault_after));}

  void navigate_to(double x) {::navigate_to(world_, x);}

  // Cycles of the node: the planner, and the check of what "path" has.
  crom::RunReport run(std::uint64_t times = 1)
  {
    return in_cycles(
      *node_, [&](crom::Cycle & cycle) {
        now_ = cycle.now();
        node_->cycle(cycle);
      }, times);
  }

  bool has_path()
  {
    controller_.begin_cycle();
    return controller_.has(kPath);
  }

  const Path & path()
  {
    controller_.begin_cycle();
    return controller_.get<Path>(kPath);
  }

  crom::Time stamp() {return easynav::to_time(path().header.stamp);}

  std::optional<DiagnosticStatus> diagnostic()
  {
    controller_.begin_cycle();
    if (!controller_.has(kDiagnostic)) {return std::nullopt;}
    return controller_.get<DiagnosticStatus>(kDiagnostic);
  }

  easynav::testing::Domain domain_;
  NavState state_;
  NavState world_ {state_.view("system_node")};
  NavState controller_ {state_.view("controller_node")};
  std::unique_ptr<PlannerNode> node_;
  crom::Time now_;  // of the last cycle
};

// The first test whose plugin throws in a node: the error is said at most once a second.
TEST_F(FaultyPlannerNodeTest, AThrowIsContainedByTheBaseAndSaid)
{
  make("throw", 2);
  navigate_to(2.0);
  run(2);
  ASSERT_DOUBLE_EQ(end_of(path()), 2.0);
  const crom::Time last = stamp();
  EXPECT_EQ(last, now_);

  navigate_to(7.0);
  {
    easynav::testing::LogCapture log;
    EXPECT_NO_THROW(run(4));
    EXPECT_EQ(log.count({kThrown}, "ERROR"), 1u);
  }
  EXPECT_EQ(node_->state(), crom::State::Active) << "a faulty plugin does not bring the node down";
  EXPECT_DOUBLE_EQ(end_of(path()), 2.0) << "nothing new: its stamp says how old it is";
  EXPECT_EQ(stamp(), last);
  EXPECT_LT(last, now_);
  EXPECT_FALSE(diagnostic()) << "the path it left was finite";
}

TEST_F(FaultyPlannerNodeTest, ItIsAPluginOfThePackage)
{
  make("none");
  navigate_to(3.0);
  run();
  const Path & planned = path();
  ASSERT_EQ(planned.poses.size(), 11u);
  EXPECT_DOUBLE_EQ(planned.poses.front().pose.position.x, 0.0);
  EXPECT_DOUBLE_EQ(end_of(planned), 3.0);
  EXPECT_EQ(planned.header.frame_id, "map");
  EXPECT_EQ(easynav::to_time(planned.header.stamp), now_);
  EXPECT_FALSE(diagnostic());
}

TEST_F(FaultyPlannerNodeTest, AnUnknownFaultRefusesTheConfiguration)
{
  for (const char * fault : {"explode", "", "NaN"}) {
    PlannerNode node(with_fault(fault).arguments());
    EXPECT_FALSE(easynav::make_transition(node, crom::Transition::Configure)) << fault;
    EXPECT_EQ(node.state(), crom::State::Unconfigured) << fault;
  }
}

TEST_F(FaultyPlannerNodeTest, WithoutFaultItFollowsTheGoal)
{
  make("none", 3);
  run();
  EXPECT_TRUE(path().poses.empty()) << "no goal yet";
  for (int i = 1; i <= 8; ++i) {
    navigate_to(static_cast<double>(i));
    run();
    EXPECT_DOUBLE_EQ(end_of(path()), static_cast<double>(i));
    EXPECT_EQ(stamp(), now_);
  }
  EXPECT_FALSE(diagnostic());
  EXPECT_EQ(state_.get_group_keys("diagnostics"), kDeclared);
}

TEST_F(FaultyPlannerNodeTest, ThrowFromTheStartLeavesNoPathAndTheNodeGoesOn)
{
  for (const int fault_after : {0, -3}) {
    NavState state;
    PlannerNode node(with_fault("throw", fault_after).arguments());
    node.use_nav_state(state);
    ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure));
    ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Activate));
    const auto report = in_cycles(node, [&](crom::Cycle & cycle) {node.cycle(cycle);}, 5);
    EXPECT_EQ(report.steps, 5u);
    EXPECT_FALSE(state.has(kPath)) << fault_after;
    EXPECT_FALSE(state.has(kDiagnostic));
    EXPECT_EQ(node.state(), crom::State::Active);
  }
}

TEST_F(FaultyPlannerNodeTest, ThrowStartsAtTheUpdateAfterFaultAfter)
{
  for (const int fault_after : {1, 2, 5}) {
    fresh();
    make("throw", fault_after);
    crom::Time last;
    for (int i = 1; i <= fault_after + 4; ++i) {
      navigate_to(static_cast<double>(i));
      EXPECT_NO_THROW(run());
      if (i <= fault_after) {
        EXPECT_DOUBLE_EQ(end_of(path()), static_cast<double>(i)) << fault_after;
        last = stamp();
      } else {
        EXPECT_DOUBLE_EQ(end_of(path()), static_cast<double>(fault_after)) << i;
        EXPECT_EQ(stamp(), last) << i;
      }
    }
    EXPECT_EQ(node_->state(), crom::State::Active);
  }
}

TEST_F(FaultyPlannerNodeTest, AHangHoldsTheCycleAndThenThePathIsThere)
{
  make("hang", 2);
  navigate_to(2.0);
  const auto before = run(2);
  EXPECT_LT(before.max_step, 40ms) << "no fault yet";
  navigate_to(4.0);
  const auto during = run(3);
  EXPECT_EQ(during.steps, 3u) << "every cycle ends";
  EXPECT_GE(during.max_step, 50ms);
  EXPECT_LT(during.max_step, 1s);
  EXPECT_DOUBLE_EQ(end_of(path()), 4.0) << "it plans, late";
  EXPECT_EQ(stamp(), now_);
  EXPECT_FALSE(diagnostic());
  EXPECT_EQ(node_->state(), crom::State::Active);
}

TEST_F(FaultyPlannerNodeTest, WhoReadsDuringAHangReadsThePathBefore)
{
  make("hang", 1);
  navigate_to(2.0);
  run();
  const Path & seen = path();
  navigate_to(6.0);
  run(2);
  EXPECT_DOUBLE_EQ(end_of(seen), 2.0) << "what a step read does not move";
  EXPECT_DOUBLE_EQ(end_of(path()), 6.0);
}

TEST_F(FaultyPlannerNodeTest, AnEmptyPathIsLeftAndIsNotReported)
{
  for (const int fault_after : {0, 3}) {
    fresh();
    make("empty_path", fault_after);
    navigate_to(2.0);
    for (int i = 1; i <= fault_after + 3; ++i) {
      run();
      EXPECT_EQ(path().poses.size(), i <= fault_after ? 11u : 0u) << fault_after << ", " << i;
      EXPECT_EQ(stamp(), now_) << "new, with nothing to follow";
      EXPECT_EQ(path().header.frame_id, "map");
    }
    EXPECT_FALSE(diagnostic()) << "an empty path is NoPathEvaluator's business";
    EXPECT_EQ(state_.get_group_keys("diagnostics"), kDeclared);
  }
}

TEST_F(FaultyPlannerNodeTest, AFrozenPlannerKeepsLeavingItsOldPath)
{
  make("freeze", 2);
  navigate_to(2.0);
  run(2);
  const crom::Time last = stamp();
  EXPECT_EQ(last, now_);
  for (int i = 0; i < 4; ++i) {
    navigate_to(10.0 + i);
    EXPECT_NO_THROW(run());
    EXPECT_DOUBLE_EQ(end_of(path()), 2.0) << "the old goal";
    EXPECT_EQ(stamp(), last) << "only its stamp says it is old";
    EXPECT_LT(last, now_);
  }
  EXPECT_FALSE(diagnostic()) << "an old path is finite";
  EXPECT_EQ(node_->state(), crom::State::Active);
}

TEST_F(FaultyPlannerNodeTest, FrozenFromTheStartItLeavesAnEmptyPathWithoutStamp)
{
  make("freeze");
  navigate_to(2.0);
  run(3);
  ASSERT_TRUE(has_path());
  EXPECT_TRUE(path().poses.empty());
  EXPECT_EQ(path().header.frame_id, "");
  EXPECT_EQ(easynav::to_time(path().header.stamp), crom::Time());
  EXPECT_FALSE(diagnostic());
}

TEST_F(FaultyPlannerNodeTest, ANanPathIsReplacedByAnEmptyOneAndReported)
{
  make("nan", 2);
  navigate_to(2.0);
  run(2);
  EXPECT_EQ(path().poses.size(), 11u);
  EXPECT_FALSE(diagnostic()) << "finite so far";

  {
    easynav::testing::LogCapture log;
    run();
    EXPECT_EQ(log.count({"The planner produced a non-finite path: discarded"}, "ERROR"), 1u);
    EXPECT_TRUE(path().poses.empty()) << "nothing to follow: controllers stop";
    EXPECT_EQ(path().header.frame_id, "map");
    EXPECT_EQ(stamp(), now_) << "the header of the path it was";
    ASSERT_TRUE(diagnostic());
    EXPECT_EQ(diagnostic()->name, "path");
    EXPECT_EQ(diagnostic()->hardware_id, "planner");
    EXPECT_EQ(diagnostic()->level, DiagnosticStatus::ERROR);
    EXPECT_EQ(diagnostic()->message, "The planner produced a non-finite path: discarded");

    // It goes on: every path is discarded, and it is said once.
    run(5);
    EXPECT_TRUE(path().poses.empty());
    EXPECT_EQ(stamp(), now_);
    EXPECT_EQ(diagnostic()->level, DiagnosticStatus::ERROR);
    EXPECT_EQ(log.count({"non-finite path"}, "ERROR"), 1u);
  }
  EXPECT_EQ(
    state_.get_group_keys("diagnostics"), kDeclared);
  EXPECT_EQ(node_->state(), crom::State::Active);
}

TEST_F(FaultyPlannerNodeTest, NanFromTheStartNeverLeavesAPathToFollow)
{
  for (const int fault_after : {0, -1}) {
    fresh();
    make("nan", fault_after);
    navigate_to(2.0);
    for (int i = 0; i < 4; ++i) {
      run();
      EXPECT_TRUE(path().poses.empty()) << fault_after;
      EXPECT_EQ(diagnostic()->level, DiagnosticStatus::ERROR);
    }
  }
}

TEST_F(FaultyPlannerNodeTest, NanWithoutGoalHasNothingToSpoilUntilAGoalArrives)
{
  make("nan");
  run(3);
  EXPECT_TRUE(path().poses.empty());
  EXPECT_FALSE(diagnostic()) << "an empty path is finite";
  navigate_to(2.0);
  run();
  EXPECT_TRUE(path().poses.empty());
  ASSERT_TRUE(diagnostic());
  EXPECT_EQ(diagnostic()->level, DiagnosticStatus::ERROR);
  // The goal goes: an empty path again, which is finite.
  world_.set("goals", crom::nav_msgs::msg::Goals());
  run();
  EXPECT_EQ(diagnostic()->level, DiagnosticStatus::OK);
  EXPECT_EQ(diagnostic()->message, "Path finite");
}

TEST_F(FaultyPlannerNodeTest, ConfiguredAgainTheFaultStartsAgainAfterItsUpdates)
{
  make("nan", 2);
  navigate_to(2.0);
  for (int round = 0; round < 3; ++round) {
    run(2);
    EXPECT_EQ(path().poses.size(), 11u) << round;
    run(2);
    EXPECT_TRUE(path().poses.empty()) << round;
    EXPECT_EQ(diagnostic()->level, DiagnosticStatus::ERROR) << round;
    ASSERT_TRUE(easynav::make_transition(*node_, crom::Transition::Deactivate));
    ASSERT_TRUE(easynav::make_transition(*node_, crom::Transition::Cleanup));
    ASSERT_TRUE(easynav::make_transition(*node_, crom::Transition::Configure));
    ASSERT_TRUE(easynav::make_transition(*node_, crom::Transition::Activate));
  }
}

TEST_F(FaultyPlannerNodeTest, TheNodeEndsWellWithAnyFault)
{
  for (const char * fault : {"none", "throw", "hang", "empty_path", "freeze", "nan"}) {
    fresh();
    make(fault, 1);
    navigate_to(2.0);
    EXPECT_NO_THROW(run(3)) << fault;
    EXPECT_EQ(node_->state(), crom::State::Active) << fault;
    EXPECT_TRUE(easynav::make_transition(*node_, crom::Transition::Deactivate)) << fault;
    EXPECT_TRUE(easynav::make_transition(*node_, crom::Transition::Cleanup)) << fault;
    EXPECT_TRUE(has_path()) << "the path stays in the navigation state: " << fault;
    easynav::make_transition(*node_, crom::Transition::Shutdown);
    EXPECT_EQ(node_->state(), crom::State::Finalized) << fault;
  }
}
