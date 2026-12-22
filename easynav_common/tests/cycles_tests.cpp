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

#include <atomic>
#include <stdexcept>
#include <string>
#include <thread>

#include "gtest/gtest.h"

#include "easynav_common/Cycles.hpp"
#include "easynav_common/NodeNavState.hpp"
#include "easynav_common/testing/Domain.hpp"

using easynav::current_cycle;
using easynav::CycleInProgress;
using easynav::in_cycle;
using easynav::testing::in_cycles;

class CyclesTest : public ::testing::Test
{
protected:
  easynav::testing::Domain domain_;
  crom::Component node_ {"cycles_test_node"};
  crom::Component other_node_ {"cycles_test_other_node"};
};

TEST_F(CyclesTest, OutsideAStepThereIsNoCycle)
{
  EXPECT_FALSE(in_cycle());
  try {
    (void)current_cycle();
    FAIL() << "a cycle outside a step";
  } catch (const std::logic_error & e) {
    EXPECT_EQ(std::string(e.what()), "current_cycle() is only for the step of a cycle");
  }
}

TEST_F(CyclesTest, AStepOfCromAloneIsNotACycleInProgress)
{
  // Only what a node (or a method base) declares counts: nothing is guessed.
  in_cycles(
    node_, [&](crom::Cycle &) {
      EXPECT_FALSE(in_cycle());
      EXPECT_THROW((void)current_cycle(), std::logic_error);
    });
}

TEST_F(CyclesTest, TheCycleInProgressIsTheOneGivenWhileItLives)
{
  int steps = 0;
  in_cycles(
    node_, [&](crom::Cycle & cycle) {
      {
        const CycleInProgress in_progress(cycle);
        EXPECT_TRUE(in_cycle());
        EXPECT_EQ(&current_cycle(), &cycle);
        EXPECT_EQ(current_cycle().now(), cycle.now());
        EXPECT_EQ(current_cycle().time_reset(), cycle.time_reset());
        EXPECT_EQ(current_cycle().number(), cycle.number());
        // Asked for again, the same one.
        EXPECT_EQ(&current_cycle(), &current_cycle());
        // Its spans are those of the cycle.
        EXPECT_NO_THROW({auto traced = current_cycle().span("part");});
      }
      EXPECT_FALSE(in_cycle()) << "it ends with the object";
      EXPECT_THROW((void)current_cycle(), std::logic_error);
      ++steps;
    }, 3);
  EXPECT_EQ(steps, 3);
  EXPECT_FALSE(in_cycle());
}

TEST_F(CyclesTest, EveryStepHasItsOwnCycle)
{
  crom::Time before;
  std::uint64_t number = 0;
  in_cycles(
    node_, [&](crom::Cycle & cycle) {
      const CycleInProgress in_progress(cycle);
      EXPECT_GT(current_cycle().number(), number);
      EXPECT_GE(current_cycle().now(), before);
      number = current_cycle().number();
      before = current_cycle().now();
    }, 5);
  EXPECT_EQ(number, 5u);
}

TEST_F(CyclesTest, AStepInsideAStepGivesBackTheOuterOne)
{
  in_cycles(
    node_, [&](crom::Cycle & cycle) {
      const CycleInProgress outer(cycle);
      // The same cycle again: a method base called from a node that declared it already.
      {
        const CycleInProgress same(cycle);
        EXPECT_EQ(&current_cycle(), &cycle);
        {
          const CycleInProgress deeper(cycle);
          EXPECT_EQ(&current_cycle(), &cycle);
        }
        EXPECT_EQ(&current_cycle(), &cycle);
      }
      EXPECT_TRUE(in_cycle());
      EXPECT_EQ(&current_cycle(), &cycle);
    });
  EXPECT_FALSE(in_cycle());
}

TEST_F(CyclesTest, ACycleOfAnotherComponentInsideAStep)
{
  int inner_steps = 0;
  in_cycles(
    node_, [&](crom::Cycle & cycle) {
      const CycleInProgress outer(cycle);
      // Another thread runs the other component; here, its cycle is declared by hand.
      crom::Cycle * inner_cycle = nullptr;
      std::atomic<bool> declared {false}, checked {false};
      std::thread other([&] {
        in_cycles(
          other_node_, [&](crom::Cycle & inner) {
            inner_cycle = &inner;
            declared = true;
            while (!checked) {std::this_thread::yield();}
            ++inner_steps;
          });
      });
      while (!declared) {std::this_thread::yield();}
      {
        const CycleInProgress nested(*inner_cycle);
        EXPECT_EQ(&current_cycle(), inner_cycle);
        EXPECT_NE(&current_cycle(), &cycle);
      }
      EXPECT_EQ(&current_cycle(), &cycle) << "the outer one is back";
      checked = true;
      other.join();
    });
  EXPECT_EQ(inner_steps, 1);
}

TEST_F(CyclesTest, ItEndsWhenTheStepThrows)
{
  in_cycles(
    node_, [&](crom::Cycle & cycle) {
      const CycleInProgress outer(cycle);
      try {
        const CycleInProgress inner(cycle);
        throw std::runtime_error("the step failed");
      } catch (const std::runtime_error &) {
        EXPECT_EQ(&current_cycle(), &cycle);
      }
    });
  in_cycles(
    node_, [&](crom::Cycle & cycle) {
      try {
        const CycleInProgress only(cycle);
        throw std::runtime_error("the step failed");
      } catch (const std::runtime_error &) {
        EXPECT_FALSE(in_cycle());
      }
    });
}

TEST_F(CyclesTest, EachThreadHasItsOwnCycleInProgress)
{
  // Two components step at once, as the loops of EasyNav do: neither sees the other's.
  constexpr int kSteps = 300;
  std::atomic<int> wrong {0}, steps {0};
  const auto run = [&](crom::Component & component) {
      in_cycles(
        component, [&](crom::Cycle & cycle) {
          if (in_cycle()) {++wrong;}
          const CycleInProgress in_progress(cycle);
          std::this_thread::yield();
          if (&current_cycle() != &cycle) {++wrong;}
          ++steps;
        }, kSteps);
      if (in_cycle()) {++wrong;}
    };
  std::thread other([&] {run(other_node_);});
  run(node_);
  other.join();
  EXPECT_EQ(wrong.load(), 0);
  EXPECT_EQ(steps.load(), 2 * kSteps);
  // And a thread that runs no step has none, whatever the others do.
  in_cycles(
    node_, [&](crom::Cycle & cycle) {
      const CycleInProgress in_progress(cycle);
      bool seen = true;
      std::thread outside([&] {seen = in_cycle();});
      outside.join();
      EXPECT_FALSE(seen);
    });
}

TEST(RealTimeCycleTest, ItsNameIsTheOneTheSystemRuns)
{
  EXPECT_STREQ(easynav::kRealTimeCycle, "rt");
}

// ─── The views of a node ─────────────────────────────────────────────────────────────────────

TEST(NodeNavStateTest, ANodeAloneHasAStateOfItsOwn)
{
  easynav::NodeNavState one("planner_node"), other("planner_node");
  EXPECT_EQ(one.main().owner(), "planner_node");
  EXPECT_EQ(one.rt().owner(), "planner_node");
  one.main().set("path", 1);
  EXPECT_TRUE(one.rt().has("path")) << "its two views are of one state";
  EXPECT_FALSE(other.main().has("path"));
}

TEST(NodeNavStateTest, TheSystemGivesEveryNodeTheSameState)
{
  easynav::NavState state;
  easynav::NodeNavState planner("planner_node"), controller("controller_node");
  planner.main().set("before", 1);
  planner.use(state);
  controller.use(state);
  EXPECT_FALSE(planner.main().has("before")) << "what it had alone is not in the shared one";
  planner.begin().set("path", 7);
  EXPECT_EQ(controller.begin_rt().get<int>("path"), 7);
  EXPECT_EQ(state.get<int>("path"), 7);
  // Each writes as its node: the key of one is not for the other.
  EXPECT_THROW(controller.rt().set("path", 8), std::runtime_error);
  EXPECT_NO_THROW(planner.rt().set("path", 9)) << "both views of a node are one writer";
}

TEST(NodeNavStateTest, BeginStartsACycleOfItsViewOnly)
{
  easynav::NavState state;
  easynav::NavState writer = state.view("localizer_node");
  easynav::NodeNavState node("controller_node");
  node.use(state);
  writer.set("robot_pose", 1);
  EXPECT_EQ(node.begin().get<int>("robot_pose"), 1);
  EXPECT_EQ(node.begin_rt().get<int>("robot_pose"), 1);
  writer.set("robot_pose", 2);
  // main() and rt() are the views as they are: what they read holds still.
  EXPECT_EQ(node.main().get<int>("robot_pose"), 1);
  EXPECT_EQ(node.rt().get<int>("robot_pose"), 1);
  // A new real-time cycle does not move the other view, nor the other way round.
  EXPECT_EQ(node.begin_rt().get<int>("robot_pose"), 2);
  EXPECT_EQ(node.main().get<int>("robot_pose"), 1);
  writer.set("robot_pose", 3);
  EXPECT_EQ(node.begin().get<int>("robot_pose"), 3);
  EXPECT_EQ(node.rt().get<int>("robot_pose"), 2);
  EXPECT_EQ(&node.begin(), &node.main());
  EXPECT_EQ(&node.begin_rt(), &node.rt());
}
