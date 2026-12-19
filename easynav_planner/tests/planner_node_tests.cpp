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

#include <memory>
#include <string>
#include <vector>

#include "gtest/gtest.h"

#include "crom/nav_msgs/msg/path.hpp"

#include "easynav_common/testing/Domain.hpp"
#include "easynav_planner/PlannerNode.hpp"

using easynav::PlannerNode;
using easynav::testing::in_cycles;
using easynav::testing::Parameters;
using State = crom::State;

class PlannerNodeTest : public ::testing::Test
{
protected:
  // The parameters of a node with one planner, the dummy one unless another class is said.
  static Parameters with_planner(const std::string & plugin = "easynav_planner/DummyPlanner")
  {
    return Parameters().set("planner_types", std::vector<std::string>{"my_planner"})
           .set("my_planner.plugin", plugin);
  }

  easynav::testing::Domain domain_;
};

TEST_F(PlannerNodeTest, ItIsTheComponentPlannerNode)
{
  PlannerNode node(Parameters().arguments());
  EXPECT_EQ(node.name(), "planner_node");
  EXPECT_EQ(node.state(), State::Unconfigured);
  EXPECT_EQ(node.state(), crom::State::Unconfigured);
}

TEST_F(PlannerNodeTest, WithoutPlannersItConfiguresAndDoesNothing)
{
  PlannerNode node(Parameters().arguments());
  EXPECT_TRUE(easynav::make_transition(node, crom::Transition::Configure));
  EXPECT_EQ(node.state(), State::Inactive);
  EXPECT_TRUE(easynav::make_transition(node, crom::Transition::Activate));
  crom::Component controller("controller_node", "/", Parameters().arguments());
  auto plan = controller.connect_in<crom::nav_msgs::msg::Path>("/plan");
  in_cycles(node, [&](crom::Cycle & cycle) {node.cycle(cycle);}, 3);
  EXPECT_EQ(plan.get(), nullptr);
}

TEST_F(PlannerNodeTest, MoreThanOnePlannerIsRefused)
{
  PlannerNode node(
    Parameters().set("planner_types", std::vector<std::string>{"p1", "p2"})
    .set("p1.plugin", "easynav_planner/DummyPlanner")
    .set("p2.plugin", "easynav_planner/DummyPlanner").arguments());
  EXPECT_FALSE(easynav::make_transition(node, crom::Transition::Configure));
  EXPECT_EQ(node.state(), State::Unconfigured);
}

TEST_F(PlannerNodeTest, ThePluginIsLoadedWhenItIsConfigured)
{
  PlannerNode node(with_planner().arguments());
  EXPECT_TRUE(easynav::make_transition(node, crom::Transition::Configure));
  EXPECT_EQ(node.state(), State::Inactive);
}

TEST_F(PlannerNodeTest, APluginThatDoesNotExistRefusesTheConfiguration)
{
  for (const char * plugin : {"easynav_planner/NoSuchPlanner", "", "not even a class"}) {
    PlannerNode node(with_planner(plugin).arguments());
    EXPECT_FALSE(easynav::make_transition(node, crom::Transition::Configure)) << plugin;
    EXPECT_EQ(node.state(), State::Unconfigured) << plugin;
    // And nothing is left half loaded: it does nothing, and can be tried again.
    in_cycles(node, [&](crom::Cycle & cycle) {node.cycle(cycle);});
    EXPECT_FALSE(easynav::make_transition(node, crom::Transition::Configure)) << plugin;
  }
}

TEST_F(PlannerNodeTest, EveryPathOfItsLifeCanBeRepeated)
{
  PlannerNode node(with_planner().arguments());
  for (int i = 0; i < 3; ++i) {
    ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure)) << "round " << i;
    ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Activate)) << "round " << i;
    ASSERT_EQ(node.state(), State::Active) << "round " << i;
    in_cycles(node, [&](crom::Cycle & cycle) {node.cycle(cycle);}, 2);
    ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Deactivate)) << "round " << i;
    ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Cleanup)) << "round " << i;
    ASSERT_EQ(node.state(), State::Unconfigured) << "round " << i;
  }
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure));
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Activate));
  easynav::make_transition(node, crom::Transition::Shutdown);
  EXPECT_EQ(node.state(), State::Finalized);
}

TEST_F(PlannerNodeTest, TransitionsOutOfOrderChangeNothing)
{
  PlannerNode node(with_planner().arguments());
  EXPECT_FALSE(easynav::make_transition(node, crom::Transition::Activate));
  EXPECT_FALSE(easynav::make_transition(node, crom::Transition::Deactivate));
  EXPECT_FALSE(easynav::make_transition(node, crom::Transition::Cleanup));
  EXPECT_EQ(node.state(), State::Unconfigured);
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure));
  EXPECT_FALSE(easynav::make_transition(node, crom::Transition::Configure));
  EXPECT_FALSE(easynav::make_transition(node, crom::Transition::Deactivate));
  EXPECT_EQ(node.state(), State::Inactive);
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Activate));
  EXPECT_FALSE(easynav::make_transition(node, crom::Transition::Activate));
  EXPECT_FALSE(easynav::make_transition(node, crom::Transition::Configure));
  EXPECT_FALSE(easynav::make_transition(node, crom::Transition::Cleanup));
  EXPECT_EQ(node.state(), State::Active);
}

TEST_F(PlannerNodeTest, ShutdownFromAnyStateEndsIt)
{
  for (int stage = 0; stage < 3; ++stage) {
    PlannerNode node(with_planner().arguments());
    if (stage >= 1) {ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure));}
    if (stage >= 2) {ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Activate));}
    easynav::make_transition(node, crom::Transition::Shutdown);
    EXPECT_EQ(node.state(), State::Finalized) << stage;
    // Over: nothing else is made of it, and a cycle does nothing.
    EXPECT_FALSE(easynav::make_transition(node, crom::Transition::Configure));
    EXPECT_FALSE(easynav::make_transition(node, crom::Transition::Activate));
    easynav::make_transition(node, crom::Transition::Shutdown);
    in_cycles(node, [&](crom::Cycle & cycle) {node.cycle(cycle);});
  }
}

TEST_F(PlannerNodeTest, ItPlansAtTheRateOfItsPlugin)
{
  // Known from the parameters, before the plugin is loaded: it is the rate of its stage.
  PlannerNode by_default(with_planner().arguments());
  EXPECT_DOUBLE_EQ(by_default.get_frequency(), 10.0);
  PlannerNode slow(with_planner().set("my_planner.freq", 3.0).arguments());
  EXPECT_DOUBLE_EQ(slow.get_frequency(), 3.0);
  ASSERT_TRUE(easynav::make_transition(slow, crom::Transition::Configure));
  EXPECT_DOUBLE_EQ(slow.get_frequency(), 3.0);
  PlannerNode none(Parameters().arguments());
  EXPECT_DOUBLE_EQ(none.get_frequency(), 10.0);
}

TEST_F(PlannerNodeTest, ARateThatIsNoneRefusesTheConfiguration)
{
  for (const double bad : {0.0, -3.0}) {
    PlannerNode node(with_planner().set("my_planner.freq", bad).arguments());
    EXPECT_FALSE(easynav::make_transition(node, crom::Transition::Configure)) << bad;
  }
}

TEST_F(PlannerNodeTest, ThePlannerRunsOnceInEveryCycleOfTheNode)
{
  // The dummy planner takes the time it is told to: three cycles take three times that.
  PlannerNode node(with_planner().set("my_planner.cycle_time_nort", 0.02).arguments());
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure));
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Activate));
  const auto report = in_cycles(
    node, [&](crom::Cycle & cycle) {node.cycle(cycle);}, 3);
  EXPECT_EQ(report.steps, 3u);
  EXPECT_GE(report.max_step, std::chrono::milliseconds(20));
  EXPECT_LT(report.max_step, std::chrono::milliseconds(200));
}
