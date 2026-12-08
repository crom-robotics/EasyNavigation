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

#include "nav_msgs/msg/path.hpp"

#include "easynav_common/testing/Domain.hpp"
#include "easynav_common/types/NavState.hpp"
#include "easynav_planner/PlannerNode.hpp"

using easynav::PlannerNode;
using easynav::testing::in_cycles;
using easynav::testing::Parameters;
using State = easynav::NodeBase::State;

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
  easynav::NavState nav_state_;
};

TEST_F(PlannerNodeTest, ItIsTheComponentPlannerNode)
{
  PlannerNode node(Parameters().arguments());
  EXPECT_EQ(node.get_name(), "planner_node");
  EXPECT_EQ(node.get_state(), State::UNCONFIGURED);
  EXPECT_EQ(node.component().state(), crom::State::Unconfigured);
}

TEST_F(PlannerNodeTest, WithoutPlannersItConfiguresAndDoesNothing)
{
  PlannerNode node(Parameters().arguments());
  EXPECT_TRUE(node.configure());
  EXPECT_EQ(node.get_state(), State::INACTIVE);
  EXPECT_TRUE(node.activate());
  nav_state_.set("marker", 7);
  crom::Component controller("controller_node", "/", Parameters().arguments());
  auto plan = controller.connect<nav_msgs::msg::Path>("/plan");
  in_cycles(node.component(), [&](crom::Cycle & cycle) {node.cycle(cycle, nav_state_);}, 3);
  EXPECT_EQ(plan.get(), nullptr);
  EXPECT_EQ(nav_state_.get<int>("marker"), 7);
}

TEST_F(PlannerNodeTest, MoreThanOnePlannerIsRefused)
{
  PlannerNode node(
    Parameters().set("planner_types", std::vector<std::string>{"p1", "p2"})
    .set("p1.plugin", "easynav_planner/DummyPlanner")
    .set("p2.plugin", "easynav_planner/DummyPlanner").arguments());
  EXPECT_FALSE(node.configure());
  EXPECT_EQ(node.get_state(), State::UNCONFIGURED);
}

TEST_F(PlannerNodeTest, ThePluginIsLoadedWhenItIsConfigured)
{
  PlannerNode node(with_planner().arguments());
  EXPECT_TRUE(node.configure());
  EXPECT_EQ(node.get_state(), State::INACTIVE);
}

TEST_F(PlannerNodeTest, APluginThatDoesNotExistRefusesTheConfiguration)
{
  for (const char * plugin : {"easynav_planner/NoSuchPlanner", "", "not even a class"}) {
    PlannerNode node(with_planner(plugin).arguments());
    EXPECT_FALSE(node.configure()) << plugin;
    EXPECT_EQ(node.get_state(), State::UNCONFIGURED) << plugin;
    // And nothing is left half loaded: it does nothing, and can be tried again.
    in_cycles(node.component(), [&](crom::Cycle & cycle) {node.cycle(cycle, nav_state_);});
    EXPECT_FALSE(node.configure()) << plugin;
  }
}

TEST_F(PlannerNodeTest, EveryPathOfItsLifeCanBeRepeated)
{
  PlannerNode node(with_planner().arguments());
  for (int i = 0; i < 3; ++i) {
    ASSERT_TRUE(node.configure()) << "round " << i;
    ASSERT_TRUE(node.activate()) << "round " << i;
    ASSERT_EQ(node.get_state(), State::ACTIVE) << "round " << i;
    in_cycles(node.component(), [&](crom::Cycle & cycle) {node.cycle(cycle, nav_state_);}, 2);
    ASSERT_TRUE(node.deactivate()) << "round " << i;
    ASSERT_TRUE(node.cleanup()) << "round " << i;
    ASSERT_EQ(node.get_state(), State::UNCONFIGURED) << "round " << i;
  }
  ASSERT_TRUE(node.configure());
  ASSERT_TRUE(node.activate());
  node.shutdown();
  EXPECT_EQ(node.get_state(), State::FINALIZED);
}

TEST_F(PlannerNodeTest, TransitionsOutOfOrderChangeNothing)
{
  PlannerNode node(with_planner().arguments());
  EXPECT_FALSE(node.activate());
  EXPECT_FALSE(node.deactivate());
  EXPECT_FALSE(node.cleanup());
  EXPECT_EQ(node.get_state(), State::UNCONFIGURED);
  ASSERT_TRUE(node.configure());
  EXPECT_FALSE(node.configure());
  EXPECT_FALSE(node.deactivate());
  EXPECT_EQ(node.get_state(), State::INACTIVE);
  ASSERT_TRUE(node.activate());
  EXPECT_FALSE(node.activate());
  EXPECT_FALSE(node.configure());
  EXPECT_FALSE(node.cleanup());
  EXPECT_EQ(node.get_state(), State::ACTIVE);
}

TEST_F(PlannerNodeTest, ShutdownFromAnyStateEndsIt)
{
  for (int stage = 0; stage < 3; ++stage) {
    PlannerNode node(with_planner().arguments());
    if (stage >= 1) {ASSERT_TRUE(node.configure());}
    if (stage >= 2) {ASSERT_TRUE(node.activate());}
    node.shutdown();
    EXPECT_EQ(node.get_state(), State::FINALIZED) << stage;
    // Over: nothing else is made of it, and a cycle does nothing.
    EXPECT_FALSE(node.configure());
    EXPECT_FALSE(node.activate());
    node.shutdown();
    in_cycles(node.component(), [&](crom::Cycle & cycle) {node.cycle(cycle, nav_state_);});
  }
}

TEST_F(PlannerNodeTest, ItPlansAtTheRateOfItsPlugin)
{
  // Known from the parameters, before the plugin is loaded: it is the rate of its stage.
  PlannerNode by_default(with_planner().arguments());
  EXPECT_DOUBLE_EQ(by_default.get_frequency(), 10.0);
  PlannerNode slow(with_planner().set("my_planner.freq", 3.0).arguments());
  EXPECT_DOUBLE_EQ(slow.get_frequency(), 3.0);
  ASSERT_TRUE(slow.configure());
  EXPECT_DOUBLE_EQ(slow.get_frequency(), 3.0);
  PlannerNode none(Parameters().arguments());
  EXPECT_DOUBLE_EQ(none.get_frequency(), 10.0);
}

TEST_F(PlannerNodeTest, ARateThatIsNoneRefusesTheConfiguration)
{
  for (const double bad : {0.0, -3.0}) {
    PlannerNode node(with_planner().set("my_planner.freq", bad).arguments());
    EXPECT_FALSE(node.configure()) << bad;
  }
}

TEST_F(PlannerNodeTest, ThePlannerRunsOnceInEveryCycleOfTheNode)
{
  // The dummy planner takes the time it is told to: three cycles take three times that.
  PlannerNode node(with_planner().set("my_planner.cycle_time_nort", 0.02).arguments());
  ASSERT_TRUE(node.configure());
  ASSERT_TRUE(node.activate());
  const auto report = in_cycles(
    node.component(), [&](crom::Cycle & cycle) {node.cycle(cycle, nav_state_);}, 3);
  EXPECT_EQ(report.steps, 3u);
  EXPECT_GE(report.max_step, std::chrono::milliseconds(20));
  EXPECT_LT(report.max_step, std::chrono::milliseconds(200));
}
