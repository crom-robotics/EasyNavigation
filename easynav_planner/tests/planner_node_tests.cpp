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
#include <cstddef>
#include <cstdint>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "gtest/gtest.h"

#include "crom/nav_msgs/msg/path.hpp"

#include "easynav_common/testing/Domain.hpp"
#include "easynav_common/testing/LogCapture.hpp"
#include "easynav_common/Time.hpp"
#include "easynav_common/types/NavState.hpp"
#include "easynav_core/testing/Rates.hpp"
#include "easynav_planner/PlannerNode.hpp"

using easynav::NavState;
using easynav::PlannerNode;
using easynav::testing::in_cycles;
using easynav::testing::Parameters;
using State = crom::State;
using Path = crom::nav_msgs::msg::Path;

namespace
{

const char kPath[] = "path";
const char kDummy[] = "easynav_planner/DummyPlanner";
const char kPathPlanner[] = "easynav_planner_tests/PathPlanner";

// Running cycles makes a component active: the tests run them only between these two.
bool start(PlannerNode & node)
{
  return easynav::make_transition(node, crom::Transition::Configure) &&
         easynav::make_transition(node, crom::Transition::Activate);
}

bool stop(PlannerNode & node)
{
  return easynav::make_transition(node, crom::Transition::Deactivate) &&
         easynav::make_transition(node, crom::Transition::Cleanup);
}

void run(PlannerNode & node, std::uint64_t times = 1)
{
  in_cycles(node, [&](crom::Cycle & cycle) {node.cycle(cycle);}, times);
}

// One cycle of the node, and its time.
crom::Time run_at(PlannerNode & node)
{
  crom::Time now;
  in_cycles(
    node, [&](crom::Cycle & cycle) {
      now = cycle.now();
      node.cycle(cycle);
    });
  return now;
}

// The path as a part that starts a cycle now reads it.
const Path & path_in(NavState & view)
{
  view.begin_cycle();
  return view.get<Path>(kPath);
}

// The update that left a path of the planner of the tests: the x of its first pose.
int update_of(const Path & path)
{
  return path.poses.empty() ? -1 : static_cast<int>(path.poses.front().pose.position.x);
}

int update_in(NavState & view)
{
  return update_of(path_in(view));
}

// The parameters of a node with the planner of the tests.
Parameters with_path_planner()
{
  return Parameters().set("planner_types", std::vector<std::string>{"mine"})
         .set("mine.plugin", kPathPlanner);
}

}  // namespace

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
  run(node, 3);
  EXPECT_FALSE(node.nav_state().main().has(kPath)) << "no path";
  // Only what it declared when it configured: its path and its diagnostic, with no value.
  EXPECT_EQ(node.nav_state().main().debug_string(), "diagnostics = 1 [diagnostics.path]\n");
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

// ─── Official cases of the node with the navigation state ───────────────────────────────────

// Official: cycle_with_no_plugin.
TEST_F(PlannerNodeTest, CyclesWithNoPluginLeaveTheNavStateAsItWas)
{
  // Not even configured, as the official case, and configured.
  for (const bool configured : {false, true}) {
    NavState state;
    PlannerNode node(Parameters().arguments());
    node.use_nav_state(state);
    if (configured) {ASSERT_TRUE(start(node));}
    EXPECT_NO_THROW(run(node, 2));
    EXPECT_FALSE(state.has(kPath)) << configured;
    // Configured, only what it declared: its diagnostic in the group, with no value.
    EXPECT_EQ(state.has_group("diagnostics"), configured) << configured;
    EXPECT_EQ(state.debug_string(), configured ? "diagnostics = 1 [diagnostics.path]\n" : "");
  }
}

// Official: cycle_with_plugin_does_not_crash.
TEST_F(PlannerNodeTest, CyclesWithTheDummyPlannerRunAndLeaveNoPath)
{
  NavState state;
  PlannerNode node(with_planner(kDummy).arguments());
  node.use_nav_state(state);
  ASSERT_TRUE(start(node));
  EXPECT_NO_THROW(run(node, 3));
  EXPECT_FALSE(state.has(kPath)) << "the dummy planner plans nothing";
  EXPECT_FALSE(state.has("diagnostics.path"));
  EXPECT_EQ(state.debug_string(),
    easynav::testing::dump_of_rates({"my_planner"}, {"diagnostics.path"}));
}

// ─── The path in the navigation state ────────────────────────────────────────────────────────

TEST_F(PlannerNodeTest, ThePluginLeavesItsPathInTheNavState)
{
  NavState state;
  NavState controller = state.view("controller_node");
  PlannerNode node(with_path_planner().arguments());
  node.use_nav_state(state);
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure));
  EXPECT_FALSE(controller.has(kPath)) << "configuring writes nothing";
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Activate));
  EXPECT_FALSE(controller.has(kPath)) << "nor activating";

  crom::Time now = run_at(node);
  ASSERT_TRUE(controller.has(kPath));
  {
    const Path & path = path_in(controller);
    EXPECT_EQ(path.header.frame_id, "map");
    EXPECT_EQ(easynav::to_time(path.header.stamp), now) << "the time of the cycle";
    ASSERT_EQ(path.poses.size(), 3u);
    for (std::size_t i = 0; i < path.poses.size(); ++i) {
      const auto & pose = path.poses[i];
      EXPECT_DOUBLE_EQ(pose.pose.position.x, 1.0 + static_cast<double>(i));
      EXPECT_DOUBLE_EQ(pose.pose.position.y, static_cast<double>(i));
      EXPECT_DOUBLE_EQ(pose.pose.orientation.w, 1.0);
      EXPECT_EQ(pose.header.frame_id, "map");
      EXPECT_EQ(easynav::to_time(pose.header.stamp), now);
    }
  }

  // Each cycle leaves a new path.
  for (int cycle = 2; cycle <= 6; ++cycle) {
    const crom::Time before = now;
    now = run_at(node);
    const Path & path = path_in(controller);
    EXPECT_EQ(update_of(path), cycle);
    EXPECT_EQ(easynav::to_time(path.header.stamp), now) << cycle;
    EXPECT_GT(now, before) << cycle;
  }
  EXPECT_EQ(state.keys_of<Path>(), std::vector<std::string>{kPath});
  EXPECT_FALSE(state.has("diagnostics.path")) << "finite paths: nothing to report";
  EXPECT_EQ(
    state.get_group_keys("diagnostics"),
    (std::vector<std::string>{"diagnostics.path", "diagnostics.mine.rt_rate",
      "diagnostics.mine.rate"})) << "declared when it configured";
}

TEST_F(PlannerNodeTest, ThePathGoesOnNoTopicOfTheNode)
{
  // "plan" was an internal link of the port: the path is in the navigation state.
  crom::Component controller("controller_node", "/", Parameters().arguments());
  auto plan = controller.connect_in<Path>("/plan");
  auto relative = controller.connect_in<Path>("/planner_node/plan");
  PlannerNode node(with_path_planner().arguments());
  ASSERT_TRUE(start(node));
  run(node, 3);
  EXPECT_TRUE(node.nav_state().main().has(kPath));
  EXPECT_EQ(plan.get(), nullptr);
  EXPECT_EQ(relative.get(), nullptr);
}

TEST_F(PlannerNodeTest, APathSetByValueIsReadInPlaceAndCopiedToKeepIt)
{
  NavState state;
  NavState controller = state.view("controller_node");
  PlannerNode node(with_path_planner().arguments());
  node.use_nav_state(state);
  ASSERT_TRUE(start(node));
  run(node, 2);

  const Path & read = path_in(controller);
  EXPECT_EQ(&controller.get<Path>(kPath), &read) << "the same object, not a copy";
  const std::shared_ptr<const Path> kept = controller.get_ptr<Path>(kPath);
  EXPECT_NE(kept.get(), &read) << "a copy to keep";
  EXPECT_EQ(update_of(*kept), 2);
  EXPECT_EQ(update_of(controller.get_safe<Path>(kPath)), 2);

  run(node, 3);
  EXPECT_EQ(update_of(*kept), 2) << "what was kept is not what the plugin writes on";
  EXPECT_EQ(update_in(controller), 5);
}

TEST_F(PlannerNodeTest, APathSetByPointerIsReadWithoutACopy)
{
  NavState state;
  NavState controller = state.view("controller_node");
  NavState recovery = state.view("recovery_manager_node");
  PlannerNode node(with_path_planner().set("mine.by_pointer", true).arguments());
  node.use_nav_state(state);
  ASSERT_TRUE(start(node));
  run(node, 2);

  const std::shared_ptr<const Path> kept = controller.get_ptr<Path>(kPath);
  ASSERT_NE(kept, nullptr);
  EXPECT_EQ(update_of(*kept), 2);
  EXPECT_EQ(&controller.get<Path>(kPath), kept.get()) << "the object the plugin made";
  recovery.begin_cycle();
  EXPECT_EQ(recovery.get_ptr<Path>(kPath), kept) << "one object for every reader";

  // The next path is another object: the one kept is good beyond the cycle, and unchanged.
  run(node, 3);
  EXPECT_EQ(controller.get_ptr<Path>(kPath), kept) << "still, in the same cycle of the reader";
  controller.begin_cycle();
  const std::shared_ptr<const Path> next = controller.get_ptr<Path>(kPath);
  EXPECT_NE(next, kept);
  EXPECT_EQ(update_of(*next), 5);
  EXPECT_EQ(update_of(*kept), 2);
}

TEST_F(PlannerNodeTest, AViewKeepsThePathStillUntilItsNextCycle)
{
  for (const bool by_pointer : {false, true}) {
    NavState state;
    NavState controller = state.view("controller_node");
    PlannerNode node(with_path_planner().set("mine.by_pointer", by_pointer).arguments());
    node.use_nav_state(state);
    ASSERT_TRUE(start(node));
    const crom::Time first = run_at(node);
    const Path & seen = path_in(controller);
    EXPECT_EQ(update_of(seen), 1) << by_pointer;
    run(node, 3);
    EXPECT_EQ(update_of(seen), 1) << "what a step read does not move: " << by_pointer;
    EXPECT_EQ(update_of(controller.get<Path>(kPath)), 1) << by_pointer;
    EXPECT_EQ(easynav::to_time(seen.header.stamp), first) << by_pointer;
    ASSERT_EQ(seen.poses.size(), 3u);
    EXPECT_DOUBLE_EQ(seen.poses.back().pose.position.x, 3.0) << "every pose of it";
    const Path & now = path_in(controller);
    EXPECT_EQ(update_of(now), 4) << by_pointer;
    EXPECT_GT(easynav::to_time(now.header.stamp), first) << by_pointer;
  }
}

TEST_F(PlannerNodeTest, AReaderThatArrivesLateReadsTheLatestPath)
{
  NavState state;
  PlannerNode node(with_path_planner().arguments());
  node.use_nav_state(state);
  ASSERT_TRUE(start(node));
  run(node, 7);
  NavState late = state.view("controller_node");
  EXPECT_TRUE(late.has(kPath));
  EXPECT_EQ(update_of(late.get<Path>(kPath)), 7) << "without a begin_cycle() of its own";
  run(node);
  EXPECT_EQ(update_of(late.get<Path>(kPath)), 7);
  EXPECT_EQ(update_in(late), 8);
}

TEST_F(PlannerNodeTest, EveryPartReadsTheSamePath)
{
  NavState state;
  PlannerNode node(with_path_planner().arguments());
  node.use_nav_state(state);
  ASSERT_TRUE(start(node));
  std::vector<NavState> parts;
  for (const char * owner :
    {"controller_node", "controller_node", "localizer_node", "sensors_node", "system_node",
      "goal_manager", "recovery_manager_node", "maps_manager_node"})
  {
    parts.push_back(state.view(owner));
  }
  for (int cycle = 1; cycle <= 3; ++cycle) {
    run(node);
    for (auto & part : parts) {
      EXPECT_EQ(update_in(part), cycle) << part.owner();
      EXPECT_EQ(&part.get<Path>(kPath), &parts.front().get<Path>(kPath)) << part.owner();
    }
  }
  // The two views of the node itself, too.
  EXPECT_EQ(update_of(node.nav_state().main().get<Path>(kPath)), 3) << "what its cycle left";
  EXPECT_EQ(update_in(node.nav_state().rt()), 3);
}

TEST_F(PlannerNodeTest, AloneTheNodeHasAStateOfItsOwn)
{
  PlannerNode node(with_path_planner().arguments());
  PlannerNode other(Parameters().arguments());
  ASSERT_TRUE(start(node));
  run(node, 2);
  EXPECT_TRUE(node.nav_state().main().has(kPath));
  EXPECT_EQ(update_in(node.nav_state().rt()), 2);
  EXPECT_FALSE(other.nav_state().main().has(kPath));
  EXPECT_EQ(node.nav_state().main().owner(), "planner_node");
  EXPECT_EQ(node.nav_state().rt().owner(), "planner_node");
}

TEST_F(PlannerNodeTest, TheStateItIsGivenIsTheOneItWritesOn)
{
  NavState first;
  NavState second;
  PlannerNode node(with_path_planner().arguments());
  node.use_nav_state(first);
  ASSERT_TRUE(start(node));
  run(node, 2);
  EXPECT_EQ(update_in(first), 2);
  EXPECT_FALSE(second.has(kPath));

  // Another state before it is configured again: the first keeps what it had.
  ASSERT_TRUE(stop(node));
  node.use_nav_state(second);
  ASSERT_TRUE(start(node));
  run(node, 3);
  EXPECT_EQ(update_in(second), 3) << "a plugin made again counts again";
  EXPECT_EQ(update_in(first), 2);
}

TEST_F(PlannerNodeTest, PathsOfEverySizeGoThrough)
{
  for (const bool by_pointer : {false, true}) {
    for (const int poses : {0, 1, 2, 1000, 20000}) {
      NavState state;
      NavState controller = state.view("controller_node");
      PlannerNode node(
        with_path_planner().set("mine.by_pointer", by_pointer).set("mine.poses",
        poses).arguments());
      node.use_nav_state(state);
      ASSERT_TRUE(start(node));
      for (int cycle = 1; cycle <= 3; ++cycle) {
        run(node);
        const Path & path = path_in(controller);
        ASSERT_EQ(path.poses.size(), static_cast<std::size_t>(poses));
        EXPECT_EQ(path.header.frame_id, "map");
        if (poses > 0) {
          EXPECT_EQ(update_of(path), cycle) << poses;
          EXPECT_DOUBLE_EQ(path.poses.back().pose.position.x, cycle + poses - 1.0) << poses;
          EXPECT_DOUBLE_EQ(path.poses.back().pose.position.y, poses - 1.0) << poses;
        }
      }
      EXPECT_FALSE(state.has("diagnostics.path")) << "an empty path is not a fault: " << poses;
    }
  }
}

// ─── One writer ──────────────────────────────────────────────────────────────────────────────

TEST_F(PlannerNodeTest, OnlyThePlannerNodeWritesThePath)
{
  NavState state;
  PlannerNode node(with_path_planner().arguments());
  node.use_nav_state(state);
  ASSERT_TRUE(start(node));
  run(node, 2);

  Path intruder;
  intruder.header.frame_id = "intruder";
  for (const char * owner : {"controller_node", "maps_manager_node", "system_node", ""}) {
    NavState other = state.view(owner);
    EXPECT_THROW(other.set(kPath, intruder), std::runtime_error) << owner;
    EXPECT_THROW(other.set(kPath, std::make_shared<Path>(intruder)), std::runtime_error);
    EXPECT_EQ(path_in(other).header.frame_id, "map") << owner;
  }
  EXPECT_THROW(state.set(kPath, intruder), std::runtime_error) << "nor the state itself";
  // Nor a value of another type, whoever sets it.
  EXPECT_THROW(node.nav_state().main().set(kPath, 3), std::runtime_error);
  EXPECT_THROW(node.nav_state().main().get<int>(kPath), std::runtime_error);

  run(node);
  EXPECT_EQ(update_in(state), 3) << "the planner goes on";
}

// ─── A configure again, and plugins that fail ────────────────────────────────────────────────

TEST_F(PlannerNodeTest, ThePathOutlivesACleanupAndAConfigureAgain)
{
  NavState state;
  NavState controller = state.view("controller_node");
  PlannerNode node(with_path_planner().arguments());
  node.use_nav_state(state);
  ASSERT_TRUE(start(node));
  run(node, 4);
  ASSERT_EQ(update_in(controller), 4);

  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Deactivate));
  EXPECT_EQ(update_in(controller), 4) << "inactive";
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Cleanup));
  EXPECT_EQ(update_in(controller), 4) << "cleaned up: the plugin is gone, its path is not";
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure));
  EXPECT_EQ(update_in(controller), 4) << "configured again";
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Activate));
  EXPECT_EQ(update_in(controller), 4) << "until the new plugin plans";

  // The plugin made again writes the same key as the same node.
  run(node);
  EXPECT_EQ(update_in(controller), 1);
  for (int round = 0; round < 3; ++round) {
    ASSERT_TRUE(stop(node)) << round;
    ASSERT_TRUE(start(node)) << round;
    run(node, 2);
    EXPECT_EQ(update_in(controller), 2) << round;
  }
  easynav::make_transition(node, crom::Transition::Shutdown);
  EXPECT_EQ(update_in(controller), 2) << "and its end";
}

TEST_F(PlannerNodeTest, ThePathOutlivesTheNode)
{
  NavState state;
  {
    PlannerNode node(with_path_planner().arguments());
    node.use_nav_state(state);
    ASSERT_TRUE(start(node));
    run(node, 2);
  }
  EXPECT_EQ(update_in(state), 2);
  // Another planner node of the same name goes on with the key.
  PlannerNode node(with_path_planner().arguments());
  node.use_nav_state(state);
  ASSERT_TRUE(start(node));
  run(node);
  EXPECT_EQ(update_in(state), 1);
}

// The first test with a plugin that throws: the error is said at most once a second.
TEST_F(PlannerNodeTest, APlannerThatThrowsLeavesThePathAsItWas)
{
  NavState state;
  NavState controller = state.view("controller_node");
  PlannerNode node(
    with_path_planner().set("mine.fail_from", 3).set("mine.fail_until", 5).arguments());
  node.use_nav_state(state);
  ASSERT_TRUE(start(node));
  const crom::Time first = run_at(node);
  run(node);
  ASSERT_EQ(update_in(controller), 2);
  const crom::Time second = easynav::to_time(controller.get<Path>(kPath).header.stamp);
  EXPECT_GT(second, first);

  {
    easynav::testing::LogCapture log;
    EXPECT_NO_THROW(run(node, 3));
    EXPECT_EQ(log.count({"Exception in update() of planner [mine]", "update fails"}, "ERROR"), 1u);
  }
  const Path & stale = path_in(controller);
  EXPECT_EQ(update_of(stale), 2) << "nothing new: its stamp says how old it is";
  EXPECT_EQ(easynav::to_time(stale.header.stamp), second);
  EXPECT_FALSE(state.has("diagnostics.path")) << "the path it left was finite";

  // The planner works again.
  run(node);
  EXPECT_EQ(update_in(controller), 6);
}

TEST_F(PlannerNodeTest, APlannerThatAlwaysThrowsLeavesNoPath)
{
  NavState state;
  PlannerNode node(with_path_planner().set("mine.fail_from", 1).arguments());
  node.use_nav_state(state);
  ASSERT_TRUE(start(node));
  EXPECT_NO_THROW(run(node, 5));
  EXPECT_FALSE(state.has(kPath));
  EXPECT_FALSE(state.has("diagnostics.path"));
  EXPECT_EQ(node.state(), State::Active) << "a faulty plugin does not bring the node down";
}

TEST_F(PlannerNodeTest, APlannerThatGoesQuietLeavesItsLastPath)
{
  NavState state;
  NavState controller = state.view("controller_node");
  PlannerNode node(with_path_planner().set("mine.quiet_from", 3).arguments());
  node.use_nav_state(state);
  ASSERT_TRUE(start(node));
  run(node, 2);
  const Path & last = path_in(controller);
  run(node, 4);
  EXPECT_EQ(&path_in(controller), &last) << "no new value: the same object";
  EXPECT_EQ(update_in(controller), 2);
}

TEST_F(PlannerNodeTest, APathSomebodyElseSetFirstIsNotThePlanners)
{
  // The node declares the path when it configures: it does not configure, and says whose it
  // is; the path is still the other's.
  NavState state;
  NavState other = state.view("system_node");
  Path theirs;
  theirs.header.frame_id = "theirs";
  other.set(kPath, theirs);
  PlannerNode node(with_path_planner().arguments());
  node.use_nav_state(state);
  // Its code for configure fails, and says whose the key is.
  std::string why;
  try {
    (void)start(node);
  } catch (const std::runtime_error & e) {
    why = e.what();
  }
  EXPECT_EQ(node.state(), crom::State::Unconfigured);
  EXPECT_NE(why.find("Another writer"), std::string::npos) << why;
  EXPECT_NE(why.find("\"path\""), std::string::npos) << why;
  EXPECT_NE(why.find("system_node"), std::string::npos) << why;
  EXPECT_EQ(path_in(other).header.frame_id, "theirs");
  EXPECT_TRUE(path_in(other).poses.empty());
}
