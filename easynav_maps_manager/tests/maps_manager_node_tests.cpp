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

#include "crom/nav_msgs/msg/occupancy_grid.hpp"

#include "easynav_common/testing/Domain.hpp"
#include "easynav_common/Time.hpp"
#include "easynav_common/types/NavState.hpp"
#include "easynav_core/testing/Rates.hpp"
#include "easynav_maps_manager/MapsManagerNode.hpp"

using easynav::MapsManagerNode;
using easynav::NavState;
using easynav::testing::in_cycles;
using easynav::testing::Parameters;
using State = crom::State;
using Grid = crom::nav_msgs::msg::OccupancyGrid;

namespace
{

const char kMap[] = "map";
const char kBase[] = "map.base";
const char kMapTime[] = "map_time";
const char kDummy[] = "easynav_maps_manager/DummyMapsManager";
const char kGrid[] = "easynav_maps_manager_tests/GridMapsManager";

// Running cycles makes a component active: the tests run them only between these two.
bool start(MapsManagerNode & node)
{
  return easynav::make_transition(node, crom::Transition::Configure) &&
         easynav::make_transition(node, crom::Transition::Activate);
}

bool stop(MapsManagerNode & node)
{
  return easynav::make_transition(node, crom::Transition::Deactivate) &&
         easynav::make_transition(node, crom::Transition::Cleanup);
}

void run(MapsManagerNode & node, std::uint64_t times = 1)
{
  in_cycles(node, [&](crom::Cycle & cycle) {node.cycle(cycle);}, times);
}

// One cycle of the node, and its time.
crom::Time run_at(MapsManagerNode & node)
{
  crom::Time now;
  in_cycles(
    node, [&](crom::Cycle & cycle) {
      now = cycle.now();
      node.cycle(cycle);
    });
  return now;
}

// A map as a part that starts a cycle now reads it.
const Grid & grid_in(NavState & view, const char * key = kMap)
{
  view.begin_cycle();
  return view.get<Grid>(key);
}

// The value of the cells of a map, which are all the same; -1 if they are not, or none.
int cells_of(const Grid & grid)
{
  if (grid.data.empty()) {return -1;}
  for (const auto cell : grid.data) {
    if (cell != grid.data.front()) {return -1;}
  }
  return grid.data.front();
}

int cells_in(NavState & view, const char * key = kMap)
{
  return cells_of(grid_in(view, key));
}

// The parameters of a node with the maps managers of the tests `names`.
Parameters with_grids(const std::vector<std::string> & names)
{
  Parameters parameters;
  parameters.set("map_types", names);
  for (const auto & name : names) {
    parameters.set(name + ".plugin", kGrid);
  }
  return parameters;
}

}  // namespace

class MapsManagerNodeTest : public ::testing::Test
{
protected:
  // The parameters of a node with one plugin, the dummy one unless another class is said.
  static Parameters with_plugin(
    const std::string & plugin = "easynav_maps_manager/DummyMapsManager")
  {
    return Parameters().set("map_types", std::vector<std::string>{"mine"})
           .set("mine.plugin", plugin);
  }

  easynav::testing::Domain domain_;
};

TEST_F(MapsManagerNodeTest, ItIsTheComponentOfItsName)
{
  MapsManagerNode node(Parameters().arguments());
  EXPECT_EQ(node.name(), "maps_manager_node");
  EXPECT_EQ(node.state(), State::Unconfigured);
}

TEST_F(MapsManagerNodeTest, WithoutPluginsItConfiguresAndDoesNothing)
{
  MapsManagerNode node(Parameters().arguments());
  EXPECT_TRUE(easynav::make_transition(node, crom::Transition::Configure));
  EXPECT_TRUE(easynav::make_transition(node, crom::Transition::Activate));
  crom::Component localizer("localizer_node", "/", Parameters().arguments());
  auto map = localizer.connect_in<Grid>("/map");
  run(node, 3);
  EXPECT_EQ(map.get(), nullptr) << "no map";
  EXPECT_FALSE(node.nav_state().main().has(kMap)) << "no map";
  EXPECT_EQ(node.nav_state().main().debug_string(), "");
}

TEST_F(MapsManagerNodeTest, ThePluginIsLoadedWhenItIsConfigured)
{
  MapsManagerNode node(with_plugin().arguments());
  EXPECT_TRUE(easynav::make_transition(node, crom::Transition::Configure));
  EXPECT_EQ(node.state(), State::Inactive);
}

TEST_F(MapsManagerNodeTest, SeveralPluginsRunInEveryCycleEachForItsTime)
{
  // Each dummy takes the time it is told to: a cycle takes the sum.
  MapsManagerNode node(
    Parameters().set("map_types", std::vector<std::string>{"p1", "p2"})
    .set("p1.plugin", "easynav_maps_manager/DummyMapsManager").set("p1.cycle_time_nort", 0.01)
    .set("p2.plugin", "easynav_maps_manager/DummyMapsManager").set("p2.cycle_time_nort",
    0.02).arguments());
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure));
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Activate));
  const auto report = in_cycles(
    node, [&](crom::Cycle & cycle) {node.cycle(cycle);}, 2);
  EXPECT_EQ(report.steps, 2u);
  EXPECT_GE(report.max_step, std::chrono::milliseconds(30));
  EXPECT_LT(report.max_step, std::chrono::milliseconds(300));
}

TEST_F(MapsManagerNodeTest, OnePluginThatCannotBeLoadedRefusesAllOfThem)
{
  MapsManagerNode node(
    Parameters().set("map_types", std::vector<std::string>{"good", "bad"})
    .set("good.plugin", "easynav_maps_manager/DummyMapsManager").set("bad.plugin",
    "easynav_maps_manager/NoSuchPlugin").arguments());
  EXPECT_FALSE(easynav::make_transition(node, crom::Transition::Configure));
  EXPECT_EQ(node.state(), State::Unconfigured);
}

TEST_F(MapsManagerNodeTest, APluginThatDoesNotExistRefusesTheConfiguration)
{
  for (const char * plugin : {"easynav_maps_manager/NoSuchPlugin", "", "not even a class"}) {
    MapsManagerNode node(with_plugin(plugin).arguments());
    EXPECT_FALSE(easynav::make_transition(node, crom::Transition::Configure)) << plugin;
    EXPECT_EQ(node.state(), State::Unconfigured) << plugin;
    // Nothing is left half loaded: it does nothing, and can be tried again.
    in_cycles(
      node, [&](crom::Cycle & cycle) {
        node.cycle(cycle);
      });
    EXPECT_FALSE(easynav::make_transition(node, crom::Transition::Configure)) << plugin;
  }
}

TEST_F(MapsManagerNodeTest, ARateThatIsNoneRefusesTheConfiguration)
{
  for (const char * which : {"mine.freq", "mine.rt_freq"}) {
    MapsManagerNode node(with_plugin().set(which, 0.0).arguments());
    EXPECT_FALSE(easynav::make_transition(node, crom::Transition::Configure)) << which;
  }
}

TEST_F(MapsManagerNodeTest, EveryPathOfItsLifeCanBeRepeated)
{
  MapsManagerNode node(with_plugin().arguments());
  for (int i = 0; i < 3; ++i) {
    ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure)) << "round " << i;
    ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Activate)) << "round " << i;
    in_cycles(
      node, [&](crom::Cycle & cycle) {
        node.cycle(cycle);
      }, 2);
    ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Deactivate)) << "round " << i;
    ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Cleanup)) << "round " << i;
    ASSERT_EQ(node.state(), State::Unconfigured) << "round " << i;
  }
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure));
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Activate));
  easynav::make_transition(node, crom::Transition::Shutdown);
  EXPECT_EQ(node.state(), State::Finalized);
}

TEST_F(MapsManagerNodeTest, ShutdownFromAnyStateEndsIt)
{
  for (int stage = 0; stage < 3; ++stage) {
    MapsManagerNode node(with_plugin().arguments());
    if (stage >= 1) {ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure));}
    if (stage >= 2) {ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Activate));}
    easynav::make_transition(node, crom::Transition::Shutdown);
    EXPECT_EQ(node.state(), State::Finalized) << stage;
    EXPECT_FALSE(easynav::make_transition(node, crom::Transition::Configure));
    in_cycles(
      node, [&](crom::Cycle & cycle) {
        node.cycle(cycle);
      });
  }
}

TEST_F(MapsManagerNodeTest, ItsRateIsTheHighestOfItsPlugins)
{
  MapsManagerNode by_default(with_plugin().arguments());
  EXPECT_DOUBLE_EQ(by_default.get_frequency(), 10.0);
  MapsManagerNode node(
    Parameters().set("map_types", std::vector<std::string>{"slow", "fast"})
    .set("slow.plugin", "easynav_maps_manager/DummyMapsManager").set("slow.freq", 2.0)
    .set("fast.plugin", "easynav_maps_manager/DummyMapsManager").set("fast.freq",
    20.0).arguments());
  EXPECT_DOUBLE_EQ(node.get_frequency(), 20.0);
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure));
  EXPECT_DOUBLE_EQ(node.get_frequency(), 20.0);
}

// ─── Official cases of the node with the navigation state ───────────────────────────────────

// Official: configure_succeeds_with_two_plugins.
TEST_F(MapsManagerNodeTest, MoreThanOnePluginIsConfigured)
{
  MapsManagerNode node(
    Parameters().set("map_types", std::vector<std::string>{"map_a", "map_b"})
    .set("map_a.plugin", kDummy).set("map_b.plugin", kDummy).arguments());
  EXPECT_TRUE(easynav::make_transition(node, crom::Transition::Configure));
  EXPECT_EQ(node.state(), State::Inactive);
}

// Official: cycle_with_no_managers.
TEST_F(MapsManagerNodeTest, CyclesWithNoManagersLeaveTheNavStateAsItWas)
{
  // Not even configured, as the official case, and configured.
  for (const bool configured : {false, true}) {
    NavState state;
    MapsManagerNode node(Parameters().arguments());
    node.use_nav_state(state);
    if (configured) {ASSERT_TRUE(start(node));}
    EXPECT_NO_THROW(run(node, 2));
    EXPECT_FALSE(state.has(kMap)) << configured;
    EXPECT_EQ(state.debug_string(), "") << configured;
  }
}

// Official: cycle_with_managers_does_not_crash, cycle_with_multiple_managers_does_not_crash.
TEST_F(MapsManagerNodeTest, CyclesWithDummyManagersRunAndLeaveNoMap)
{
  for (const std::vector<std::string> & names :
    {std::vector<std::string>{"my_map"}, std::vector<std::string>{"map_a", "map_b"}})
  {
    NavState state;
    Parameters parameters;
    parameters.set("map_types", names);
    for (const auto & name : names) {
      parameters.set(name + ".plugin", kDummy);
    }
    MapsManagerNode node(parameters.arguments());
    node.use_nav_state(state);
    ASSERT_TRUE(start(node));
    EXPECT_NO_THROW(run(node, 3));
    EXPECT_FALSE(state.has(kMap)) << "the dummy maps manager keeps no map";
    std::vector<std::string> rates;
    for (const auto & name : names) {
      rates.push_back(name + ".rate");
    }
    EXPECT_EQ(state.debug_string(), easynav::testing::dump_of_rates(rates));
  }
}

// ─── The maps in the navigation state: "map" and the others of the plugin ────────────────────

TEST_F(MapsManagerNodeTest, ThePluginLeavesItsMapsInTheNavState)
{
  NavState state;
  NavState planner = state.view("planner_node");
  MapsManagerNode node(with_grids({"mine"}).arguments());
  node.use_nav_state(state);
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure));
  EXPECT_FALSE(planner.has(kMap)) << "configuring writes nothing";
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Activate));
  EXPECT_FALSE(planner.has(kMap)) << "nor activating";

  crom::Time now = run_at(node);
  ASSERT_TRUE(planner.has(kMap));
  ASSERT_TRUE(planner.has(kBase));
  ASSERT_TRUE(planner.has(kMapTime));
  {
    const Grid & map = grid_in(planner);
    EXPECT_EQ(map.header.frame_id, "map");
    EXPECT_EQ(easynav::to_time(map.header.stamp), now) << "the time of the cycle";
    EXPECT_EQ(map.info.width, 2u);
    EXPECT_EQ(map.info.height, 3u);
    EXPECT_FLOAT_EQ(map.info.resolution, 0.05F);
    ASSERT_EQ(map.data.size(), 6u);
    EXPECT_EQ(cells_of(map), 1);
    EXPECT_EQ(planner.get<crom::Time>(kMapTime), now);
  }

  // Each cycle leaves a new map; the one it started from stays as it was.
  for (int cycle = 2; cycle <= 6; ++cycle) {
    const crom::Time before = now;
    now = run_at(node);
    EXPECT_EQ(cells_in(planner), cycle);
    EXPECT_EQ(cells_in(planner, kBase), 0) << cycle;
    EXPECT_EQ(planner.get<crom::Time>(kMapTime), now) << cycle;
    EXPECT_GT(now, before) << cycle;
  }
  run(node, 94);
  EXPECT_EQ(cells_in(planner), 0) << "the hundredth";
  EXPECT_EQ(state.keys_of<Grid>(), (std::vector<std::string>{kMap, kBase}));
  EXPECT_EQ(state.keys_of<crom::Time>(), std::vector<std::string>{kMapTime});
}

TEST_F(MapsManagerNodeTest, AMapSetByValueIsReadInPlaceAndCopiedToKeepIt)
{
  NavState state;
  NavState planner = state.view("planner_node");
  MapsManagerNode node(with_grids({"mine"}).arguments());
  node.use_nav_state(state);
  ASSERT_TRUE(start(node));
  run(node, 2);

  const Grid & read = grid_in(planner);
  EXPECT_EQ(&planner.get<Grid>(kMap), &read) << "the same object, not a copy";
  const std::shared_ptr<const Grid> kept = planner.get_ptr<Grid>(kMap);
  EXPECT_NE(kept.get(), &read) << "a copy to keep";
  EXPECT_EQ(cells_of(*kept), 2);
  EXPECT_EQ(cells_of(planner.get_safe<Grid>(kMap)), 2);

  run(node, 3);
  EXPECT_EQ(cells_of(*kept), 2) << "what was kept is not what the plugin writes on";
  EXPECT_EQ(cells_in(planner), 5);
}

TEST_F(MapsManagerNodeTest, AMapSetByPointerIsReadWithoutACopy)
{
  NavState state;
  NavState planner = state.view("planner_node");
  NavState controller = state.view("controller_node");
  MapsManagerNode node(with_grids({"mine"}).set("mine.by_pointer", true).arguments());
  node.use_nav_state(state);
  ASSERT_TRUE(start(node));
  run(node, 2);

  const std::shared_ptr<const Grid> kept = planner.get_ptr<Grid>(kMap);
  ASSERT_NE(kept, nullptr);
  EXPECT_EQ(cells_of(*kept), 2);
  EXPECT_EQ(&planner.get<Grid>(kMap), kept.get()) << "the object the plugin made";
  EXPECT_EQ(planner.get_ptr<Grid>(kMap), kept);
  controller.begin_cycle();
  EXPECT_EQ(controller.get_ptr<Grid>(kMap), kept) << "one object for every reader";

  // The next map is another object: the one kept is good beyond the cycle, and unchanged.
  run(node, 3);
  EXPECT_EQ(planner.get_ptr<Grid>(kMap), kept) << "still, in the same cycle of the reader";
  planner.begin_cycle();
  const std::shared_ptr<const Grid> next = planner.get_ptr<Grid>(kMap);
  EXPECT_NE(next, kept);
  EXPECT_EQ(cells_of(*next), 5);
  EXPECT_EQ(cells_of(*kept), 2);
  // The map it started from goes by value, as in the official managers.
  EXPECT_EQ(cells_in(planner, kBase), 0);
  EXPECT_NE(planner.get_ptr<Grid>(kBase), planner.get_ptr<Grid>(kBase));
}

TEST_F(MapsManagerNodeTest, AViewKeepsTheMapStillUntilItsNextCycle)
{
  for (const bool by_pointer : {false, true}) {
    NavState state;
    NavState planner = state.view("planner_node");
    MapsManagerNode node(with_grids({"mine"}).set("mine.by_pointer", by_pointer).arguments());
    node.use_nav_state(state);
    ASSERT_TRUE(start(node));
    const crom::Time first = run_at(node);
    const Grid & seen = grid_in(planner);
    EXPECT_EQ(cells_of(seen), 1) << by_pointer;
    EXPECT_EQ(planner.get<crom::Time>(kMapTime), first) << by_pointer;
    run(node, 3);
    EXPECT_EQ(cells_of(seen), 1) << "what a step read does not move: " << by_pointer;
    EXPECT_EQ(cells_of(planner.get<Grid>(kMap)), 1) << by_pointer;
    EXPECT_EQ(easynav::to_time(seen.header.stamp), first) << by_pointer;
    EXPECT_EQ(planner.get<crom::Time>(kMapTime), first) << "the map and its time, together";
    const Grid & now = grid_in(planner);
    EXPECT_EQ(cells_of(now), 4) << by_pointer;
    EXPECT_EQ(planner.get<crom::Time>(kMapTime), easynav::to_time(now.header.stamp));
  }
}

TEST_F(MapsManagerNodeTest, AKeyReadForTheFirstTimeInACycleIsTheLatest)
{
  NavState state;
  NavState planner = state.view("planner_node");
  MapsManagerNode node(with_grids({"mine"}).arguments());
  node.use_nav_state(state);
  ASSERT_TRUE(start(node));
  run(node);
  planner.begin_cycle();
  EXPECT_EQ(cells_of(planner.get<Grid>(kMap)), 1);
  run(node, 2);
  // Not read yet in this cycle of the planner: the time is the one of now.
  const crom::Time time = planner.get<crom::Time>(kMapTime);
  EXPECT_GT(time, easynav::to_time(planner.get<Grid>(kMap).header.stamp));
  EXPECT_EQ(time, easynav::to_time(grid_in(planner).header.stamp));
}

TEST_F(MapsManagerNodeTest, EveryPartReadsTheSameMap)
{
  NavState state;
  MapsManagerNode node(with_grids({"mine"}).set("mine.by_pointer", true).arguments());
  node.use_nav_state(state);
  ASSERT_TRUE(start(node));
  std::vector<NavState> parts;
  for (const char * owner :
    {"planner_node", "controller_node", "localizer_node", "sensors_node", "system_node",
      "goal_manager", "recovery_manager_node", "planner_node"})
  {
    parts.push_back(state.view(owner));
  }
  for (int cycle = 1; cycle <= 3; ++cycle) {
    run(node);
    for (auto & part : parts) {
      EXPECT_EQ(cells_in(part), cycle) << part.owner();
      EXPECT_EQ(&part.get<Grid>(kMap), &parts.front().get<Grid>(kMap)) << part.owner();
    }
  }
  // The two views of the node itself, too.
  EXPECT_EQ(cells_in(node.nav_state().main()), 3);
  EXPECT_EQ(cells_in(node.nav_state().rt()), 3);
}

TEST_F(MapsManagerNodeTest, AloneTheNodeHasAStateOfItsOwn)
{
  MapsManagerNode node(with_grids({"mine"}).arguments());
  MapsManagerNode other(Parameters().arguments());
  ASSERT_TRUE(start(node));
  run(node, 2);
  // What the last cycle of the node saw, and what a new one would.
  EXPECT_TRUE(node.nav_state().main().has(kMap));
  EXPECT_EQ(cells_in(node.nav_state().rt()), 2);
  EXPECT_FALSE(other.nav_state().main().has(kMap));
  EXPECT_EQ(node.nav_state().main().owner(), "maps_manager_node");
  EXPECT_EQ(node.nav_state().rt().owner(), "maps_manager_node");
}

TEST_F(MapsManagerNodeTest, MapsOfEverySizeGoThrough)
{
  struct Size {int width; int height;};
  for (const bool by_pointer : {false, true}) {
    for (const Size & size :
      {Size{0, 0}, Size{0, 5}, Size{1, 1}, Size{1, 4096}, Size{1500, 1000}})
    {
      NavState state;
      NavState planner = state.view("planner_node");
      MapsManagerNode node(
        with_grids({"mine"}).set("mine.by_pointer", by_pointer).set("mine.width", size.width)
        .set("mine.height", size.height).arguments());
      node.use_nav_state(state);
      ASSERT_TRUE(start(node));
      // Smaller and larger values in turn in the same buffers.
      for (int cycle = 1; cycle <= 3; ++cycle) {
        run(node);
        const Grid & map = grid_in(planner);
        EXPECT_EQ(map.info.width, static_cast<std::uint32_t>(size.width));
        EXPECT_EQ(map.info.height, static_cast<std::uint32_t>(size.height));
        const std::size_t cells = static_cast<std::size_t>(size.width) * size.height;
        ASSERT_EQ(map.data.size(), cells) << size.width << "x" << size.height;
        EXPECT_EQ(cells_of(map), cells == 0 ? -1 : cycle) << size.width << "x" << size.height;
        EXPECT_EQ(grid_in(planner, kBase).data.size(), cells);
      }
    }
  }
}

// ─── Several maps managers ───────────────────────────────────────────────────────────────────

TEST_F(MapsManagerNodeTest, EachPluginLeavesItsOwnMaps)
{
  NavState state;
  NavState planner = state.view("planner_node");
  MapsManagerNode node(
    with_grids({"static", "other"}).set("other.key", "map.other").set("other.by_pointer", true)
    .set("other.width", 7).set("other.height", 1).arguments());
  node.use_nav_state(state);
  ASSERT_TRUE(start(node));
  run(node, 4);
  EXPECT_EQ(cells_in(planner), 4);
  EXPECT_EQ(grid_in(planner).data.size(), 6u);
  EXPECT_EQ(cells_in(planner, "map.other"), 4);
  EXPECT_EQ(grid_in(planner, "map.other").data.size(), 7u);
  EXPECT_EQ(
    state.keys_of<Grid>(),
    (std::vector<std::string>{kMap, kBase, "map.other", "map.other.base"}));
  EXPECT_EQ(
    state.keys_of<crom::Time>(), (std::vector<std::string>{"map.other_time", kMapTime}));
}

TEST_F(MapsManagerNodeTest, APluginSeesInTheSameCycleWhatTheOneBeforeItLeft)
{
  NavState state;
  NavState planner = state.view("planner_node");
  MapsManagerNode node(
    with_grids({"static", "inflated"}).set("inflated.key", "map.inflated")
    .set("inflated.after", kMap).arguments());
  node.use_nav_state(state);
  ASSERT_TRUE(start(node));
  for (int cycle = 1; cycle <= 5; ++cycle) {
    run(node);
    EXPECT_EQ(cells_in(planner), cycle);
    EXPECT_EQ(cells_in(planner, "map.inflated"), cycle + 1) << "made from the map of this cycle";
    EXPECT_EQ(
      grid_in(planner, "map.inflated").header.stamp, grid_in(planner).header.stamp) << cycle;
  }
}

TEST_F(MapsManagerNodeTest, ThePluginsRunInTheOrderTheyAreNamed)
{
  // The one that reads the map goes first: it works on the map of the cycle before.
  NavState state;
  NavState planner = state.view("planner_node");
  MapsManagerNode node(
    with_grids({"inflated", "static"}).set("inflated.key", "map.inflated")
    .set("inflated.after", kMap).arguments());
  node.use_nav_state(state);
  ASSERT_TRUE(start(node));
  // Its first update finds no map: it fails, and the other one goes on.
  EXPECT_NO_THROW(run(node));
  EXPECT_EQ(cells_in(planner), 1);
  EXPECT_FALSE(planner.has("map.inflated"));
  for (int cycle = 2; cycle <= 5; ++cycle) {
    run(node);
    EXPECT_EQ(cells_in(planner), cycle);
    EXPECT_EQ(cells_in(planner, "map.inflated"), cycle) << "one more than the map before";
  }
}

// ─── A plugin that fails ─────────────────────────────────────────────────────────────────────

TEST_F(MapsManagerNodeTest, APluginThatThrowsAlwaysLeavesNoMap)
{
  NavState state;
  MapsManagerNode node(with_grids({"mine"}).set("mine.fail_from", 1).arguments());
  node.use_nav_state(state);
  ASSERT_TRUE(start(node));
  EXPECT_NO_THROW(run(node, 4));
  EXPECT_FALSE(state.has(kMap));
  EXPECT_FALSE(state.has(kBase));
  EXPECT_FALSE(state.has(kMapTime));
  EXPECT_EQ(state.debug_string(), easynav::testing::dump_of_rates({"mine.rate"}));
  EXPECT_EQ(node.state(), State::Active);
}

TEST_F(MapsManagerNodeTest, WhenAPluginStartsToThrowItsLastMapStays)
{
  for (const bool by_pointer : {false, true}) {
    NavState state;
    NavState planner = state.view("planner_node");
    MapsManagerNode node(
      with_grids({"mine"}).set("mine.fail_from", 4).set("mine.by_pointer", by_pointer)
      .arguments());
    node.use_nav_state(state);
    ASSERT_TRUE(start(node));
    run(node, 2);
    const crom::Time last = run_at(node);
    EXPECT_EQ(cells_in(planner), 3);
    EXPECT_NO_THROW(run(node, 5));
    EXPECT_EQ(cells_in(planner), 3) << by_pointer;
    // Its time says how old it is.
    EXPECT_EQ(planner.get<crom::Time>(kMapTime), last) << by_pointer;
    EXPECT_EQ(node.state(), State::Active);
    // A new plugin, after a configure again, writes on.
    ASSERT_TRUE(stop(node));
    node.param("mine.fail_from", 0).set(0);
    ASSERT_TRUE(start(node));
    run(node);
    EXPECT_EQ(cells_in(planner), 1) << by_pointer;
  }
}

TEST_F(MapsManagerNodeTest, APluginThatThrowsDoesNotStopTheOthers)
{
  for (const bool failing_first : {true, false}) {
    NavState state;
    NavState planner = state.view("planner_node");
    const std::vector<std::string> names = failing_first ?
      std::vector<std::string>{"bad", "good"} : std::vector<std::string>{"good", "bad"};
    MapsManagerNode node(
      with_grids(names).set("bad.key", "map.bad").set("bad.fail_from", 2).arguments());
    node.use_nav_state(state);
    ASSERT_TRUE(start(node));
    EXPECT_NO_THROW(run(node, 6));
    EXPECT_EQ(cells_in(planner), 6) << failing_first;
    EXPECT_EQ(cells_in(planner, "map.bad"), 1) << failing_first;
  }
}

// ─── Who writes the maps ─────────────────────────────────────────────────────────────────────

TEST_F(MapsManagerNodeTest, TheMapsAreWrittenAsTheNodeAndNoOtherPartWritesThem)
{
  NavState state;
  MapsManagerNode node(with_grids({"mine"}).arguments());
  node.use_nav_state(state);
  ASSERT_TRUE(start(node));
  run(node);

  NavState planner = state.view("planner_node");
  Grid mine;
  mine.data.assign(4, 50);
  for (const char * key : {kMap, kBase}) {
    try {
      planner.set(key, mine);
      FAIL() << "another writer was let in: " << key;
    } catch (const std::runtime_error & e) {
      EXPECT_NE(std::string(e.what()).find("'maps_manager_node'"), std::string::npos) << e.what();
    }
    EXPECT_THROW(planner.set(key, std::make_shared<Grid>(mine)), std::runtime_error) << key;
  }
  EXPECT_THROW(planner.set(kMapTime, crom::Time()), std::runtime_error);
  EXPECT_EQ(cells_in(planner), 1);
  run(node);
  EXPECT_EQ(cells_in(planner), 2) << "the node goes on";

  // Both views of the node write them: the same writer.
  EXPECT_NO_THROW(node.nav_state().rt().set(kMap, mine));
  EXPECT_EQ(cells_in(planner), 50);
  // Several plugins write a key as one writer, too.
  NavState same = state.view("maps_manager_node");
  EXPECT_NO_THROW(same.set(kMap, std::make_shared<Grid>(mine)));
}

TEST_F(MapsManagerNodeTest, TwoPluginsMayWriteTheSameKeys)
{
  // As a maps manager and its filters in the official version: the last one is what stays.
  NavState state;
  NavState planner = state.view("planner_node");
  MapsManagerNode node(
    with_grids({"first", "second"}).set("second.by_pointer", true).set("second.after", kMap)
    .arguments());
  node.use_nav_state(state);
  ASSERT_TRUE(start(node));
  EXPECT_NO_THROW(run(node));
  // The view of the node read the map of the first one: the second one works on it.
  EXPECT_EQ(cells_in(planner), 2);
  run(node, 2);
  EXPECT_EQ(cells_in(planner), 4);
  EXPECT_EQ(state.keys_of<Grid>(), (std::vector<std::string>{kMap, kBase}));
}

TEST_F(MapsManagerNodeTest, WhenAnotherPartOwnsTheMapTheNodeGoesOn)
{
  NavState state;
  NavState other = state.view("planner_node");
  Grid theirs;
  theirs.data.assign(3, 77);
  other.set(kMap, theirs);
  MapsManagerNode node(with_grids({"mine"}).arguments());
  node.use_nav_state(state);
  ASSERT_TRUE(start(node));
  // The base of the method reports what the state refuses; the node goes on.
  EXPECT_NO_THROW(run(node, 3));
  EXPECT_EQ(cells_in(other), 77) << "the map of its owner stays";
  EXPECT_EQ(node.state(), State::Active);

  // Opened by the system, both write.
  state.allow_any_writer(kMap);
  run(node);
  EXPECT_EQ(cells_in(other), 4);
  EXPECT_NO_THROW(other.set(kMap, theirs));
  EXPECT_EQ(cells_in(other), 77);
}

TEST_F(MapsManagerNodeTest, AKeyOfAnotherTypeIsNotOverwritten)
{
  NavState state;
  NavState before = state.view("maps_manager_node");
  before.set(kMap, 3.5);
  MapsManagerNode node(with_grids({"mine"}).arguments());
  node.use_nav_state(state);
  ASSERT_TRUE(start(node));
  EXPECT_NO_THROW(run(node, 2));
  before.begin_cycle();
  EXPECT_DOUBLE_EQ(before.get<double>(kMap), 3.5);
  EXPECT_THROW(before.get<Grid>(kMap), std::runtime_error);
  EXPECT_TRUE(state.keys_of<Grid>() == std::vector<std::string>{kBase});
}

// ─── The maps and the reconfiguration ────────────────────────────────────────────────────────

TEST_F(MapsManagerNodeTest, TheMapsOutliveAConfigureAgain)
{
  for (const bool by_pointer : {false, true}) {
    NavState state;
    NavState planner = state.view("planner_node");
    MapsManagerNode node(with_grids({"mine"}).set("mine.by_pointer", by_pointer).arguments());
    node.use_nav_state(state);
    for (int round = 1; round <= 3; ++round) {
      ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure)) << round;
      if (round > 1) {
        EXPECT_EQ(cells_in(planner), round) << "configuring again writes nothing";
      }
      ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Activate)) << round;
      // Each new plugin counts from one.
      run(node, round + 1);
      EXPECT_EQ(cells_in(planner), round + 1) << round;
      const crom::Time time = planner.get<crom::Time>(kMapTime);
      ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Deactivate)) << round;
      EXPECT_EQ(cells_in(planner), round + 1) << "inactive";
      ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Cleanup)) << round;
      // Without plugin the maps are still there, as they were, whatever cycles run.
      ASSERT_TRUE(planner.has(kMap));
      EXPECT_EQ(cells_in(planner), round + 1) << round;
      EXPECT_EQ(cells_in(planner, kBase), 0) << round;
      EXPECT_EQ(planner.get<crom::Time>(kMapTime), time) << round;
    }
  }
}

TEST_F(MapsManagerNodeTest, TheMapsOutliveAConfigureAgainInTheStateOfTheNodeAlone)
{
  MapsManagerNode node(with_grids({"mine"}).arguments());
  ASSERT_TRUE(start(node));
  run(node, 4);
  ASSERT_TRUE(stop(node));
  EXPECT_EQ(cells_in(node.nav_state().rt()), 4);
  ASSERT_TRUE(start(node));
  EXPECT_EQ(cells_in(node.nav_state().rt()), 4);
  run(node);
  EXPECT_EQ(cells_in(node.nav_state().rt()), 1);
}

TEST_F(MapsManagerNodeTest, TheMapsOutliveAConfigurationThatFailsAndTheNode)
{
  NavState state;
  {
    MapsManagerNode node(with_grids({"mine"}).arguments());
    node.use_nav_state(state);
    ASSERT_TRUE(start(node));
    run(node, 3);
    ASSERT_TRUE(stop(node));
    // A plugin that cannot be loaded: nothing is configured, the maps are untouched.
    node.param("mine.plugin", std::string()).set("easynav_maps_manager/NoSuchPlugin");
    EXPECT_FALSE(easynav::make_transition(node, crom::Transition::Configure));
    EXPECT_EQ(cells_in(state), 3);
    node.param("mine.plugin", std::string()).set(kGrid);
    ASSERT_TRUE(start(node));
    run(node, 2);
    EXPECT_EQ(cells_in(state), 2);
    // A fault is a cleanup: the maps stay.
    easynav::make_transition(node, crom::Transition::Shutdown);
    EXPECT_EQ(node.state(), State::Finalized);
    EXPECT_EQ(cells_in(state), 2);
  }
  // The state is of the system: the node gone, the maps are still there.
  ASSERT_TRUE(state.has(kMap));
  EXPECT_EQ(cells_in(state), 2);
  EXPECT_EQ(cells_in(state, kBase), 0);
}

TEST_F(MapsManagerNodeTest, AMapKeptByPointerOutlivesThePluginThatMadeIt)
{
  NavState state;
  NavState planner = state.view("planner_node");
  std::shared_ptr<const Grid> kept;
  {
    MapsManagerNode node(with_grids({"mine"}).set("mine.by_pointer", true).arguments());
    node.use_nav_state(state);
    ASSERT_TRUE(start(node));
    run(node, 2);
    planner.begin_cycle();
    kept = planner.get_ptr<Grid>(kMap);
    ASSERT_TRUE(stop(node));
  }
  ASSERT_NE(kept, nullptr);
  EXPECT_EQ(cells_of(*kept), 2);
  EXPECT_EQ(planner.get_ptr<Grid>(kMap), kept);
}

TEST_F(MapsManagerNodeTest, MapsLeftBeforeAreThereForTheNewPlugin)
{
  NavState state;
  // What the maps manager before this one left, as the same node.
  NavState before = state.view("maps_manager_node");
  Grid base;
  base.data.assign(9, 42);
  before.set(kBase, base);
  MapsManagerNode node(with_grids({"mine"}).arguments());
  node.use_nav_state(state);
  ASSERT_TRUE(start(node));
  run(node, 2);
  EXPECT_EQ(cells_in(before, kBase), 42) << "a map there is kept, as official managers do";
  EXPECT_EQ(grid_in(before, kBase).data.size(), 9u);
  EXPECT_EQ(cells_in(before), 2);
}

TEST_F(MapsManagerNodeTest, TheStateItIsGivenIsTheOneItWorksOn)
{
  NavState first;
  NavState second;
  MapsManagerNode node(with_grids({"mine"}).arguments());
  node.use_nav_state(first);
  ASSERT_TRUE(start(node));
  run(node, 3);
  ASSERT_TRUE(stop(node));

  node.use_nav_state(second);
  EXPECT_FALSE(node.nav_state().main().has(kMap)) << "another state has no maps";
  ASSERT_TRUE(start(node));
  run(node);
  EXPECT_EQ(cells_in(second), 1);
  EXPECT_EQ(cells_in(first), 3) << "the first one is left alone";
  EXPECT_EQ(cells_in(node.nav_state().main()), 1);
}

// ─── What the navigation state shows of the maps ─────────────────────────────────────────────

TEST_F(MapsManagerNodeTest, TheNodeRegistersNoPrinterTheMapsAreShownByTheirType)
{
  // As official: the printers of the maps are of the plugins that know them.
  NavState state;
  MapsManagerNode node(with_grids({"mine"}).arguments());
  node.use_nav_state(state);
  ASSERT_TRUE(start(node));
  run(node);
  const std::string shown = state.debug_string();
  EXPECT_NE(shown.find("map = <crom::nav_msgs::msg::OccupancyGrid>\n"), std::string::npos) <<
    shown;
  EXPECT_NE(shown.find("map.base = <crom::nav_msgs::msg::OccupancyGrid>\n"), std::string::npos) <<
    shown;
  EXPECT_NE(shown.find("map_time = <"), std::string::npos) << shown;
}
