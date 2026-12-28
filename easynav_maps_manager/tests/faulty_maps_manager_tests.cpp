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
/// \brief FaultyMapsManager: each fault does what it says, alone and in MapsManagerNode.

#include <chrono>
#include <cstdint>
#include <exception>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "gtest/gtest.h"

#include "crom/nav_msgs/msg/occupancy_grid.hpp"

#include "easynav_common/Cycles.hpp"
#include "easynav_common/testing/Domain.hpp"
#include "easynav_common/testing/LogCapture.hpp"
#include "easynav_common/types/NavState.hpp"
#include "easynav_core/testing/Rates.hpp"
#include "easynav_maps_manager/fault_injection/FaultyMapsManager.hpp"
#include "easynav_maps_manager/MapsManagerNode.hpp"
#include "easynav_common/testing/Initialize.hpp"

using namespace std::chrono_literals;
using easynav::MapsManagerNode;
using easynav::NavState;
using easynav::testing::in_cycles;
using easynav::testing::Parameters;
using Grid = crom::nav_msgs::msg::OccupancyGrid;

namespace
{

const char kFaulty[] = "easynav_maps_manager/FaultyMapsManager";
const char kGrid[] = "easynav_maps_manager_tests/GridMapsManager";
const char kThrown[] = "Exception in update() of maps manager [maps]: injected fault";

}  // namespace

// ─── The plugin alone ────────────────────────────────────────────────────────────────────────

class FaultyMapsManagerTest : public ::testing::Test
{
protected:
  easynav::FaultyMapsManager & make(
    const std::string & fault, int fault_after = 0, std::optional<double> hang_time = 0.05)
  {
    maps_.reset();
    Parameters parameters;
    parameters.set("maps.fault", fault).set("maps.fault_after", fault_after);
    if (hang_time) {parameters.set("maps.hang_time", *hang_time);}
    component_ = std::make_unique<crom::Component>(
      "maps_manager_node", "/", parameters.arguments());
    maps_ = std::make_unique<easynav::FaultyMapsManager>();
    easynav::testing::initialize(*maps_, *component_, "maps");
    return *maps_;
  }

  // One update in a cycle of its own; throws what the plugin throws. Returns how long it took.
  std::chrono::steady_clock::duration update()
  {
    std::exception_ptr thrown;
    std::chrono::steady_clock::duration taken {};
    in_cycles(
      *component_, [&](crom::Cycle & cycle) {
        const easynav::CycleInProgress in_progress(cycle);
        nav_state_.begin_cycle();
        const auto start = std::chrono::steady_clock::now();
        try {
          maps_->update(nav_state_);
        } catch (...) {
          thrown = std::current_exception();
        }
        taken = std::chrono::steady_clock::now() - start;
      });
    if (thrown) {std::rethrow_exception(thrown);}
    return taken;
  }

  easynav::testing::Domain domain_;
  NavState state_;
  NavState nav_state_ {state_.view("maps_manager_node")};
  std::unique_ptr<crom::Component> component_;
  std::unique_ptr<easynav::FaultyMapsManager> maps_;
};

// Official.
TEST_F(FaultyMapsManagerTest, UnknownFaultsFailToInitialize)
{
  EXPECT_THROW(make("explode"), std::invalid_argument);
  // Names are exact, and the faults of the planner are not faults of this one.
  for (const char * fault : {"", "Throw", "hang ", "empty_path", "freeze", "nan"}) {
    EXPECT_THROW(make(fault), std::invalid_argument) << fault;
  }
  try {
    make("explode");
    FAIL() << "it did not throw";
  } catch (const std::invalid_argument & e) {
    EXPECT_STREQ(e.what(), "[maps] unknown fault: explode");
  }
}

TEST_F(FaultyMapsManagerTest, EveryKnownFaultInitializes)
{
  for (const char * fault : {"none", "throw", "hang"}) {
    EXPECT_NO_THROW(make(fault)) << fault;
    EXPECT_EQ(maps_->updates(), 0) << fault;
  }
}

TEST_F(FaultyMapsManagerTest, WithoutParametersItHasNoFault)
{
  component_ = std::make_unique<crom::Component>(
    "maps_manager_node", "/", Parameters().arguments());
  maps_ = std::make_unique<easynav::FaultyMapsManager>();
  easynav::testing::initialize(*maps_, *component_, "maps");
  EXPECT_EQ(component_->param("maps.fault", std::string("?")).get(), "none");
  EXPECT_EQ(component_->param("maps.fault_after", std::int64_t{-7}).get(), 0);
  EXPECT_DOUBLE_EQ(component_->param("maps.hang_time", -7.0).get(), 1.0);
  for (int i = 1; i <= 5; ++i) {
    EXPECT_LT(update(), 40ms);
    EXPECT_EQ(maps_->updates(), i);
  }
}

// Official.
TEST_F(FaultyMapsManagerTest, WithoutFaultItDoesNothing)
{
  auto & maps = make("none");
  EXPECT_NO_THROW(update());
  EXPECT_EQ(maps.updates(), 1);
}

TEST_F(FaultyMapsManagerTest, ItManagesNoMapWhateverTheFault)
{
  for (const char * fault : {"none", "throw", "hang"}) {
    make(fault, 1);
    for (int i = 0; i < 3; ++i) {
      try {
        update();
      } catch (const std::runtime_error &) {
      }
    }
    EXPECT_EQ(state_.debug_string(), "") << fault;
    EXPECT_FALSE(state_.has("map")) << fault;
  }
}

TEST_F(FaultyMapsManagerTest, WithoutFaultFaultAfterChangesNothing)
{
  for (const int fault_after : {-1, 0, 1, 3}) {
    auto & maps = make("none", fault_after);
    for (int i = 1; i <= 6; ++i) {
      EXPECT_NO_THROW(EXPECT_LT(update(), 40ms)) << fault_after;
      EXPECT_EQ(maps.updates(), i);
    }
  }
}

// Official.
TEST_F(FaultyMapsManagerTest, ThrowStartsAfterFaultAfterUpdates)
{
  make("throw", 2);
  EXPECT_NO_THROW(update());
  EXPECT_NO_THROW(update());
  EXPECT_THROW(update(), std::runtime_error);
}

TEST_F(FaultyMapsManagerTest, ThrowThrowsInEveryUpdateOfTheFaultAndCountsThem)
{
  for (const int fault_after : {-5, 0, 1, 4}) {
    auto & maps = make("throw", fault_after);
    int updates = 0;
    for (int i = 1; i <= fault_after; ++i) {
      EXPECT_NO_THROW(update()) << fault_after << ", update " << i;
      EXPECT_EQ(maps.updates(), ++updates);
    }
    for (int i = 0; i < 4; ++i) {
      try {
        update();
        ADD_FAILURE() << "no throw: " << fault_after << ", update " << i;
      } catch (const std::runtime_error & e) {
        EXPECT_STREQ(e.what(), "injected fault");
      }
      EXPECT_EQ(maps.updates(), ++updates) << "it keeps being called";
    }
  }
}

// Official.
TEST_F(FaultyMapsManagerTest, HangBlocks)
{
  make("hang");
  EXPECT_GE(update(), 50ms);
}

TEST_F(FaultyMapsManagerTest, HangBlocksEveryUpdateOfTheFaultAndNoneBefore)
{
  auto & maps = make("hang", 2, 0.08);
  for (int i = 1; i <= 5; ++i) {
    const auto taken = update();
    if (i <= 2) {
      EXPECT_LT(taken, 40ms) << i;
    } else {
      EXPECT_GE(taken, 80ms) << i;
      EXPECT_LT(taken, 1s) << i;
    }
    EXPECT_EQ(maps.updates(), i);
  }
}

TEST_F(FaultyMapsManagerTest, AHangTimeOfZeroOrLessDoesNotBlock)
{
  for (const double hang_time : {0.0, -1.0}) {
    make("hang", 0, hang_time);
    EXPECT_LT(update(), 40ms) << hang_time;
  }
}

TEST_F(FaultyMapsManagerTest, ByDefaultHangBlocksOneSecond)
{
  make("hang", 0, std::nullopt);
  const auto taken = update();
  EXPECT_GE(taken, 1s);
  EXPECT_LT(taken, 2s);
}

TEST_F(FaultyMapsManagerTest, InitializingAgainStartsTheCountAgain)
{
  auto & maps = make("throw", 2);
  EXPECT_NO_THROW(update());
  EXPECT_NO_THROW(update());
  EXPECT_THROW(update(), std::runtime_error);
  EXPECT_EQ(maps.updates(), 3);
  easynav::testing::initialize(maps, *component_, "maps");
  EXPECT_EQ(maps.updates(), 0);
  EXPECT_NO_THROW(update());
  EXPECT_NO_THROW(update());
  EXPECT_THROW(update(), std::runtime_error);
}

TEST_F(FaultyMapsManagerTest, AFaultOnceStartedNeverEnds)
{
  auto & maps = make("throw", 1);
  EXPECT_NO_THROW(update());
  for (int i = 0; i < 200; ++i) {
    EXPECT_THROW(update(), std::runtime_error);
  }
  EXPECT_EQ(maps.updates(), 201);
}

// ─── In its node ─────────────────────────────────────────────────────────────────────────────

class FaultyMapsManagerNodeTest : public ::testing::Test
{
protected:
  // A node with the faulty plugin "maps" and, after or before it, the grid of the tests.
  static Parameters with_fault(
    const std::string & fault, int fault_after = 0,
    const std::vector<std::string> & plugins = {"maps"})
  {
    Parameters parameters;
    parameters.set("map_types", plugins).set("maps.plugin", kFaulty).set("maps.fault", fault)
    .set("maps.fault_after", fault_after).set("maps.hang_time", 0.05)
    .set("grid.plugin", kGrid);
    return parameters;
  }

  void make(const Parameters & parameters)
  {
    node_.reset();
    state_ = NavState();
    planner_ = state_.view("planner_node");
    node_ = std::make_unique<MapsManagerNode>(parameters.arguments());
    node_->use_nav_state(state_);
    ASSERT_TRUE(easynav::make_transition(*node_, crom::Transition::Configure));
    ASSERT_TRUE(easynav::make_transition(*node_, crom::Transition::Activate));
  }

  crom::RunReport run(std::uint64_t times = 1)
  {
    return in_cycles(*node_, [&](crom::Cycle & cycle) {node_->cycle(cycle);}, times);
  }

  // The cells of the grid of the tests: the number of its update. -1 without a map.
  int cells()
  {
    planner_.begin_cycle();
    if (!planner_.has("map")) {return -1;}
    const Grid & grid = planner_.get<Grid>("map");
    return grid.data.empty() ? -1 : grid.data.front();
  }

  easynav::testing::Domain domain_;
  NavState state_;
  NavState planner_ {state_.view("planner_node")};
  std::unique_ptr<MapsManagerNode> node_;
};

// The first test whose plugin throws in a node: the error is said at most once a second.
TEST_F(FaultyMapsManagerNodeTest, AThrowIsContainedByTheBaseAndSaid)
{
  make(with_fault("throw", 2));
  {
    easynav::testing::LogCapture log;
    EXPECT_NO_THROW(run(2));
    EXPECT_EQ(log.count({"injected fault"}, ""), 0u) << "no fault yet";
    const auto report = run(4);
    EXPECT_EQ(report.steps, 4u);
    EXPECT_EQ(log.count({kThrown}, "ERROR"), 1u);
  }
  EXPECT_EQ(node_->state(), crom::State::Active) << "a faulty plugin does not bring the node down";
  EXPECT_EQ(state_.debug_string(), easynav::testing::dump_of_rates({"maps"}));
}

TEST_F(FaultyMapsManagerNodeTest, ItIsAPluginOfThePackage)
{
  make(with_fault("none"));
  const auto report = run(5);
  EXPECT_EQ(report.steps, 5u);
  EXPECT_LT(report.max_step, 40ms);
  EXPECT_FALSE(state_.has("map")) << "it manages no map";
  EXPECT_EQ(state_.debug_string(), easynav::testing::dump_of_rates({"maps"}));
}

TEST_F(FaultyMapsManagerNodeTest, AnUnknownFaultRefusesTheConfiguration)
{
  for (const char * fault : {"explode", "", "nan"}) {
    MapsManagerNode node(with_fault(fault).arguments());
    EXPECT_FALSE(easynav::make_transition(node, crom::Transition::Configure)) << fault;
    EXPECT_EQ(node.state(), crom::State::Unconfigured) << fault;
  }
}

TEST_F(FaultyMapsManagerNodeTest, AnUnknownFaultOfOnePluginLeavesNoOtherLoaded)
{
  MapsManagerNode node(with_fault("explode", 0, {"grid", "maps"}).arguments());
  NavState state;
  node.use_nav_state(state);
  EXPECT_FALSE(easynav::make_transition(node, crom::Transition::Configure));
  in_cycles(node, [&](crom::Cycle & cycle) {node.cycle(cycle);}, 2);
  EXPECT_FALSE(state.has("map"));
}

TEST_F(FaultyMapsManagerNodeTest, ThrowFromTheStartAndTheNodeGoesOn)
{
  for (const int fault_after : {0, -3}) {
    make(with_fault("throw", fault_after));
    const auto report = run(5);
    EXPECT_EQ(report.steps, 5u) << fault_after;
    EXPECT_EQ(node_->state(), crom::State::Active);
    EXPECT_EQ(state_.debug_string(), easynav::testing::dump_of_rates({"maps"}));
  }
}

TEST_F(FaultyMapsManagerNodeTest, AThrowDoesNotStopTheOtherMapsManagers)
{
  for (const bool faulty_first : {true, false}) {
    for (const int fault_after : {0, 1, 3}) {
      const std::vector<std::string> plugins = faulty_first ?
        std::vector<std::string>{"maps", "grid"} : std::vector<std::string>{"grid", "maps"};
      make(with_fault("throw", fault_after, plugins));
      for (int i = 1; i <= fault_after + 4; ++i) {
        EXPECT_NO_THROW(run());
        EXPECT_EQ(cells(), i) << faulty_first << ", " << fault_after;
      }
      EXPECT_EQ(node_->state(), crom::State::Active);
    }
  }
}

TEST_F(FaultyMapsManagerNodeTest, AHangHoldsTheCycleFromTheUpdateAfterFaultAfter)
{
  make(with_fault("hang", 2));
  const auto before = run(2);
  EXPECT_EQ(before.steps, 2u);
  EXPECT_LT(before.max_step, 40ms) << "no fault yet";
  const auto during = run(3);
  EXPECT_EQ(during.steps, 3u) << "every cycle ends";
  EXPECT_GE(during.max_step, 50ms);
  EXPECT_LT(during.max_step, 1s);
  EXPECT_EQ(node_->state(), crom::State::Active);
}

TEST_F(FaultyMapsManagerNodeTest, AHangDelaysTheOtherMapsManagersAndTheyStillRun)
{
  for (const bool faulty_first : {true, false}) {
    const std::vector<std::string> plugins = faulty_first ?
      std::vector<std::string>{"maps", "grid"} : std::vector<std::string>{"grid", "maps"};
    make(with_fault("hang", 1, plugins));
    run();
    EXPECT_EQ(cells(), 1);
    const auto report = run(3);
    EXPECT_EQ(report.steps, 3u) << faulty_first;
    EXPECT_GE(report.max_step, 50ms) << faulty_first;
    EXPECT_LT(report.max_step, 1s) << faulty_first;
    EXPECT_EQ(cells(), 4) << "one map per cycle, late: " << faulty_first;
  }
}

TEST_F(FaultyMapsManagerNodeTest, TwoFaultyPluginsEachWithItsFault)
{
  Parameters parameters;
  parameters.set("map_types", std::vector<std::string>{"thrower", "hanger", "grid"})
  .set("thrower.plugin", kFaulty).set("thrower.fault", "throw").set("thrower.fault_after", 1)
  .set("hanger.plugin", kFaulty).set("hanger.fault", "hang").set("hanger.fault_after", 2)
  .set("hanger.hang_time", 0.06).set("grid.plugin", kGrid);
  make(parameters);
  const auto before = run(2);
  EXPECT_LT(before.max_step, 40ms) << "the one that throws takes no time";
  const auto during = run(2);
  EXPECT_GE(during.max_step, 60ms);
  EXPECT_LT(during.max_step, 1s);
  EXPECT_EQ(cells(), 4);
}

TEST_F(FaultyMapsManagerNodeTest, ConfiguredAgainTheFaultStartsAgainAfterItsUpdates)
{
  make(with_fault("hang", 2));
  for (int round = 0; round < 3; ++round) {
    EXPECT_LT(run(2).max_step, 40ms) << round;
    EXPECT_GE(run(1).max_step, 50ms) << round;
    ASSERT_TRUE(easynav::make_transition(*node_, crom::Transition::Deactivate));
    ASSERT_TRUE(easynav::make_transition(*node_, crom::Transition::Cleanup));
    ASSERT_TRUE(easynav::make_transition(*node_, crom::Transition::Configure));
    ASSERT_TRUE(easynav::make_transition(*node_, crom::Transition::Activate));
  }
}

TEST_F(FaultyMapsManagerNodeTest, TheNodeEndsWellWithAnyFault)
{
  for (const char * fault : {"none", "throw", "hang"}) {
    make(with_fault(fault, 1, {"grid", "maps"}));
    EXPECT_NO_THROW(run(3)) << fault;
    EXPECT_EQ(cells(), 3) << fault;
    EXPECT_EQ(node_->state(), crom::State::Active) << fault;
    EXPECT_TRUE(easynav::make_transition(*node_, crom::Transition::Deactivate)) << fault;
    EXPECT_TRUE(easynav::make_transition(*node_, crom::Transition::Cleanup)) << fault;
    EXPECT_EQ(cells(), 3) << "the maps stay in the navigation state: " << fault;
    easynav::make_transition(*node_, crom::Transition::Shutdown);
    EXPECT_EQ(node_->state(), crom::State::Finalized) << fault;
  }
}
