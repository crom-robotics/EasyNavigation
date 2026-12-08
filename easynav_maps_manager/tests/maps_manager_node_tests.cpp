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
#include <memory>
#include <string>
#include <vector>

#include "gtest/gtest.h"

#include "nav_msgs/msg/occupancy_grid.hpp"

#include "easynav_common/testing/Domain.hpp"
#include "easynav_maps_manager/MapsManagerNode.hpp"

using easynav::MapsManagerNode;
using easynav::testing::in_cycles;
using easynav::testing::Parameters;
using State = easynav::NodeBase::State;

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
  EXPECT_EQ(node.get_name(), "maps_manager_node");
  EXPECT_EQ(node.get_state(), State::UNCONFIGURED);
}

TEST_F(MapsManagerNodeTest, WithoutPluginsItConfiguresAndDoesNothing)
{
  MapsManagerNode node(Parameters().arguments());
  EXPECT_TRUE(node.configure());
  EXPECT_TRUE(node.activate());
  crom::Component localizer("localizer_node", "/", Parameters().arguments());
  auto map = localizer.connect<nav_msgs::msg::OccupancyGrid>("/map");
  in_cycles(
    node.component(), [&](crom::Cycle & cycle) {
      node.cycle(cycle);
    }, 3);
  EXPECT_EQ(map.get(), nullptr) << "no map";
}

TEST_F(MapsManagerNodeTest, ThePluginIsLoadedWhenItIsConfigured)
{
  MapsManagerNode node(with_plugin().arguments());
  EXPECT_TRUE(node.configure());
  EXPECT_EQ(node.get_state(), State::INACTIVE);
}

TEST_F(MapsManagerNodeTest, SeveralPluginsRunInEveryCycleEachForItsTime)
{
  // Each dummy takes the time it is told to: a cycle takes the sum.
  MapsManagerNode node(
    Parameters().set("map_types", std::vector<std::string>{"p1", "p2"})
    .set("p1.plugin", "easynav_maps_manager/DummyMapsManager").set("p1.cycle_time_nort", 0.01)
    .set("p2.plugin", "easynav_maps_manager/DummyMapsManager").set("p2.cycle_time_nort",
    0.02).arguments());
  ASSERT_TRUE(node.configure());
  ASSERT_TRUE(node.activate());
  const auto report = in_cycles(
    node.component(), [&](crom::Cycle & cycle) {node.cycle(cycle);}, 2);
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
  EXPECT_FALSE(node.configure());
  EXPECT_EQ(node.get_state(), State::UNCONFIGURED);
}

TEST_F(MapsManagerNodeTest, APluginThatDoesNotExistRefusesTheConfiguration)
{
  for (const char * plugin : {"easynav_maps_manager/NoSuchPlugin", "", "not even a class"}) {
    MapsManagerNode node(with_plugin(plugin).arguments());
    EXPECT_FALSE(node.configure()) << plugin;
    EXPECT_EQ(node.get_state(), State::UNCONFIGURED) << plugin;
    // Nothing is left half loaded: it does nothing, and can be tried again.
    in_cycles(
      node.component(), [&](crom::Cycle & cycle) {
        node.cycle(cycle);
      });
    EXPECT_FALSE(node.configure()) << plugin;
  }
}

TEST_F(MapsManagerNodeTest, ARateThatIsNoneRefusesTheConfiguration)
{
  for (const char * which : {"mine.freq", "mine.rt_freq"}) {
    MapsManagerNode node(with_plugin().set(which, 0.0).arguments());
    EXPECT_FALSE(node.configure()) << which;
  }
}

TEST_F(MapsManagerNodeTest, EveryPathOfItsLifeCanBeRepeated)
{
  MapsManagerNode node(with_plugin().arguments());
  for (int i = 0; i < 3; ++i) {
    ASSERT_TRUE(node.configure()) << "round " << i;
    ASSERT_TRUE(node.activate()) << "round " << i;
    in_cycles(
      node.component(), [&](crom::Cycle & cycle) {
        node.cycle(cycle);
      }, 2);
    ASSERT_TRUE(node.deactivate()) << "round " << i;
    ASSERT_TRUE(node.cleanup()) << "round " << i;
    ASSERT_EQ(node.get_state(), State::UNCONFIGURED) << "round " << i;
  }
  ASSERT_TRUE(node.configure());
  ASSERT_TRUE(node.activate());
  node.shutdown();
  EXPECT_EQ(node.get_state(), State::FINALIZED);
}

TEST_F(MapsManagerNodeTest, ShutdownFromAnyStateEndsIt)
{
  for (int stage = 0; stage < 3; ++stage) {
    MapsManagerNode node(with_plugin().arguments());
    if (stage >= 1) {ASSERT_TRUE(node.configure());}
    if (stage >= 2) {ASSERT_TRUE(node.activate());}
    node.shutdown();
    EXPECT_EQ(node.get_state(), State::FINALIZED) << stage;
    EXPECT_FALSE(node.configure());
    in_cycles(
      node.component(), [&](crom::Cycle & cycle) {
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
  ASSERT_TRUE(node.configure());
  EXPECT_DOUBLE_EQ(node.get_frequency(), 20.0);
}
