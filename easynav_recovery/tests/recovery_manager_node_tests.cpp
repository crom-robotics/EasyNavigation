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

#include <memory>
#include <string>
#include <vector>

#include "gtest/gtest.h"

#include "easynav_common/testing/Domain.hpp"
#include "easynav_common/types/NavState.hpp"
#include "easynav_core/SystemActions.hpp"
#include "easynav_recovery/DummyRecoveryManager.hpp"
#include "easynav_recovery/RecoveryManagerNode.hpp"

using easynav::RecoveryManagerNode;
using easynav::testing::in_cycles;
using easynav::testing::Parameters;
using State = easynav::NodeBase::State;

namespace
{

std::shared_ptr<easynav::DummyRecoveryManager> dummy_manager(RecoveryManagerNode & node)
{
  return std::dynamic_pointer_cast<easynav::DummyRecoveryManager>(node.get_recovery_manager());
}

// Records what the recovery system asks of the navigation system.
class RecordingSystemActions : public easynav::SystemActions
{
public:
  void abort_mission(const std::string & reason) override {aborted.push_back(reason);}
  void request_shutdown(const std::string & reason) override {shutdowns.push_back(reason);}
  void hold_mission_progress(bool hold) override {holds.push_back(hold);}

  std::vector<std::string> aborted;
  std::vector<std::string> shutdowns;
  std::vector<bool> holds;
};

}  // namespace

class RecoveryManagerNodeTest : public ::testing::Test
{
protected:
  easynav::testing::Domain domain_;
  easynav::NavState nav_state_;
};

TEST_F(RecoveryManagerNodeTest, ItIsTheComponentRecoveryNode)
{
  RecoveryManagerNode node(Parameters().arguments());
  EXPECT_EQ(node.get_name(), "recovery_node");
}

TEST_F(RecoveryManagerNodeTest, LoadsTheDummyRecoveryManagerUnlessConfigured)
{
  RecoveryManagerNode node(Parameters().arguments());
  EXPECT_EQ(node.get_recovery_manager(), nullptr) << "nothing loaded before configure";

  ASSERT_TRUE(node.configure());
  ASSERT_NE(dummy_manager(node), nullptr);
  EXPECT_EQ(node.get_recovery_manager()->get_plugin_name(), "recovery_manager");

  ASSERT_TRUE(node.cleanup());
  EXPECT_EQ(node.get_recovery_manager(), nullptr) << "released on cleanup";
}

TEST_F(RecoveryManagerNodeTest, FailsToConfigureWithAnUnknownRecoveryManager)
{
  for (const char * plugin : {"no_such_pkg/NoSuchRecoveryManager", "", "not a class"}) {
    RecoveryManagerNode node(Parameters().set("recovery_manager.plugin", plugin).arguments());
    EXPECT_FALSE(node.configure()) << plugin;
    EXPECT_EQ(node.get_state(), State::UNCONFIGURED) << plugin;
    EXPECT_EQ(node.get_recovery_manager(), nullptr) << plugin;
  }
}

TEST_F(RecoveryManagerNodeTest, ForwardsCyclesAndActivation)
{
  RecoveryManagerNode node(Parameters().arguments());

  // Without a recovery system, the cycles do nothing.
  in_cycles(
    node.component(), [&](crom::Cycle & cycle) {
      node.cycle(cycle, nav_state_);
      EXPECT_FALSE(node.cycle_rt(cycle, nav_state_));
    });

  ASSERT_TRUE(node.configure());
  auto manager = dummy_manager(node);
  ASSERT_NE(manager, nullptr);
  EXPECT_FALSE(manager->is_active());

  ASSERT_TRUE(node.activate());
  EXPECT_TRUE(manager->is_active());
  in_cycles(
    node.component(), [&](crom::Cycle & cycle) {
      node.cycle(cycle, nav_state_);
      if (cycle.number() == 1) {
        EXPECT_FALSE(node.cycle_rt(cycle, nav_state_)) << "the dummy never commands the robot";
      }
    }, 2);
  EXPECT_EQ(manager->get_update_count(), 2u);
  EXPECT_EQ(manager->get_update_rt_count(), 1u);

  ASSERT_TRUE(node.deactivate());
  EXPECT_FALSE(manager->is_active());
}

TEST_F(RecoveryManagerNodeTest, ConfiguredAgainItIsANewInstance)
{
  RecoveryManagerNode node(Parameters().arguments());
  ASSERT_TRUE(node.configure());
  std::weak_ptr<easynav::RecoveryManagerBase> first = node.get_recovery_manager();
  ASSERT_TRUE(node.cleanup());
  EXPECT_TRUE(first.expired()) << "the old one is gone";
  ASSERT_TRUE(node.configure());
  ASSERT_NE(dummy_manager(node), nullptr);
  EXPECT_EQ(dummy_manager(node)->get_update_count(), 0u);
}

TEST_F(RecoveryManagerNodeTest, ItsRatesAreThoseOfTheRecoveryManager)
{
  RecoveryManagerNode by_default(Parameters().arguments());
  EXPECT_DOUBLE_EQ(by_default.get_rt_frequency(), 10.0);
  EXPECT_DOUBLE_EQ(by_default.get_frequency(), 10.0);
  RecoveryManagerNode node(
    Parameters().set("recovery_manager.rt_freq", 50.0).set("recovery_manager.freq", 1.0)
    .arguments());
  EXPECT_DOUBLE_EQ(node.get_rt_frequency(), 50.0);
  EXPECT_DOUBLE_EQ(node.get_frequency(), 1.0);
  RecoveryManagerNode wrong(Parameters().set("recovery_manager.freq", -1.0).arguments());
  EXPECT_FALSE(wrong.configure()) << "a rate that is none";
}

TEST_F(RecoveryManagerNodeTest, ReleasingTheRecoveryManagerReleasesTheMissionHold)
{
  auto actions = std::make_shared<RecordingSystemActions>();
  RecoveryManagerNode node(Parameters().arguments());
  node.set_system_actions(actions);

  // Nothing loaded yet: nothing to release.
  ASSERT_TRUE(node.configure());
  EXPECT_TRUE(actions->holds.empty());

  // A recovery system that goes away cannot release a hold it may have left.
  ASSERT_TRUE(node.cleanup());
  EXPECT_EQ(actions->holds, std::vector<bool>({false}));
  EXPECT_TRUE(actions->aborted.empty());
  EXPECT_TRUE(actions->shutdowns.empty());
  // And so when the node is shut down with a recovery system loaded.
  ASSERT_TRUE(node.configure());
  node.shutdown();
  EXPECT_EQ(actions->holds, std::vector<bool>({false, false}));
}
