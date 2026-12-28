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

#include <cstdint>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <variant>
#include <vector>

#include "gtest/gtest.h"

#include "crom/geometry_msgs/msg/twist_stamped.hpp"

#include "easynav_common/TFInfo.hpp"
#include "easynav_common/Time.hpp"
#include "easynav_common/testing/Domain.hpp"
#include "easynav_common/testing/LogCapture.hpp"
#include "easynav_common/types/NavState.hpp"
#include "easynav_core/SystemActions.hpp"
#include "easynav_core/VelocityCommand.hpp"
#include "easynav_recovery/DummyRecoveryManager.hpp"
#include "easynav_recovery/RecoveryManagerNode.hpp"

namespace vc = easynav::velocity_command;
using easynav::NavState;
using easynav::RecoveryManagerNode;
using easynav::VelocityProposal;
using easynav::VelocitySource;
using easynav::testing::in_cycles;
using easynav::testing::Parameters;
using State = crom::State;
using TwistStamped = crom::geometry_msgs::msg::TwistStamped;

namespace
{

const char kTakeover[] = "cmd_vel.proposal.takeover";
const char kOverride[] = "cmd_vel.proposal.override";
const char kUpdates[] = "recovery_tests.updates";
const char kActive[] = "recovery_tests.active";
const char kInput[] = "recovery_tests.input";
const char kScripted[] = "easynav_recovery_tests/ScriptedRecoveryManager";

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
  bool request_reconfigure(
    const std::vector<easynav::ParameterChange> & changes, const std::string & reason) override
  {
    reconfigures.push_back(changes);
    reasons.push_back(reason);
    return accept;
  }
  bool request_restore_parameters(const std::string & reason) override
  {
    ++restores;
    reasons.push_back(reason);
    return accept;
  }
  std::vector<std::string> get_reconfigured_parameters() const override {return reconfigured;}

  bool accept {true};
  std::vector<std::string> aborted;
  std::vector<std::string> shutdowns;
  std::vector<bool> holds;
  std::vector<std::vector<easynav::ParameterChange>> reconfigures;
  std::vector<std::string> reasons;
  std::vector<std::string> reconfigured;
  int restores {0};
};

// Running cycles makes a component active: the tests run them only between these two.
bool start(RecoveryManagerNode & node)
{
  return easynav::make_transition(node, crom::Transition::Configure) &&
         easynav::make_transition(node, crom::Transition::Activate);
}

bool stop(RecoveryManagerNode & node)
{
  return easynav::make_transition(node, crom::Transition::Deactivate) &&
         easynav::make_transition(node, crom::Transition::Cleanup);
}

// Real-time cycles of the node; how many of them commanded the robot.
std::uint64_t run_rt(RecoveryManagerNode & node, std::uint64_t times = 1)
{
  std::uint64_t commanded = 0;
  in_cycles(node, [&](crom::Cycle & cycle) {commanded += node.cycle_rt(cycle) ? 1 : 0;}, times);
  return commanded;
}

void run_main(RecoveryManagerNode & node, std::uint64_t times = 1)
{
  in_cycles(node, [&](crom::Cycle & cycle) {node.cycle(cycle);}, times);
}

// What a part that starts a cycle now sees of a source, without taking it.
std::optional<TwistStamped> pending(NavState & view, VelocitySource source)
{
  view.begin_cycle();
  return vc::peek(view, source);
}

// What the controller node does with a source in its real-time cycle.
std::optional<TwistStamped> take(NavState & controller, VelocitySource source)
{
  controller.begin_cycle();
  return vc::take(controller, source);
}

template<typename T>
std::optional<T> value_in(NavState & view, const std::string & key)
{
  view.begin_cycle();
  return view.has(key) ? std::optional<T>(view.get<T>(key)) : std::nullopt;
}

}  // namespace

class RecoveryManagerNodeTest : public ::testing::Test
{
protected:
  void SetUp() override {easynav::set_tf_info(easynav::TFInfo());}
  void TearDown() override {easynav::set_tf_info(easynav::TFInfo());}

  // The parameters of a node with the recovery manager of the tests.
  static Parameters scripted(const std::string & rt = "nothing")
  {
    return Parameters().set("recovery_manager.plugin", kScripted).set("recovery_manager.rt", rt);
  }

  // The parameters of a node whose dummy manager is told to ask for a reconfiguration.
  static Parameters asking(int reconfigure_after, int restore_after)
  {
    return Parameters().set("recovery_manager.reconfigure_after", reconfigure_after)
           .set("recovery_manager.restore_after", restore_after)
           .set("recovery_manager.reconfigure_node", "controller_node")
           .set("recovery_manager.reconfigure_parameter", "robot_limits.max_linear_vel")
           .set("recovery_manager.reconfigure_value", 0.1);
  }

  easynav::testing::Domain domain_;
  // The navigation state of a system, and the view of the node that takes the proposals.
  NavState state_;
  NavState controller_ {state_.view("controller_node")};
};

TEST_F(RecoveryManagerNodeTest, ItIsTheComponentRecoveryNode)
{
  RecoveryManagerNode node(Parameters().arguments());
  EXPECT_EQ(node.name(), "recovery_node");
  EXPECT_EQ(node.state(), State::Unconfigured);
  EXPECT_EQ(node.nav_state().main().owner(), "recovery_node");
  EXPECT_EQ(node.nav_state().rt().owner(), "recovery_node");
}

TEST_F(RecoveryManagerNodeTest, LoadsTheDummyRecoveryManagerUnlessConfigured)
{
  RecoveryManagerNode node(Parameters().arguments());
  EXPECT_EQ(node.get_recovery_manager(), nullptr) << "nothing loaded before configure";

  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure));
  ASSERT_NE(dummy_manager(node), nullptr);
  EXPECT_EQ(node.get_recovery_manager()->get_plugin_name(), "recovery_manager");

  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Cleanup));
  EXPECT_EQ(node.get_recovery_manager(), nullptr) << "released on cleanup";
}

TEST_F(RecoveryManagerNodeTest, LoadsTheRecoveryManagerItIsToldTo)
{
  RecoveryManagerNode node(scripted().arguments());
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure));
  ASSERT_NE(node.get_recovery_manager(), nullptr);
  EXPECT_EQ(dummy_manager(node), nullptr);
  EXPECT_EQ(node.get_recovery_manager()->get_plugin_name(), "recovery_manager");
}

TEST_F(RecoveryManagerNodeTest, FailsToConfigureWithAnUnknownRecoveryManager)
{
  for (const char * plugin : {"no_such_pkg/NoSuchRecoveryManager", "", "not a class"}) {
    RecoveryManagerNode node(Parameters().set("recovery_manager.plugin", plugin).arguments());
    node.use_nav_state(state_);
    EXPECT_FALSE(easynav::make_transition(node, crom::Transition::Configure)) << plugin;
    EXPECT_EQ(node.state(), State::Unconfigured) << plugin;
    EXPECT_EQ(node.get_recovery_manager(), nullptr) << plugin;
    // Nothing is left half loaded: it does nothing, and can be tried again.
    EXPECT_EQ(run_rt(node), 0u) << plugin;
    run_main(node);
    EXPECT_FALSE(easynav::make_transition(node, crom::Transition::Configure)) << plugin;
  }
  EXPECT_EQ(state_.debug_string(), "");
}

TEST_F(RecoveryManagerNodeTest, ForwardsCyclesAndActivation)
{
  RecoveryManagerNode node(Parameters().arguments());

  // Without a recovery system, the cycles do nothing.
  in_cycles(
    node, [&](crom::Cycle & cycle) {
      node.cycle(cycle);
      EXPECT_FALSE(node.cycle_rt(cycle));
    });
  // The cycles took its component to active (without its code): back where it was.
  ASSERT_EQ(node.state(), crom::State::Active);
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Deactivate));
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Cleanup));

  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure));
  auto manager = dummy_manager(node);
  ASSERT_NE(manager, nullptr);
  EXPECT_FALSE(manager->is_active());

  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Activate));
  EXPECT_TRUE(manager->is_active());
  in_cycles(
    node, [&](crom::Cycle & cycle) {
      node.cycle(cycle);
      if (cycle.number() == 1) {
        EXPECT_FALSE(node.cycle_rt(cycle)) << "the dummy never commands the robot";
      }
    }, 2);
  EXPECT_EQ(manager->get_update_count(), 2u);
  EXPECT_EQ(manager->get_update_rt_count(), 1u);

  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Deactivate));
  EXPECT_FALSE(manager->is_active());
  // Activated and deactivated again, the same one follows.
  for (int round = 0; round < 3; ++round) {
    ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Activate));
    EXPECT_TRUE(manager->is_active());
    ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Deactivate));
    EXPECT_FALSE(manager->is_active());
  }
  EXPECT_EQ(dummy_manager(node), manager);
}

TEST_F(RecoveryManagerNodeTest, ConfiguredAgainItIsANewInstance)
{
  RecoveryManagerNode node(Parameters().arguments());
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure));
  std::weak_ptr<easynav::RecoveryManagerBase> first = node.get_recovery_manager();
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Cleanup));
  EXPECT_TRUE(first.expired()) << "the old one is gone";
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure));
  ASSERT_NE(dummy_manager(node), nullptr);
  EXPECT_EQ(dummy_manager(node)->get_update_count(), 0u);
}

TEST_F(RecoveryManagerNodeTest, ItsRateIsThatOfTheRecoveryManager)
{
  // The update that is not real-time: the real-time one runs in every real-time cycle.
  RecoveryManagerNode by_default(Parameters().arguments());
  EXPECT_DOUBLE_EQ(by_default.get_frequency(), 10.0);
  RecoveryManagerNode node(Parameters().set("recovery_manager.freq", 1.0).arguments());
  EXPECT_DOUBLE_EQ(node.get_frequency(), 1.0);
  RecoveryManagerNode wrong(Parameters().set("recovery_manager.freq", -1.0).arguments());
  EXPECT_FALSE(easynav::make_transition(wrong,
    crom::Transition::Configure)) << "a rate that is none";
}

TEST_F(RecoveryManagerNodeTest, ReleasingTheRecoveryManagerReleasesTheMissionHold)
{
  auto actions = std::make_shared<RecordingSystemActions>();
  RecoveryManagerNode node(Parameters().arguments());
  node.set_system_actions(actions);

  // Nothing loaded yet: nothing to release.
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure));
  EXPECT_TRUE(actions->holds.empty());

  // A recovery system that goes away cannot release a hold it may have left.
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Cleanup));
  EXPECT_EQ(actions->holds, std::vector<bool>({false}));
  EXPECT_TRUE(actions->aborted.empty());
  EXPECT_TRUE(actions->shutdowns.empty());
  // And so when the node is shut down with a recovery system loaded.
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure));
  easynav::make_transition(node, crom::Transition::Shutdown);
  EXPECT_EQ(actions->holds, std::vector<bool>({false, false}));
}

TEST_F(RecoveryManagerNodeTest, EveryPathOfItsLifeCanBeRepeated)
{
  auto actions = std::make_shared<RecordingSystemActions>();
  RecoveryManagerNode node(scripted("takeover").arguments());
  node.use_nav_state(state_);
  node.set_system_actions(actions);
  for (int round = 0; round < 3; ++round) {
    ASSERT_TRUE(start(node)) << "round " << round;
    EXPECT_EQ(run_rt(node, 2), 2u) << "round " << round;
    run_main(node, 2);
    ASSERT_TRUE(stop(node)) << "round " << round;
    ASSERT_EQ(node.state(), State::Unconfigured) << "round " << round;
    EXPECT_EQ(node.get_recovery_manager(), nullptr);
  }
  EXPECT_EQ(actions->holds, std::vector<bool>({false, false, false}));
  EXPECT_EQ(value_in<std::int64_t>(controller_, kUpdates), 6);
  ASSERT_TRUE(start(node));
  easynav::make_transition(node, crom::Transition::Shutdown);
  EXPECT_EQ(node.state(), State::Finalized);
  EXPECT_EQ(node.get_recovery_manager(), nullptr);
}

TEST_F(RecoveryManagerNodeTest, ShutdownFromAnyStateEndsIt)
{
  for (int stage = 0; stage < 3; ++stage) {
    RecoveryManagerNode node(scripted("override").arguments());
    if (stage >= 1) {ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure));}
    if (stage >= 2) {ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Activate));}
    easynav::make_transition(node, crom::Transition::Shutdown);
    EXPECT_EQ(node.state(), State::Finalized) << stage;
    EXPECT_EQ(node.get_recovery_manager(), nullptr) << stage;
    EXPECT_FALSE(easynav::make_transition(node, crom::Transition::Configure));
    EXPECT_EQ(run_rt(node), 0u) << stage;
    run_main(node);
    EXPECT_FALSE(node.nav_state().rt().has(kOverride)) << stage;
  }
}

// ─── Official cases of the node with the navigation state ───────────────────────────────────

// Official ForwardsCyclesAndActivation: "without a recovery system, the cycles do nothing".
TEST_F(RecoveryManagerNodeTest, CyclesWithoutRecoveryManagerLeaveTheNavStateAsItWas)
{
  RecoveryManagerNode node(Parameters().arguments());
  node.use_nav_state(state_);
  EXPECT_EQ(run_rt(node, 3), 0u);
  EXPECT_NO_THROW(run_main(node, 3));
  EXPECT_EQ(state_.debug_string(), "");
  EXPECT_FALSE(pending(controller_, VelocitySource::TAKEOVER).has_value());
  EXPECT_FALSE(pending(controller_, VelocitySource::OVERRIDE).has_value());
}

// Official ForwardsCyclesAndActivation: the dummy manager is cycled on the navigation state.
TEST_F(RecoveryManagerNodeTest, TheDummyRecoveryManagerLeavesTheNavStateAsItWas)
{
  NavState localizer = state_.view("localizer_node");
  localizer.set("robot_pose", 7);
  RecoveryManagerNode node(Parameters().arguments());
  node.use_nav_state(state_);
  ASSERT_TRUE(start(node));
  const std::string before = state_.debug_string();
  EXPECT_EQ(run_rt(node, 4), 0u) << "the dummy never commands the robot";
  run_main(node, 4);
  EXPECT_EQ(dummy_manager(node)->get_update_rt_count(), 4u);
  EXPECT_EQ(dummy_manager(node)->get_update_count(), 4u);
  EXPECT_EQ(state_.debug_string(), before);
  EXPECT_FALSE(controller_.has(kTakeover));
  EXPECT_FALSE(controller_.has(kOverride));
  EXPECT_EQ(value_in<int>(controller_, "robot_pose"), 7);
}

// ─── The navigation state of the node ───────────────────────────────────────────────────────

TEST_F(RecoveryManagerNodeTest, AloneItHasANavStateOfItsOwn)
{
  RecoveryManagerNode node(scripted("takeover").arguments());
  ASSERT_TRUE(start(node));
  EXPECT_EQ(run_rt(node, 2), 2u);
  run_main(node, 3);
  // Each cycle of the node sees what the other left.
  EXPECT_TRUE(pending(node.nav_state().main(), VelocitySource::TAKEOVER).has_value());
  EXPECT_EQ(value_in<std::int64_t>(node.nav_state().rt(), kUpdates), 3);
  EXPECT_FALSE(controller_.has(kTakeover)) << "not in the state of somebody else";
  EXPECT_EQ(state_.debug_string(), "");
}

TEST_F(RecoveryManagerNodeTest, TheStateOfTheSystemIsTheOneItWorksOn)
{
  RecoveryManagerNode node(scripted("takeover").arguments());
  RecoveryManagerNode other(scripted("nothing").arguments());
  node.use_nav_state(state_);
  ASSERT_TRUE(start(node));
  ASSERT_TRUE(start(other));
  EXPECT_EQ(run_rt(node), 1u);
  run_main(node, 2);
  EXPECT_TRUE(pending(controller_, VelocitySource::TAKEOVER).has_value());
  EXPECT_EQ(value_in<std::int64_t>(controller_, kUpdates), 2);
  EXPECT_FALSE(other.nav_state().main().has(kUpdates)) << "another node alone: another state";
  // Given the state later (before it is configured again), it works on it from then on.
  ASSERT_TRUE(stop(other));
  other.use_nav_state(state_);
  ASSERT_TRUE(start(other));
  run_main(other, 3);
  EXPECT_EQ(value_in<std::int64_t>(controller_, kUpdates), 5);
}

TEST_F(RecoveryManagerNodeTest, EveryCycleStartsOnTheLatestValuesEvenWithoutARecoveryManager)
{
  NavState goals = state_.view("goal_manager");
  goals.set(kInput, 1.0);
  RecoveryManagerNode node(Parameters().arguments());
  node.use_nav_state(state_);
  NavState & main = node.nav_state().main();
  NavState & rt = node.nav_state().rt();
  EXPECT_DOUBLE_EQ(main.get<double>(kInput), 1.0);
  EXPECT_DOUBLE_EQ(rt.get<double>(kInput), 1.0);

  goals.set(kInput, 2.0);
  EXPECT_DOUBLE_EQ(main.get<double>(kInput), 1.0) << "still, until its cycle starts";
  EXPECT_DOUBLE_EQ(rt.get<double>(kInput), 1.0) << "still, until its cycle starts";
  run_main(node);
  EXPECT_DOUBLE_EQ(main.get<double>(kInput), 2.0);
  EXPECT_DOUBLE_EQ(rt.get<double>(kInput), 1.0) << "each cycle has its view";
  run_rt(node);
  EXPECT_DOUBLE_EQ(rt.get<double>(kInput), 2.0);

  // One begin per cycle: three cycles, and the view is at the value of the last one.
  in_cycles(
    node, [&](crom::Cycle & cycle) {
      goals.set(kInput, 10.0 + static_cast<double>(cycle.number()));
      node.cycle_rt(cycle);
      EXPECT_DOUBLE_EQ(rt.get<double>(kInput), 10.0 + static_cast<double>(cycle.number()));
    }, 3);
}

TEST_F(RecoveryManagerNodeTest, TheRecoveryManagerReadsWhatTheRestLeftInEachCycle)
{
  NavState goals = state_.view("goal_manager");
  RecoveryManagerNode node(scripted("takeover").arguments());
  node.use_nav_state(state_);
  ASSERT_TRUE(start(node));
  run_rt(node);
  EXPECT_DOUBLE_EQ(pending(controller_, VelocitySource::TAKEOVER)->twist.linear.y, 0.0);
  for (const double input : {3.0, -4.5, 0.0, 1e9}) {
    goals.set(kInput, input);
    run_rt(node);
    EXPECT_DOUBLE_EQ(pending(controller_, VelocitySource::TAKEOVER)->twist.linear.y, input);
  }
}

// ─── Velocity proposals: "cmd_vel.proposal.takeover" and "cmd_vel.proposal.override" ────────

TEST_F(RecoveryManagerNodeTest, ATakeoverFromUpdateRtReachesTheNavState)
{
  easynav::TFInfo frames;
  frames.robot_frame = "base";
  easynav::set_tf_info(frames);
  RecoveryManagerNode node(scripted("takeover").set("recovery_manager.vx", 0.25).arguments());
  node.use_nav_state(state_);
  ASSERT_TRUE(start(node));
  EXPECT_FALSE(pending(controller_, VelocitySource::TAKEOVER).has_value());

  crom::Time now;
  in_cycles(
    node, [&](crom::Cycle & cycle) {
      now = cycle.now();
      EXPECT_TRUE(node.cycle_rt(cycle)) << "it commanded the robot";
    });
  const auto cmd = pending(controller_, VelocitySource::TAKEOVER);
  ASSERT_TRUE(cmd.has_value());
  EXPECT_DOUBLE_EQ(cmd->twist.linear.x, 0.25);
  EXPECT_DOUBLE_EQ(cmd->twist.angular.z, 1.0);
  EXPECT_EQ(cmd->header.frame_id, "base");
  EXPECT_EQ(easynav::to_time(cmd->header.stamp), now) << "the time of the cycle";
  EXPECT_FALSE(pending(controller_, VelocitySource::OVERRIDE).has_value());
  EXPECT_FALSE(controller_.has(kOverride)) << "the key of the override was never set";
  EXPECT_FALSE(pending(controller_, VelocitySource::CONTROLLER).has_value());
}

TEST_F(RecoveryManagerNodeTest, AnOverrideFromUpdateRtReachesTheNavState)
{
  RecoveryManagerNode node(scripted("override").set("recovery_manager.vx", -0.1).arguments());
  node.use_nav_state(state_);
  ASSERT_TRUE(start(node));
  EXPECT_EQ(run_rt(node), 1u);
  const auto cmd = pending(controller_, VelocitySource::OVERRIDE);
  ASSERT_TRUE(cmd.has_value());
  EXPECT_DOUBLE_EQ(cmd->twist.linear.x, -0.1);
  EXPECT_FALSE(pending(controller_, VelocitySource::TAKEOVER).has_value());
  EXPECT_FALSE(controller_.has(kTakeover)) << "the key of the takeover was never set";
}

TEST_F(RecoveryManagerNodeTest, BothInOneCycleAreTwoProposals)
{
  RecoveryManagerNode node(scripted("both").arguments());
  node.use_nav_state(state_);
  ASSERT_TRUE(start(node));
  EXPECT_EQ(run_rt(node), 1u);
  EXPECT_TRUE(take(controller_, VelocitySource::TAKEOVER).has_value());
  EXPECT_TRUE(take(controller_, VelocitySource::OVERRIDE).has_value());
  EXPECT_FALSE(take(controller_, VelocitySource::TAKEOVER).has_value());
  EXPECT_FALSE(take(controller_, VelocitySource::OVERRIDE).has_value());
}

TEST_F(RecoveryManagerNodeTest, NothingIsProposedByAManagerThatCommandsNothing)
{
  RecoveryManagerNode node(scripted("nothing").arguments());
  node.use_nav_state(state_);
  ASSERT_TRUE(start(node));
  EXPECT_EQ(run_rt(node, 5), 0u);
  run_main(node, 5);
  EXPECT_FALSE(controller_.has(kTakeover));
  EXPECT_FALSE(controller_.has(kOverride));
  EXPECT_EQ(value_in<std::int64_t>(controller_, kUpdates), 5) << "it did run";
}

TEST_F(RecoveryManagerNodeTest, OnlyTheRealTimeCycleProposes)
{
  RecoveryManagerNode node(scripted("both").arguments());
  node.use_nav_state(state_);
  ASSERT_TRUE(start(node));
  run_main(node, 4);
  EXPECT_FALSE(controller_.has(kTakeover));
  EXPECT_FALSE(controller_.has(kOverride));
}

TEST_F(RecoveryManagerNodeTest, EveryRealTimeCycleIsANewProposalTakenOnce)
{
  RecoveryManagerNode node(scripted("takeover").arguments());
  node.use_nav_state(state_);
  ASSERT_TRUE(start(node));
  std::uint64_t last_number = 0;
  for (int cycle = 1; cycle <= 4; ++cycle) {
    EXPECT_EQ(run_rt(node), 1u);
    controller_.begin_cycle();
    const std::uint64_t number = controller_.get<VelocityProposal>(kTakeover).number;
    EXPECT_GT(number, last_number) << "a proposal of its own number";
    last_number = number;
    const auto cmd = take(controller_, VelocitySource::TAKEOVER);
    ASSERT_TRUE(cmd.has_value());
    EXPECT_DOUBLE_EQ(cmd->twist.angular.z, static_cast<double>(cycle));
    EXPECT_FALSE(take(controller_, VelocitySource::TAKEOVER).has_value()) << "taken once";
  }
  // Proposals nobody took are replaced: the controller gets the latest, once.
  EXPECT_EQ(run_rt(node, 3), 3u);
  const auto latest = take(controller_, VelocitySource::TAKEOVER);
  ASSERT_TRUE(latest.has_value());
  EXPECT_DOUBLE_EQ(latest->twist.angular.z, 7.0);
  EXPECT_FALSE(take(controller_, VelocitySource::TAKEOVER).has_value());
}

TEST_F(RecoveryManagerNodeTest, TheProposalsAreWrittenAsRecoveryNode)
{
  RecoveryManagerNode node(scripted("both").arguments());
  node.use_nav_state(state_);
  ASSERT_TRUE(start(node));
  run_rt(node);
  run_main(node);

  NavState planner = state_.view("planner_node");
  for (const auto source : {VelocitySource::TAKEOVER, VelocitySource::OVERRIDE}) {
    try {
      vc::propose(planner, source, TwistStamped());
      FAIL() << "another writer was let in";
    } catch (const std::runtime_error & e) {
      EXPECT_NE(std::string(e.what()).find("'recovery_node'"), std::string::npos) << e.what();
    }
  }
  // And so what the plugin itself leaves there: it writes as its node.
  EXPECT_THROW(planner.set(kUpdates, std::int64_t{99}), std::runtime_error);
  EXPECT_THROW(planner.set(kActive, false), std::runtime_error);
  EXPECT_EQ(value_in<std::int64_t>(planner, kUpdates), 1);
  // Neither does the node write in the key of the controller, nor take what it proposes.
  EXPECT_FALSE(planner.has("cmd_vel.proposal.controller"));
  EXPECT_FALSE(planner.has(std::string(kTakeover) + ".taken"));
  EXPECT_FALSE(planner.has("cmd_vel"));
  EXPECT_TRUE(pending(planner, VelocitySource::TAKEOVER).has_value());
}

TEST_F(RecoveryManagerNodeTest, WhenAnotherPartOwnsTheTakeoverTheNodeDoesNotConfigure)
{
  // It declares what it proposes when it configures: refused, it says whose it is, and
  // nothing of it runs.
  NavState intruder = state_.view("intruder_node");
  TwistStamped fast;
  fast.twist.linear.x = 9.0;
  vc::propose(intruder, VelocitySource::TAKEOVER, fast);
  RecoveryManagerNode node(scripted("takeover").arguments());
  node.use_nav_state(state_);
  // Its code for configure fails, and says whose the key is.
  std::string why;
  try {
    (void)start(node);
  } catch (const std::runtime_error & e) {
    why = e.what();
  }
  EXPECT_EQ(node.state(), crom::State::Unconfigured);
  EXPECT_NE(why.find("Another writer"), std::string::npos) << why;
  EXPECT_NE(why.find("\"cmd_vel.proposal.takeover\""), std::string::npos) << why;
  EXPECT_NE(why.find("intruder_node"), std::string::npos) << why;
  EXPECT_FALSE(pending(controller_, VelocitySource::OVERRIDE).has_value());
}

// ─── A recovery manager that fails ──────────────────────────────────────────────────────────

TEST_F(RecoveryManagerNodeTest, AManagerThatThrowsInUpdateRtStopsTheRobot)
{
  easynav::TFInfo frames;
  frames.robot_frame = "base";
  easynav::set_tf_info(frames);
  for (const bool late : {false, true}) {
    NavState state;
    NavState controller = state.view("controller_node");
    RecoveryManagerNode node(
      scripted("takeover").set("recovery_manager.fail_rt_every", 1)
      .set("recovery_manager.fail_rt_late", late).arguments());
    node.use_nav_state(state);
    ASSERT_TRUE(start(node));
    easynav::testing::LogCapture log;
    crom::Time now;
    in_cycles(
      node, [&](crom::Cycle & cycle) {
        now = cycle.now();
        bool commanded = false;
        EXPECT_NO_THROW(commanded = node.cycle_rt(cycle));
        EXPECT_TRUE(commanded) << "failing safe counts as commanding the robot";
      });
    const auto stop_cmd = pending(controller, VelocitySource::OVERRIDE);
    ASSERT_TRUE(stop_cmd.has_value()) << late;
    EXPECT_EQ(stop_cmd->twist, crom::geometry_msgs::msg::Twist());
    EXPECT_EQ(stop_cmd->header.frame_id, "base");
    EXPECT_EQ(easynav::to_time(stop_cmd->header.stamp), now) << "the time of the cycle";
    // What it proposed before failing is there too: the override is what wins.
    EXPECT_EQ(pending(controller, VelocitySource::TAKEOVER).has_value(), late);
    EXPECT_LE(log.count({"failing safe (stopping)"}, "ERROR"), 1u);
  }
}

TEST_F(RecoveryManagerNodeTest, AfterAFailingRealTimeCycleItGoesOn)
{
  // Every second update fails: a stop for each failure, its own command for the rest.
  RecoveryManagerNode node(
    scripted("takeover").set("recovery_manager.fail_rt_every", 2).arguments());
  node.use_nav_state(state_);
  ASSERT_TRUE(start(node));
  easynav::testing::LogCapture log;
  for (int cycle = 1; cycle <= 8; ++cycle) {
    const bool fails = cycle % 2 == 0;
    EXPECT_EQ(run_rt(node), 1u) << cycle;
    EXPECT_EQ(take(controller_, VelocitySource::OVERRIDE).has_value(), fails) << cycle;
    const auto own = take(controller_, VelocitySource::TAKEOVER);
    EXPECT_EQ(own.has_value(), !fails) << cycle;
    if (own) {
      EXPECT_DOUBLE_EQ(own->twist.angular.z, static_cast<double>(cycle));
    }
  }
}

TEST_F(RecoveryManagerNodeTest, AManagerThatThrowsInUpdateDoesNotStopTheRobot)
{
  RecoveryManagerNode node(
    scripted("takeover").set("recovery_manager.fail", true).arguments());
  node.use_nav_state(state_);
  ASSERT_TRUE(start(node));
  easynav::testing::LogCapture log;
  EXPECT_NO_THROW(run_main(node, 3));
  EXPECT_FALSE(controller_.has(kUpdates)) << "it failed before leaving anything";
  EXPECT_FALSE(controller_.has(kOverride)) << "a failure that is not real-time stops nothing";
  EXPECT_FALSE(controller_.has(kTakeover));
  // Its real-time update goes on.
  EXPECT_EQ(run_rt(node, 2), 2u);
  EXPECT_TRUE(pending(controller_, VelocitySource::TAKEOVER).has_value());
  EXPECT_FALSE(pending(controller_, VelocitySource::OVERRIDE).has_value());
  EXPECT_LE(log.count({"Exception in update() of recovery manager [recovery_manager]"}, "ERROR"),
    1u);
}

// ─── Activity ───────────────────────────────────────────────────────────────────────────────

TEST_F(RecoveryManagerNodeTest, NothingIsProposedWhileItIsNotActive)
{
  RecoveryManagerNode node(
    scripted("both").set("recovery_manager.only_active", true).arguments());
  node.use_nav_state(state_);

  // Unconfigured: no recovery manager to propose anything.
  EXPECT_EQ(run_rt(node, 3), 0u);
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Deactivate));
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Cleanup));

  // Configured and not activated: the manager was not told EasyNav is active.
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Configure));
  EXPECT_EQ(run_rt(node, 3), 0u);
  run_main(node);
  EXPECT_EQ(value_in<bool>(controller_, kActive), false);
  EXPECT_FALSE(controller_.has(kTakeover));
  EXPECT_FALSE(controller_.has(kOverride));
  // (The cycles took its component to active, without its code.)
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Deactivate));

  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Activate));
  EXPECT_EQ(run_rt(node, 2), 2u);
  run_main(node);
  EXPECT_EQ(value_in<bool>(controller_, kActive), true);
  EXPECT_TRUE(take(controller_, VelocitySource::TAKEOVER).has_value());
  EXPECT_TRUE(take(controller_, VelocitySource::OVERRIDE).has_value());

  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Deactivate));
  EXPECT_EQ(run_rt(node, 3), 0u);
  run_main(node);
  EXPECT_EQ(value_in<bool>(controller_, kActive), false);
  EXPECT_FALSE(pending(controller_, VelocitySource::TAKEOVER).has_value());
  EXPECT_FALSE(pending(controller_, VelocitySource::OVERRIDE).has_value());

  // Released: nothing either, and what was in the state stays.
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Deactivate));
  ASSERT_TRUE(easynav::make_transition(node, crom::Transition::Cleanup));
  EXPECT_EQ(run_rt(node, 3), 0u);
  EXPECT_FALSE(pending(controller_, VelocitySource::TAKEOVER).has_value());
  EXPECT_TRUE(controller_.has(kTakeover));
}

// ─── Configured again ───────────────────────────────────────────────────────────────────────

TEST_F(RecoveryManagerNodeTest, ConfiguredAgainTheNavStateKeepsWhatWasThere)
{
  RecoveryManagerNode node(scripted("takeover").arguments());
  node.use_nav_state(state_);
  ASSERT_TRUE(start(node));
  std::weak_ptr<easynav::RecoveryManagerBase> first = node.get_recovery_manager();
  EXPECT_EQ(run_rt(node, 3), 3u);
  run_main(node, 3);
  EXPECT_EQ(value_in<std::int64_t>(controller_, kUpdates), 3);

  ASSERT_TRUE(stop(node));
  EXPECT_TRUE(first.expired()) << "the old one is gone";
  // What it left is still there, also the command nobody took.
  EXPECT_EQ(value_in<std::int64_t>(controller_, kUpdates), 3);
  const auto left = pending(controller_, VelocitySource::TAKEOVER);
  ASSERT_TRUE(left.has_value());
  EXPECT_DOUBLE_EQ(left->twist.angular.z, 3.0);

  ASSERT_TRUE(start(node));
  ASSERT_NE(node.get_recovery_manager(), nullptr);
  // The new one goes on from what the state has, with the same views and the same writer.
  run_main(node, 2);
  EXPECT_EQ(value_in<std::int64_t>(controller_, kUpdates), 5);
  EXPECT_EQ(run_rt(node), 1u);
  const auto fresh = pending(controller_, VelocitySource::TAKEOVER);
  ASSERT_TRUE(fresh.has_value());
  EXPECT_DOUBLE_EQ(fresh->twist.angular.z, 1.0) << "a new instance counts from the start";
  EXPECT_EQ(node.nav_state().main().owner(), "recovery_node");
}

TEST_F(RecoveryManagerNodeTest, AnErrorReleasesTheRecoveryManagerAndKeepsTheNavState)
{
  auto actions = std::make_shared<RecordingSystemActions>();
  RecoveryManagerNode node(scripted("override").arguments());
  node.use_nav_state(state_);
  node.set_system_actions(actions);
  ASSERT_TRUE(start(node));
  EXPECT_EQ(run_rt(node), 1u);
  run_main(node);
  // The code of the node for the error processing: deactivated and released.
  EXPECT_TRUE(node.on_transition(crom::Transition::Error));
  EXPECT_EQ(node.get_recovery_manager(), nullptr);
  EXPECT_EQ(actions->holds, std::vector<bool>({false}));
  EXPECT_EQ(value_in<std::int64_t>(controller_, kUpdates), 1);
  EXPECT_EQ(value_in<bool>(controller_, kActive), true) << "as its last update left it";
  EXPECT_TRUE(pending(controller_, VelocitySource::OVERRIDE).has_value());
  // Twice is the same as once.
  EXPECT_TRUE(node.on_transition(crom::Transition::Error));
  EXPECT_EQ(actions->holds, std::vector<bool>({false}));
}

// ─── What the recovery manager asks of the system ───────────────────────────────────────────

TEST_F(RecoveryManagerNodeTest, WhatTheRecoveryManagerAsksReachesTheSystem)
{
  struct Case
  {
    const char * ask;
    std::vector<std::string> aborted;
    std::vector<bool> holds;
    std::vector<std::string> shutdowns;
  };
  const std::vector<Case> cases = {
    {"abort", {"scripted abort", "scripted abort"}, {}, {}},
    {"hold", {}, {true, true}, {}},
    {"release", {}, {false, false}, {}},
    {"shutdown", {}, {}, {"scripted shutdown", "scripted shutdown"}},
    {"", {}, {}, {}},
  };
  for (const auto & c : cases) {
    auto actions = std::make_shared<RecordingSystemActions>();
    RecoveryManagerNode node(scripted().set("recovery_manager.ask", c.ask).arguments());
    node.set_system_actions(actions);
    ASSERT_TRUE(start(node)) << c.ask;
    run_main(node, 2);
    EXPECT_EQ(actions->aborted, c.aborted) << c.ask;
    EXPECT_EQ(actions->holds, c.holds) << c.ask;
    EXPECT_EQ(actions->shutdowns, c.shutdowns) << c.ask;
    EXPECT_TRUE(actions->reconfigures.empty()) << c.ask;
    EXPECT_EQ(actions->restores, 0) << c.ask;
    // The real-time update asks nothing.
    run_rt(node, 2);
    EXPECT_EQ(actions->aborted, c.aborted) << c.ask;
  }
}

TEST_F(RecoveryManagerNodeTest, TheSystemActionsCanBeSetAtAnyTime)
{
  auto first = std::make_shared<RecordingSystemActions>();
  auto second = std::make_shared<RecordingSystemActions>();
  RecoveryManagerNode node(scripted().set("recovery_manager.ask", "abort").arguments());
  ASSERT_TRUE(start(node));
  {
    // Without a system: it is told, and nothing breaks.
    easynav::testing::LogCapture log;
    EXPECT_NO_THROW(run_main(node));
    EXPECT_EQ(log.count({"cannot abort the mission (scripted abort): no system"}), 1u);
  }
  // Set with the manager loaded: it reaches it.
  node.set_system_actions(first);
  run_main(node);
  EXPECT_EQ(first->aborted.size(), 1u);
  // Replaced: the new one, only.
  node.set_system_actions(second);
  run_main(node, 2);
  EXPECT_EQ(first->aborted.size(), 1u);
  EXPECT_EQ(second->aborted.size(), 2u);
  // A new instance has them from its first update.
  ASSERT_TRUE(stop(node));
  EXPECT_EQ(second->holds, std::vector<bool>({false}));
  EXPECT_TRUE(first->holds.empty());
  ASSERT_TRUE(start(node));
  run_main(node);
  EXPECT_EQ(second->aborted.size(), 3u);
  // A system that is gone: as without one.
  second.reset();
  easynav::testing::LogCapture log;
  EXPECT_NO_THROW(run_main(node));
  EXPECT_NO_THROW(stop(node));
  EXPECT_EQ(first->aborted.size(), 1u);
}

// ─── The dummy recovery manager told to ask for a reconfiguration ───────────────────────────

TEST_F(RecoveryManagerNodeTest, ByDefaultTheDummyAsksNothing)
{
  auto actions = std::make_shared<RecordingSystemActions>();
  for (const bool changed : {false, true}) {
    actions->reconfigured =
      changed ? std::vector<std::string>{"controller_node/x"} : std::vector<std::string>{};
    for (const int after : {0, -1}) {
      RecoveryManagerNode node(asking(after, after).arguments());
      node.set_system_actions(actions);
      ASSERT_TRUE(start(node));
      run_main(node, 20);
      EXPECT_EQ(dummy_manager(node)->get_update_count(), 20u);
    }
  }
  EXPECT_TRUE(actions->reconfigures.empty());
  EXPECT_EQ(actions->restores, 0);
  EXPECT_TRUE(actions->aborted.empty());
  EXPECT_TRUE(actions->shutdowns.empty());
}

TEST_F(RecoveryManagerNodeTest, TheDummyAsksForTheReconfigurationOnceAfterItsUpdates)
{
  for (const int after : {1, 3, 10}) {
    auto actions = std::make_shared<RecordingSystemActions>();
    RecoveryManagerNode node(asking(after, 0).arguments());
    node.set_system_actions(actions);
    ASSERT_TRUE(start(node));
    if (after > 1) {
      run_main(node, after - 1);
      EXPECT_TRUE(actions->reconfigures.empty()) << "not before update " << after;
    }
    run_main(node);
    ASSERT_EQ(actions->reconfigures.size(), 1u) << after;
    const auto & changes = actions->reconfigures.front();
    ASSERT_EQ(changes.size(), 1u);
    EXPECT_EQ(changes[0].node, "controller_node");
    EXPECT_EQ(changes[0].setting.name(), "robot_limits.max_linear_vel");
    ASSERT_TRUE(std::holds_alternative<double>(changes[0].setting.value()));
    EXPECT_DOUBLE_EQ(std::get<double>(changes[0].setting.value()), 0.1);
    EXPECT_EQ(actions->reasons, std::vector<std::string>{"the dummy recovery manager was told to"});

    run_main(node, 10);
    run_rt(node, 10);
    EXPECT_EQ(actions->reconfigures.size(), 1u) << "asked once";
    EXPECT_EQ(actions->restores, 0);
  }
}

TEST_F(RecoveryManagerNodeTest, ARequestTheSystemRejectsIsNotRepeated)
{
  auto actions = std::make_shared<RecordingSystemActions>();
  actions->accept = false;
  RecoveryManagerNode node(asking(2, 0).arguments());
  node.set_system_actions(actions);
  ASSERT_TRUE(start(node));
  run_main(node, 10);
  EXPECT_EQ(actions->reconfigures.size(), 1u);
}

TEST_F(RecoveryManagerNodeTest, WithoutASystemTheDummyAsksInVainOnce)
{
  RecoveryManagerNode node(asking(1, 0).arguments());
  ASSERT_TRUE(start(node));
  easynav::testing::LogCapture log;
  EXPECT_NO_THROW(run_main(node, 5));
  EXPECT_EQ(
    log.count(
      {"cannot reconfigure EasyNav (the dummy recovery manager was told to): no system"}), 1u);
}

TEST_F(RecoveryManagerNodeTest, TheDummyAsksToRestoreWhatWasChanged)
{
  auto actions = std::make_shared<RecordingSystemActions>();
  actions->reconfigured = {"controller_node/robot_limits.max_linear_vel"};
  // With parameters changed it never asks to change them again, whatever its count.
  RecoveryManagerNode node(asking(1, 4).arguments());
  node.set_system_actions(actions);
  ASSERT_TRUE(start(node));
  run_main(node, 3);
  EXPECT_EQ(actions->restores, 0) << "not before update 4";
  run_main(node);
  EXPECT_EQ(actions->restores, 1);
  EXPECT_EQ(actions->reasons, std::vector<std::string>{"the dummy recovery manager was told to"});
  run_main(node, 10);
  EXPECT_EQ(actions->restores, 1) << "asked once";
  EXPECT_TRUE(actions->reconfigures.empty());
}

TEST_F(RecoveryManagerNodeTest, WhatIsChangedMeanwhileDecidesWhatTheDummyAsks)
{
  auto actions = std::make_shared<RecordingSystemActions>();
  RecoveryManagerNode node(asking(3, 5).arguments());
  node.set_system_actions(actions);
  ASSERT_TRUE(start(node));
  run_main(node, 2);
  // Somebody else changed a parameter before its turn: it asks to restore, at its count.
  actions->reconfigured = {"planner_node/x"};
  run_main(node, 2);
  EXPECT_TRUE(actions->reconfigures.empty());
  EXPECT_EQ(actions->restores, 0);
  run_main(node);
  EXPECT_EQ(actions->restores, 1);
  // Nothing of the restore_after alone, with nothing changed.
  auto quiet = std::make_shared<RecordingSystemActions>();
  RecoveryManagerNode other(asking(0, 1).arguments());
  other.set_system_actions(quiet);
  ASSERT_TRUE(start(other));
  run_main(other, 5);
  EXPECT_EQ(quiet->restores, 0);
  EXPECT_TRUE(quiet->reconfigures.empty());
}

TEST_F(RecoveryManagerNodeTest, EachInstanceOfTheDummyAsksOnceThroughAReconfiguration)
{
  // What the system does with what the dummy asks: it reconfigures, the node with it.
  auto actions = std::make_shared<RecordingSystemActions>();
  RecoveryManagerNode node(asking(2, 3).arguments());
  node.use_nav_state(state_);
  node.set_system_actions(actions);
  ASSERT_TRUE(start(node));
  for (int round = 1; round <= 3; ++round) {
    run_main(node, 2);
    ASSERT_EQ(actions->reconfigures.size(), static_cast<std::size_t>(round));
    EXPECT_EQ(actions->restores, round - 1);
    // The parameters are changed, and EasyNav configured again: a new instance.
    actions->reconfigured = {"controller_node/robot_limits.max_linear_vel"};
    ASSERT_TRUE(stop(node));
    ASSERT_TRUE(start(node));
    EXPECT_EQ(dummy_manager(node)->get_update_count(), 0u);

    run_main(node, 2);
    EXPECT_EQ(actions->restores, round - 1) << "not before update 3";
    run_main(node);
    EXPECT_EQ(actions->restores, round);
    // Restored, and configured again.
    actions->reconfigured.clear();
    ASSERT_TRUE(stop(node));
    ASSERT_TRUE(start(node));
  }
  EXPECT_EQ(actions->reconfigures.size(), 3u);
  // Every release of a recovery manager released the hold on the mission.
  EXPECT_EQ(actions->holds, std::vector<bool>(6, false));
  // The dummy leaves nothing in the navigation state: only what its base declared, its rates,
  // with no value.
  EXPECT_EQ(
    state_.debug_string(),
    "diagnostics = 2 [diagnostics.recovery_manager.rt_rate, diagnostics.recovery_manager.rate]\n");
}
