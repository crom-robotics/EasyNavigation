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

#include <chrono>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "gtest/gtest.h"

#include "crom/geometry_msgs/msg/twist_stamped.hpp"

#include "easynav_common/Cycles.hpp"
#include "easynav_common/NodeNavState.hpp"
#include "easynav_common/TFInfo.hpp"
#include "easynav_common/Time.hpp"
#include "easynav_common/testing/Domain.hpp"
#include "easynav_common/testing/LogCapture.hpp"
#include "easynav_common/types/NavState.hpp"
#include "easynav_core/RecoveryManagerBase.hpp"
#include "easynav_core/SystemActions.hpp"
#include "easynav_core/VelocityCommand.hpp"
#include "easynav_common/testing/Initialize.hpp"

namespace vc = easynav::velocity_command;
using easynav::NavState;
using easynav::VelocitySource;
using easynav::testing::in_cycles;
using TwistStamped = crom::geometry_msgs::msg::TwistStamped;

namespace
{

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

// Only what a system must have: the rest is what SystemActions does by default.
class MinimalSystemActions : public easynav::SystemActions
{
public:
  void abort_mission(const std::string &) override {}
  void request_shutdown(const std::string &) override {}
  void hold_mission_progress(bool) override {}
};

// Configurable recovery manager: throws, commands or calls SystemActions on demand.
class TestRecoveryManager : public easynav::RecoveryManagerBase
{
public:
  enum class Rt {NOTHING, TAKEOVER, OVERRIDE, BOTH, THROW_STD, THROW_OTHER, THROW_AFTER_TAKEOVER};

  Rt rt_action {Rt::NOTHING};
  bool throw_in_update {false};
  int updates {0};
  int updates_rt {0};
  crom::Time last_now, last_now_rt;
  const crom::Cycle * last_cycle {nullptr};
  const crom::Cycle * last_cycle_rt {nullptr};
  // What the update that is not real-time saw of the robot's pose.
  std::optional<int> saw_pose;

  TwistStamped twist(double vx, double wz)
  {
    TwistStamped cmd;
    cmd.twist.linear.x = vx;
    cmd.twist.angular.z = wz;
    return cmd;
  }

  using RecoveryManagerBase::abort_mission;
  using RecoveryManagerBase::get_reconfigured_parameters;
  using RecoveryManagerBase::hold_mission_progress;
  using RecoveryManagerBase::request_reconfigure;
  using RecoveryManagerBase::request_restore_parameters;
  using RecoveryManagerBase::request_shutdown;

protected:
  void update(NavState & nav_state) override
  {
    ++updates;
    last_cycle = &cycle();
    last_now = cycle().now();
    saw_pose = nav_state.has("robot_pose") ?
      std::optional<int>(nav_state.get<int>("robot_pose")) : std::nullopt;
    if (throw_in_update) {throw std::runtime_error("update failed");}
  }

  bool update_rt(NavState & nav_state) override
  {
    ++updates_rt;
    last_cycle_rt = &cycle();
    last_now_rt = cycle().now();
    switch (rt_action) {
      case Rt::TAKEOVER: command_velocity(nav_state, twist(0.2, 0.1)); return true;
      case Rt::OVERRIDE: override_velocity(nav_state, twist(-0.1, 0.0)); return true;
      case Rt::BOTH:
        command_velocity(nav_state, twist(0.2, 0.1));
        override_velocity(nav_state, twist(-0.1, 0.0));
        return true;
      case Rt::THROW_STD: throw std::runtime_error("update_rt failed");
      case Rt::THROW_OTHER: throw std::logic_error("update_rt logic failed");
      case Rt::THROW_AFTER_TAKEOVER:
        command_velocity(nav_state, twist(0.2, 0.1));
        throw std::runtime_error("update_rt failed late");
      default: return false;
    }
  }
};

}  // namespace

class RecoveryManagerBaseTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    easynav::set_tf_info(easynav::TFInfo());
    nav_state_.use(state_);
    manager_ = std::make_shared<TestRecoveryManager>();
    easynav::testing::initialize(*manager_, node_, "recovery_manager");
  }

  void TearDown() override {easynav::set_tf_info(easynav::TFInfo());}

  // One real-time update, in a cycle of the node with the view of that cycle; what it
  // returned.
  bool update_rt()
  {
    bool commanded = false;
    in_cycles(
      node_, [&](crom::Cycle & cycle) {
        cycle_now_ = cycle.now();
        commanded = manager_->internal_update_rt(cycle, nav_state_.begin_rt());
        EXPECT_EQ(manager_->last_cycle_rt, &cycle);
        EXPECT_EQ(manager_->last_now_rt, cycle.now());
        EXPECT_FALSE(easynav::in_cycle());
      });
    return commanded;
  }

  void update()
  {
    in_cycles(
      node_, [&](crom::Cycle & cycle) {
        manager_->internal_update(cycle, nav_state_.begin());
        EXPECT_FALSE(easynav::in_cycle());
      });
  }

  // What the controller node does with a source in its real-time cycle.
  std::optional<TwistStamped> take(VelocitySource source)
  {
    controller_.begin_cycle();
    return vc::take(controller_, source);
  }

  bool pending(VelocitySource source)
  {
    controller_.begin_cycle();
    return vc::peek(controller_, source).has_value();
  }

  easynav::testing::Domain domain_;
  crom::Component node_ {"recovery_base_test_node"};
  std::shared_ptr<TestRecoveryManager> manager_;
  crom::Time cycle_now_;
  // The navigation state, the views of the recovery node, and that of the controller node.
  NavState state_;
  easynav::NodeNavState nav_state_ {"recovery_node"};
  NavState controller_ {state_.view("controller_node")};
};

TEST_F(RecoveryManagerBaseTest, NothingProposedByDefault)
{
  EXPECT_FALSE(update_rt());
  EXPECT_EQ(manager_->updates_rt, 1);
  EXPECT_FALSE(pending(VelocitySource::TAKEOVER));
  EXPECT_FALSE(pending(VelocitySource::OVERRIDE));
  EXPECT_FALSE(pending(VelocitySource::CONTROLLER));
  EXPECT_EQ(state_.debug_string(), "") << "nothing was written at all";
}

TEST_F(RecoveryManagerBaseTest, CommandVelocityGoesToTakeover)
{
  manager_->rt_action = TestRecoveryManager::Rt::TAKEOVER;
  EXPECT_TRUE(update_rt());

  auto takeover = take(VelocitySource::TAKEOVER);
  ASSERT_TRUE(takeover.has_value());
  EXPECT_DOUBLE_EQ(takeover->twist.linear.x, 0.2);
  EXPECT_DOUBLE_EQ(takeover->twist.angular.z, 0.1);
  EXPECT_FALSE(pending(VelocitySource::OVERRIDE));
  EXPECT_FALSE(pending(VelocitySource::CONTROLLER));
  // It is the proposal of the recovery node: nobody else writes there.
  EXPECT_THROW(
    vc::propose(controller_, VelocitySource::TAKEOVER, TwistStamped()), std::runtime_error);
}

TEST_F(RecoveryManagerBaseTest, OverrideVelocityGoesToOverride)
{
  manager_->rt_action = TestRecoveryManager::Rt::OVERRIDE;
  EXPECT_TRUE(update_rt());

  auto override_cmd = take(VelocitySource::OVERRIDE);
  ASSERT_TRUE(override_cmd.has_value());
  EXPECT_DOUBLE_EQ(override_cmd->twist.linear.x, -0.1);
  EXPECT_FALSE(pending(VelocitySource::TAKEOVER));
  EXPECT_FALSE(pending(VelocitySource::CONTROLLER));
}

TEST_F(RecoveryManagerBaseTest, BothInOneCycleAreTwoProposals)
{
  manager_->rt_action = TestRecoveryManager::Rt::BOTH;
  EXPECT_TRUE(update_rt());
  // The controller node picks by priority; here, both are there for it.
  EXPECT_TRUE(pending(VelocitySource::OVERRIDE));
  EXPECT_TRUE(pending(VelocitySource::TAKEOVER));
  EXPECT_DOUBLE_EQ(take(VelocitySource::OVERRIDE)->twist.linear.x, -0.1);
  EXPECT_TRUE(pending(VelocitySource::TAKEOVER)) << "taking one leaves the other";
  EXPECT_DOUBLE_EQ(take(VelocitySource::TAKEOVER)->twist.linear.x, 0.2);
}

TEST_F(RecoveryManagerBaseTest, AProposalIsTakenOnce)
{
  manager_->rt_action = TestRecoveryManager::Rt::TAKEOVER;
  EXPECT_TRUE(update_rt());
  EXPECT_TRUE(pending(VelocitySource::TAKEOVER));
  EXPECT_TRUE(take(VelocitySource::TAKEOVER).has_value());
  EXPECT_FALSE(take(VelocitySource::TAKEOVER).has_value());
  // Proposed again in the next cycle, it is there again.
  EXPECT_TRUE(update_rt());
  EXPECT_TRUE(take(VelocitySource::TAKEOVER).has_value());
  // A cycle in which it commands nothing proposes nothing: the last one is not there again.
  manager_->rt_action = TestRecoveryManager::Rt::NOTHING;
  EXPECT_FALSE(update_rt());
  EXPECT_FALSE(take(VelocitySource::TAKEOVER).has_value());
}

TEST_F(RecoveryManagerBaseTest, AProposalNobodyTookIsReplacedByTheNext)
{
  manager_->rt_action = TestRecoveryManager::Rt::TAKEOVER;
  for (int i = 0; i < 4; ++i) {
    EXPECT_TRUE(update_rt());
  }
  EXPECT_TRUE(take(VelocitySource::TAKEOVER).has_value());
  EXPECT_FALSE(take(VelocitySource::TAKEOVER).has_value()) << "one, not four";
}

TEST_F(RecoveryManagerBaseTest, ThrowingUpdateRtStopsTheRobot)
{
  easynav::TFInfo frames;
  frames.robot_frame = "base";
  easynav::set_tf_info(frames);
  for (const auto action : {TestRecoveryManager::Rt::THROW_STD,
      TestRecoveryManager::Rt::THROW_OTHER, TestRecoveryManager::Rt::THROW_AFTER_TAKEOVER})
  {
    easynav::testing::LogCapture log;
    manager_->rt_action = action;
    bool commanded = false;
    EXPECT_NO_THROW(commanded = update_rt());
    EXPECT_TRUE(commanded) << "failing safe counts as commanding the robot";

    auto stop = take(VelocitySource::OVERRIDE);
    ASSERT_TRUE(stop.has_value());
    EXPECT_EQ(stop->twist, crom::geometry_msgs::msg::Twist());
    EXPECT_EQ(stop->header.frame_id, "base");
    // Stamped with the time of the cycle it happened in.
    EXPECT_EQ(easynav::to_time(stop->header.stamp), cycle_now_);
    EXPECT_LE(log.count({"failing safe (stopping)"}, "ERROR"), 1u);
  }
  // What it proposed before failing is there too: the override is what wins.
  EXPECT_TRUE(pending(VelocitySource::TAKEOVER));
}

TEST_F(RecoveryManagerBaseTest, WhatFailedIsToldWithTheNameOfThePlugin)
{
  // (A message of each kind may have gone out less than a second ago, in another test: they
  // are held back by the clock of the machine, which no test sets.)
  std::this_thread::sleep_for(std::chrono::milliseconds(1100));
  easynav::testing::LogCapture log;
  manager_->rt_action = TestRecoveryManager::Rt::THROW_STD;
  manager_->throw_in_update = true;
  for (int i = 0; i < 3; ++i) {
    EXPECT_TRUE(update_rt());
    update();
  }
  EXPECT_EQ(
    log.count(
      {"Exception in update_rt() of recovery manager [recovery_manager]: update_rt failed",
        "failing safe (stopping)"}, "ERROR"), 1u);
  EXPECT_EQ(
    log.count(
      {"Exception in update() of recovery manager [recovery_manager]: update failed"},
      "ERROR"), 1u);
}

TEST_F(RecoveryManagerBaseTest, RecoversAfterAThrowingCycle)
{
  easynav::testing::LogCapture log;
  manager_->rt_action = TestRecoveryManager::Rt::THROW_STD;
  EXPECT_TRUE(update_rt());
  EXPECT_TRUE(take(VelocitySource::OVERRIDE).has_value());

  manager_->rt_action = TestRecoveryManager::Rt::NOTHING;
  EXPECT_FALSE(update_rt());
  EXPECT_FALSE(pending(VelocitySource::OVERRIDE));
  EXPECT_EQ(manager_->updates_rt, 2);
  // Failing and working in turns: a stop for each failure, nothing for the rest.
  for (int i = 0; i < 6; ++i) {
    const bool fails = i % 2 == 0;
    manager_->rt_action =
      fails ? TestRecoveryManager::Rt::THROW_OTHER : TestRecoveryManager::Rt::NOTHING;
    EXPECT_EQ(update_rt(), fails);
    EXPECT_EQ(take(VelocitySource::OVERRIDE).has_value(), fails);
  }
}

TEST_F(RecoveryManagerBaseTest, ThrowingUpdateDoesNotPropagate)
{
  easynav::testing::LogCapture log;
  manager_->throw_in_update = true;
  EXPECT_NO_THROW(update());
  EXPECT_NO_THROW(update());
  EXPECT_EQ(manager_->updates, 2);
  EXPECT_FALSE(pending(VelocitySource::OVERRIDE)) << "a non-RT failure does not stop the robot";
  manager_->throw_in_update = false;
  EXPECT_NO_THROW(update());
  EXPECT_EQ(manager_->updates, 3);
}

TEST_F(RecoveryManagerBaseTest, TheUpdatesSeeTheTimeOfTheirCycle)
{
  in_cycles(
    node_, [&](crom::Cycle & cycle) {
      manager_->internal_update(cycle, nav_state_.begin());
      EXPECT_EQ(manager_->last_cycle, &cycle);
      EXPECT_EQ(manager_->last_now, cycle.now());
      EXPECT_FALSE(manager_->internal_update_rt(cycle, nav_state_.begin_rt()));
      EXPECT_EQ(manager_->last_cycle_rt, &cycle);
      EXPECT_EQ(manager_->last_now_rt, cycle.now());
      EXPECT_FALSE(easynav::in_cycle());
    }, 3);
  EXPECT_EQ(manager_->updates, 3);
  EXPECT_EQ(manager_->updates_rt, 3);
}

TEST_F(RecoveryManagerBaseTest, TheUpdateReadsWhatTheRestLeftInTheNavigationState)
{
  NavState localizer = state_.view("localizer_node");
  update();
  EXPECT_FALSE(manager_->saw_pose.has_value());
  for (const int pose : {4, 5, 6}) {
    localizer.set("robot_pose", pose);
    update();
    ASSERT_TRUE(manager_->saw_pose.has_value());
    EXPECT_EQ(*manager_->saw_pose, pose);
  }
}

TEST_F(RecoveryManagerBaseTest, AManagerThatWasNotInitializedIsAnError)
{
  TestRecoveryManager fresh;
  in_cycles(
    node_, [&](crom::Cycle & cycle) {
      EXPECT_THROW(fresh.internal_update(cycle, nav_state_.begin()), std::runtime_error);
      EXPECT_THROW(
        (void)fresh.internal_update_rt(cycle, nav_state_.begin_rt()), std::runtime_error);
    }, 2);
  EXPECT_EQ(fresh.updates + fresh.updates_rt, 0);
  EXPECT_FALSE(pending(VelocitySource::OVERRIDE));
}

TEST_F(RecoveryManagerBaseTest, ForwardsSystemActions)
{
  auto actions = std::make_shared<RecordingSystemActions>();
  manager_->set_system_actions(actions);

  manager_->hold_mission_progress(true);
  manager_->abort_mission("lost");
  manager_->hold_mission_progress(false);
  manager_->request_shutdown("broken");
  EXPECT_TRUE(
    manager_->request_reconfigure(
      {{"controller_node", {"robot_limits.max_linear_vel", 0.1}}}, "slow down"));
  EXPECT_TRUE(manager_->request_restore_parameters("done"));

  EXPECT_EQ(actions->holds, std::vector<bool>({true, false}));
  EXPECT_EQ(actions->aborted, std::vector<std::string>({"lost"}));
  EXPECT_EQ(actions->shutdowns, std::vector<std::string>({"broken"}));
  ASSERT_EQ(actions->reconfigures.size(), 1u);
  ASSERT_EQ(actions->reconfigures[0].size(), 1u);
  EXPECT_EQ(actions->reconfigures[0][0].node, "controller_node");
  EXPECT_EQ(actions->restores, 1);
  EXPECT_EQ(actions->reasons, std::vector<std::string>({"slow down", "done"}));
  // What was changed and not restored yet is what the system says.
  EXPECT_TRUE(manager_->get_reconfigured_parameters().empty());
  actions->reconfigured = {"controller_node/robot_limits.max_linear_vel"};
  EXPECT_EQ(manager_->get_reconfigured_parameters(), actions->reconfigured);
}

TEST_F(RecoveryManagerBaseTest, RejectedReconfigurationsAreReported)
{
  auto actions = std::make_shared<RecordingSystemActions>();
  actions->accept = false;
  manager_->set_system_actions(actions);

  EXPECT_FALSE(manager_->request_reconfigure({}, "slow down"));
  EXPECT_FALSE(manager_->request_restore_parameters("done"));
  EXPECT_EQ(actions->reconfigures.size(), 1u);
  EXPECT_EQ(actions->restores, 1);

  actions->accept = true;
  EXPECT_TRUE(manager_->request_reconfigure({}, "slow down"));
  EXPECT_TRUE(manager_->request_restore_parameters("done"));
}

TEST_F(RecoveryManagerBaseTest, ASystemThatCannotReconfigureRejectsEveryRequest)
{
  auto actions = std::make_shared<MinimalSystemActions>();
  manager_->set_system_actions(actions);
  EXPECT_FALSE(
    manager_->request_reconfigure({{"planner_node", {"astar.freq", 2.0}}}, "slow down"));
  EXPECT_FALSE(manager_->request_restore_parameters("done"));
  EXPECT_TRUE(manager_->get_reconfigured_parameters().empty());
}

TEST_F(RecoveryManagerBaseTest, SystemActionsWithoutSystemAreIgnored)
{
  easynav::testing::LogCapture log;
  EXPECT_NO_THROW(manager_->abort_mission("stuck"));
  EXPECT_NO_THROW(manager_->hold_mission_progress(true));
  EXPECT_NO_THROW(manager_->hold_mission_progress(false));
  EXPECT_NO_THROW(manager_->request_shutdown("no map"));
  EXPECT_FALSE(manager_->request_reconfigure({}, "nothing"));
  EXPECT_FALSE(manager_->request_restore_parameters("nothing more"));
  EXPECT_TRUE(manager_->get_reconfigured_parameters().empty());
  EXPECT_EQ(log.count({"cannot abort the mission (stuck): no system"}, "WARN"), 1u);
  EXPECT_EQ(log.count({"cannot hold the mission progress: no system"}, "WARN"), 1u);
  EXPECT_EQ(log.count({"cannot release the mission progress: no system"}, "WARN"), 1u);
  EXPECT_EQ(log.count({"cannot request a shutdown (no map): no system"}, "WARN"), 1u);
  EXPECT_EQ(log.count({"cannot reconfigure EasyNav (nothing): no system"}, "WARN"), 1u);
  EXPECT_EQ(
    log.count({"cannot restore the parameters of EasyNav (nothing more): no system"}, "WARN"),
    1u);
}

TEST_F(RecoveryManagerBaseTest, ASystemThatIsGoneIsNoSystem)
{
  easynav::testing::LogCapture log;
  // The weak reference does not keep it alive.
  auto actions = std::make_shared<RecordingSystemActions>();
  manager_->set_system_actions(actions);
  std::weak_ptr<RecordingSystemActions> weak = actions;
  actions.reset();
  EXPECT_TRUE(weak.expired());
  EXPECT_NO_THROW(manager_->abort_mission("late"));
  EXPECT_NO_THROW(manager_->request_shutdown("broken"));
  EXPECT_FALSE(manager_->request_reconfigure({}, "late"));
  EXPECT_EQ(log.count({"cannot abort the mission (late): no system"}), 1u);
}
