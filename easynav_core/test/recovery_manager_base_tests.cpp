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
#include <stdexcept>
#include <string>
#include <vector>

#include "gtest/gtest.h"

#include "geometry_msgs/msg/twist_stamped.hpp"

#include "easynav_common/TFInfo.hpp"
#include "easynav_common/Time.hpp"
#include "easynav_common/testing/Domain.hpp"
#include "easynav_common/testing/LogCapture.hpp"
#include "easynav_common/types/NavState.hpp"
#include "easynav_core/RecoveryManagerBase.hpp"
#include "easynav_core/SystemActions.hpp"
#include "easynav_core/VelocityCommand.hpp"

using easynav::VelocitySource;
using easynav::testing::in_cycles;
namespace vc = easynav::velocity_command;

namespace
{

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

// Configurable recovery manager: throws, commands or calls SystemActions on demand.
class TestRecoveryManager : public easynav::RecoveryManagerBase
{
public:
  enum class Rt {NOTHING, TAKEOVER, OVERRIDE, THROW_STD, THROW_OTHER};

  Rt rt_action {Rt::NOTHING};
  bool throw_in_update {false};
  int updates {0};
  int updates_rt {0};
  std::int64_t last_now_ns {0};

  geometry_msgs::msg::TwistStamped twist(double vx, double wz)
  {
    geometry_msgs::msg::TwistStamped cmd;
    cmd.twist.linear.x = vx;
    cmd.twist.angular.z = wz;
    return cmd;
  }

  using RecoveryManagerBase::abort_mission;
  using RecoveryManagerBase::hold_mission_progress;
  using RecoveryManagerBase::request_shutdown;

protected:
  void update(crom::Cycle & cycle, easynav::NavState &) override
  {
    ++updates;
    last_now_ns = cycle.now_ns();
    if (throw_in_update) {throw std::runtime_error("update failed");}
  }

  bool update_rt(crom::Cycle &, easynav::NavState & nav_state) override
  {
    ++updates_rt;
    switch (rt_action) {
      case Rt::TAKEOVER: command_velocity(nav_state, twist(0.2, 0.1)); return true;
      case Rt::OVERRIDE: override_velocity(nav_state, twist(-0.1, 0.0)); return true;
      case Rt::THROW_STD: throw std::runtime_error("update_rt failed");
      case Rt::THROW_OTHER: throw std::logic_error("update_rt logic failed");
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
    manager_ = std::make_shared<TestRecoveryManager>();
    manager_->initialize(node_, "recovery_manager");
  }

  // One real-time update, in a cycle of the node; what it returned.
  bool update_rt()
  {
    bool commanded = false;
    in_cycles(
      node_, [&](crom::Cycle & cycle) {
        cycle_now_ns_ = cycle.now_ns();
        commanded = manager_->internal_update_rt(cycle, nav_state_);
      });
    return commanded;
  }

  void update()
  {
    in_cycles(node_, [&](crom::Cycle & cycle) {manager_->internal_update(cycle, nav_state_);});
  }

  easynav::testing::Domain domain_;
  crom::Component node_ {"recovery_base_test_node"};
  std::shared_ptr<TestRecoveryManager> manager_;
  easynav::NavState nav_state_;
  std::int64_t cycle_now_ns_ {0};
};

TEST_F(RecoveryManagerBaseTest, NothingProposedByDefault)
{
  EXPECT_FALSE(update_rt());
  EXPECT_EQ(manager_->updates_rt, 1);
  EXPECT_FALSE(vc::peek(nav_state_, VelocitySource::TAKEOVER).has_value());
  EXPECT_FALSE(vc::peek(nav_state_, VelocitySource::OVERRIDE).has_value());
  EXPECT_FALSE(vc::peek(nav_state_, VelocitySource::CONTROLLER).has_value());
}

TEST_F(RecoveryManagerBaseTest, CommandVelocityGoesToTakeover)
{
  manager_->rt_action = TestRecoveryManager::Rt::TAKEOVER;
  EXPECT_TRUE(update_rt());

  auto takeover = vc::take(nav_state_, VelocitySource::TAKEOVER);
  ASSERT_TRUE(takeover.has_value());
  EXPECT_DOUBLE_EQ(takeover->twist.linear.x, 0.2);
  EXPECT_DOUBLE_EQ(takeover->twist.angular.z, 0.1);
  EXPECT_FALSE(vc::peek(nav_state_, VelocitySource::OVERRIDE).has_value());
  EXPECT_FALSE(vc::peek(nav_state_, VelocitySource::CONTROLLER).has_value());
}

TEST_F(RecoveryManagerBaseTest, OverrideVelocityGoesToOverride)
{
  manager_->rt_action = TestRecoveryManager::Rt::OVERRIDE;
  EXPECT_TRUE(update_rt());

  auto override_cmd = vc::take(nav_state_, VelocitySource::OVERRIDE);
  ASSERT_TRUE(override_cmd.has_value());
  EXPECT_DOUBLE_EQ(override_cmd->twist.linear.x, -0.1);
  EXPECT_FALSE(vc::peek(nav_state_, VelocitySource::TAKEOVER).has_value());
}

TEST_F(RecoveryManagerBaseTest, AProposalIsTakenOnce)
{
  manager_->rt_action = TestRecoveryManager::Rt::TAKEOVER;
  EXPECT_TRUE(update_rt());
  EXPECT_TRUE(vc::peek(nav_state_, VelocitySource::TAKEOVER).has_value());
  EXPECT_TRUE(vc::take(nav_state_, VelocitySource::TAKEOVER).has_value());
  EXPECT_FALSE(vc::take(nav_state_, VelocitySource::TAKEOVER).has_value());
  // Proposed again in the next cycle, it is there again.
  EXPECT_TRUE(update_rt());
  EXPECT_TRUE(vc::take(nav_state_, VelocitySource::TAKEOVER).has_value());
}

TEST_F(RecoveryManagerBaseTest, AnExceptionInUpdateRtStopsTheRobot)
{
  easynav::TFInfo frames;
  frames.robot_frame = "base";
  easynav::set_tf_info(frames);
  easynav::testing::LogCapture log;
  manager_->rt_action = TestRecoveryManager::Rt::THROW_STD;
  EXPECT_TRUE(update_rt()) << "failing safe counts as commanding the robot";

  auto stop = vc::take(nav_state_, VelocitySource::OVERRIDE);
  ASSERT_TRUE(stop.has_value());
  EXPECT_EQ(stop->twist, geometry_msgs::msg::Twist());
  EXPECT_EQ(stop->header.frame_id, "base");
  // Stamped with the time of the cycle it happened in.
  EXPECT_EQ(easynav::to_ns(stop->header.stamp), cycle_now_ns_);
  EXPECT_EQ(log.count({"update_rt failed", "failing safe"}, "ERROR"), 1u);
  easynav::set_tf_info(easynav::TFInfo());
}

TEST_F(RecoveryManagerBaseTest, EveryKindOfStdExceptionIsContained)
{
  manager_->rt_action = TestRecoveryManager::Rt::THROW_OTHER;
  EXPECT_NO_THROW(EXPECT_TRUE(update_rt()));
  EXPECT_TRUE(vc::peek(nav_state_, VelocitySource::OVERRIDE).has_value());
  // And the manager keeps being called.
  manager_->rt_action = TestRecoveryManager::Rt::NOTHING;
  EXPECT_FALSE(update_rt());
  EXPECT_EQ(manager_->updates_rt, 2);
}

TEST_F(RecoveryManagerBaseTest, AnExceptionInUpdateDoesNotEscape)
{
  manager_->throw_in_update = true;
  EXPECT_NO_THROW(update());
  EXPECT_NO_THROW(update());
  EXPECT_EQ(manager_->updates, 2);
  EXPECT_FALSE(vc::peek(nav_state_, VelocitySource::OVERRIDE).has_value()) << "nothing to stop";
}

TEST_F(RecoveryManagerBaseTest, TheUpdateSeesTheTimeOfItsCycle)
{
  in_cycles(
    node_, [&](crom::Cycle & cycle) {
      manager_->internal_update(cycle, nav_state_);
      EXPECT_EQ(manager_->last_now_ns, cycle.now_ns());
    }, 3);
  EXPECT_EQ(manager_->updates, 3);
}

TEST_F(RecoveryManagerBaseTest, SystemActionsReachTheSystem)
{
  auto actions = std::make_shared<RecordingSystemActions>();
  manager_->set_system_actions(actions);
  manager_->abort_mission("stuck");
  manager_->hold_mission_progress(true);
  manager_->hold_mission_progress(false);
  manager_->request_shutdown("no map");
  EXPECT_EQ(actions->aborted, std::vector<std::string>{"stuck"});
  EXPECT_EQ(actions->holds, (std::vector<bool>{true, false}));
  EXPECT_EQ(actions->shutdowns, std::vector<std::string>{"no map"});
}

TEST_F(RecoveryManagerBaseTest, WithoutASystemTheActionsOnlyWarn)
{
  easynav::testing::LogCapture log;
  EXPECT_NO_THROW(manager_->abort_mission("stuck"));
  EXPECT_NO_THROW(manager_->hold_mission_progress(true));
  EXPECT_NO_THROW(manager_->request_shutdown("no map"));
  EXPECT_EQ(log.count({"cannot abort the mission (stuck): no system"}), 1u);
  EXPECT_EQ(log.count({"cannot hold the mission progress: no system"}), 1u);
  EXPECT_EQ(log.count({"cannot request a shutdown (no map): no system"}), 1u);
}

TEST_F(RecoveryManagerBaseTest, ASystemThatIsGoneIsNoSystem)
{
  easynav::testing::LogCapture log;
  {
    auto actions = std::make_shared<RecordingSystemActions>();
    manager_->set_system_actions(actions);
  }
  EXPECT_NO_THROW(manager_->abort_mission("late"));
  EXPECT_EQ(log.count({"cannot abort the mission (late): no system"}), 1u);
}
