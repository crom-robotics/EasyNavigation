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
/// \brief FaultyLocalizer: each fault does what it says, and LocalizerNode survives them.

#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "gtest/gtest.h"

#include "crom/nav_msgs/msg/odometry.hpp"

#include "easynav_common/Cycles.hpp"
#include "easynav_common/TFInfo.hpp"
#include "easynav_common/testing/Domain.hpp"
#include "easynav_common/Time.hpp"
#include "easynav_common/types/NavState.hpp"
#include "easynav_core/LocalizerMethodBase.hpp"
#include "easynav_localizer/fault_injection/FaultyLocalizer.hpp"
#include "easynav_localizer/LocalizerNode.hpp"
#include "easynav_common/testing/Initialize.hpp"

using namespace std::chrono_literals;
using easynav::LocalizerNode;
using easynav::NavState;
using easynav::testing::in_cycles;
using easynav::testing::Parameters;
using State = crom::State;
using Odometry = crom::nav_msgs::msg::Odometry;

namespace
{

const char kPose[] = "robot_pose";
const char kFaulty[] = "easynav_localizer/FaultyLocalizer";

double yaw_of(const Odometry & pose)
{
  return 2.0 * std::atan2(pose.pose.pose.orientation.z, pose.pose.pose.orientation.w);
}

}  // namespace

// ─── The plugin alone ────────────────────────────────────────────────────────────────────────

class FaultyLocalizerTest : public ::testing::Test
{
protected:
  void SetUp() override {easynav::set_tf_info(easynav::TFInfo());}

  // The parameters of the official tests: at (1, 2), yaw 0.5, a short hang.
  static Parameters options(const std::string & fault, int fault_after = 0)
  {
    return Parameters().set("loc.fault", fault).set("loc.fault_after", fault_after)
           .set("loc.x", 1.0).set("loc.y", 2.0).set("loc.yaw", 0.5).set("loc.hang_time", 0.05);
  }

  std::shared_ptr<easynav::FaultyLocalizer> make(const Parameters & parameters)
  {
    host_ = std::make_unique<crom::Component>("faulty_localizer_test", "/", parameters.arguments());
    auto localizer = std::make_shared<easynav::FaultyLocalizer>();
    easynav::testing::initialize(*localizer, *host_, "loc");
    return localizer;
  }

  std::shared_ptr<easynav::FaultyLocalizer> make(const std::string & fault, int fault_after = 0)
  {
    return make(options(fault, fault_after));
  }

  // One real-time update in a cycle of its own; returns the time of that cycle.
  crom::Time update_rt(easynav::FaultyLocalizer & localizer)
  {
    crom::Time now;
    std::exception_ptr thrown;
    const auto report = in_cycles(
      *host_, [&](crom::Cycle & cycle) {
        const easynav::CycleInProgress in_progress(cycle);
        now = cycle.now();
        try {
          localizer.update_rt(nav_state_);
        } catch (...) {
          thrown = std::current_exception();
        }
      });
    last_step_ = report.max_step;
    if (thrown) {std::rethrow_exception(thrown);}
    return now;
  }

  bool has_pose()
  {
    reader_.begin_cycle();
    return reader_.has(kPose);
  }

  // The pose as a part that starts a cycle now reads it.
  const Odometry & pose()
  {
    reader_.begin_cycle();
    return reader_.get<Odometry>(kPose);
  }

  crom::Time stamp() {return easynav::to_time(pose().header.stamp);}

  easynav::testing::Domain domain_;
  std::unique_ptr<crom::Component> host_;
  NavState nav_state_;
  NavState reader_ {nav_state_.view("test")};
  std::chrono::nanoseconds last_step_ {0};
};

TEST_F(FaultyLocalizerTest, UnknownFaultsFailToInitialize)
{
  EXPECT_THROW(make("explode"), std::invalid_argument);
  // Names are exact: no case folding, no spaces, not empty.
  for (const char * fault : {"", "Throw", "NAN", "none ", "stop_proposing", "max_velocity"}) {
    EXPECT_THROW(make(fault), std::invalid_argument) << "'" << fault << "'";
  }
  try {
    make("explode");
    FAIL() << "it initialized";
  } catch (const std::invalid_argument & e) {
    EXPECT_STREQ(e.what(), "[loc] unknown fault: explode");
  }
}

TEST_F(FaultyLocalizerTest, EveryKnownFaultInitializes)
{
  for (const char * fault :
    {"none", "throw", "hang", "freeze", "stop_publishing", "nan", "jump"})
  {
    EXPECT_NO_THROW(make(fault)) << fault;
  }
}

TEST_F(FaultyLocalizerTest, WithoutFaultItLocalizesAtTheConfiguredPoseStampedNow)
{
  auto localizer = make("none");
  const auto now = update_rt(*localizer);
  EXPECT_DOUBLE_EQ(pose().pose.pose.position.x, 1.0);
  EXPECT_DOUBLE_EQ(pose().pose.pose.position.y, 2.0);
  EXPECT_NEAR(yaw_of(pose()), 0.5, 1e-9);
  EXPECT_EQ(stamp(), now) << "the time of the cycle";
  EXPECT_EQ(pose().header.frame_id, "map");
  EXPECT_EQ(pose().child_frame_id, "base_footprint");
  EXPECT_TRUE(easynav::LocalizerMethodBase::is_valid_pose(pose()));
}

TEST_F(FaultyLocalizerTest, ByDefaultItLocalizesAtTheOriginWithoutFault)
{
  auto localizer = make(Parameters());
  crom::Time now;
  for (int i = 0; i < 20; ++i) {
    ASSERT_NO_THROW(now = update_rt(*localizer)) << i;
    EXPECT_EQ(stamp(), now) << i;
  }
  EXPECT_DOUBLE_EQ(pose().pose.pose.position.x, 0.0);
  EXPECT_DOUBLE_EQ(pose().pose.pose.position.y, 0.0);
  EXPECT_DOUBLE_EQ(pose().pose.pose.orientation.z, 0.0);
  EXPECT_DOUBLE_EQ(pose().pose.pose.orientation.w, 1.0);
  // The defaults of the faults that take one: a second of hang, a metre of jump.
  EXPECT_DOUBLE_EQ(host_->param("loc.hang_time", 0.0).get(), 1.0);
  EXPECT_DOUBLE_EQ(host_->param("loc.jump_distance", 0.0).get(), 1.0);
  EXPECT_EQ(host_->param("loc.fault", std::string()).get(), "none");
  EXPECT_EQ(host_->param("loc.fault_after", std::int64_t{-1}).get(), 0);
}

TEST_F(FaultyLocalizerTest, TheFramesAreTheOnesOfEasyNav)
{
  easynav::TFInfo tf_info;
  tf_info.map_frame = "world_map";
  tf_info.robot_footprint_frame = "feet";
  easynav::set_tf_info(tf_info);
  auto localizer = make("none");
  update_rt(*localizer);
  EXPECT_EQ(pose().header.frame_id, "world_map");
  EXPECT_EQ(pose().child_frame_id, "feet");
  easynav::set_tf_info(easynav::TFInfo());
}

TEST_F(FaultyLocalizerTest, TheFaultStartsAfterFaultAfterUpdates)
{
  auto localizer = make("throw", 3);
  for (int i = 0; i < 3; ++i) {
    EXPECT_NO_THROW(update_rt(*localizer)) << i;
  }
  EXPECT_THROW(update_rt(*localizer), std::runtime_error);
  EXPECT_THROW(update_rt(*localizer), std::runtime_error) << "every update after";
}

TEST_F(FaultyLocalizerTest, TheFaultStartsExactlyAtItsUpdateWhateverTheCount)
{
  for (const int after : {-5, 0, 1, 2, 7}) {
    nav_state_ = NavState();
    reader_ = nav_state_.view("test");
    auto localizer = make("throw", after);
    const int nominal = after < 0 ? 0 : after;
    for (int i = 0; i < nominal; ++i) {
      ASSERT_NO_THROW(update_rt(*localizer)) << after << ": " << i;
    }
    EXPECT_EQ(has_pose(), nominal > 0) << after;
    for (int i = 0; i < 3; ++i) {
      try {
        update_rt(*localizer);
        ADD_FAILURE() << after << ": no fault in update " << nominal + i;
      } catch (const std::runtime_error & e) {
        EXPECT_STREQ(e.what(), "injected fault");
      }
    }
  }
}

TEST_F(FaultyLocalizerTest, ThrowWritesNothingAndKeepsTheLastPose)
{
  auto localizer = make("throw", 1);
  const auto before = update_rt(*localizer);
  EXPECT_THROW(update_rt(*localizer), std::runtime_error);
  EXPECT_THROW(update_rt(*localizer), std::runtime_error);
  EXPECT_EQ(stamp(), before);
  EXPECT_DOUBLE_EQ(pose().pose.pose.position.x, 1.0);
}

TEST_F(FaultyLocalizerTest, HangBlocksAndThenLocalizes)
{
  auto localizer = make("hang");
  const auto start = std::chrono::steady_clock::now();
  const auto now = update_rt(*localizer);
  EXPECT_GE(std::chrono::steady_clock::now() - start, 50ms);
  EXPECT_DOUBLE_EQ(pose().pose.pose.position.x, 1.0);
  EXPECT_EQ(stamp(), now) << "stamped with its cycle, which started before the hang";
}

TEST_F(FaultyLocalizerTest, HangOnlyBlocksOnceTheFaultStartsAndThenEveryUpdate)
{
  auto localizer = make("hang", 2);
  for (int i = 0; i < 2; ++i) {
    update_rt(*localizer);
    EXPECT_LT(last_step_, 40ms) << i;
  }
  for (int i = 0; i < 2; ++i) {
    const auto now = update_rt(*localizer);
    EXPECT_GE(last_step_, 50ms) << i;
    EXPECT_LT(last_step_, 1s) << i;
    EXPECT_EQ(stamp(), now) << i;
  }
}

TEST_F(FaultyLocalizerTest, FreezeKeepsTheOldStamp)
{
  auto localizer = make("freeze", 1);
  const auto first = update_rt(*localizer);
  EXPECT_EQ(stamp(), first);
  EXPECT_GT(update_rt(*localizer), first) << "time goes on";
  update_rt(*localizer);
  EXPECT_EQ(stamp(), first);
  EXPECT_DOUBLE_EQ(pose().pose.pose.position.x, 1.0);
  EXPECT_DOUBLE_EQ(pose().pose.pose.position.y, 2.0);
}

TEST_F(FaultyLocalizerTest, FrozenFromTheStartItWritesAPoseThatIsNoPose)
{
  // Never localized: an unstamped pose without frame nor orientation.
  auto localizer = make("freeze");
  update_rt(*localizer);
  ASSERT_TRUE(has_pose());
  EXPECT_EQ(stamp(), crom::Time());
  EXPECT_EQ(pose().header.frame_id, "");
  EXPECT_FALSE(easynav::LocalizerMethodBase::is_valid_pose(pose()));
}

TEST_F(FaultyLocalizerTest, StopPublishingWritesNothing)
{
  auto localizer = make("stop_publishing");
  update_rt(*localizer);
  EXPECT_FALSE(has_pose());
  for (int i = 0; i < 5; ++i) {
    update_rt(*localizer);
                                                     }
  EXPECT_FALSE(has_pose());
}

TEST_F(FaultyLocalizerTest, StopPublishingLeavesTheLastPoseAsItWas)
{
  auto localizer = make("stop_publishing", 2);
  update_rt(*localizer);
  const auto last = update_rt(*localizer);
  for (int i = 0; i < 5; ++i) {
    EXPECT_NO_THROW(update_rt(*localizer));
                                                                      }
  EXPECT_EQ(stamp(), last);
  EXPECT_DOUBLE_EQ(pose().pose.pose.position.x, 1.0);
}

TEST_F(FaultyLocalizerTest, NanWritesANanPose)
{
  auto localizer = make("nan");
  const auto now = update_rt(*localizer);
  EXPECT_TRUE(std::isnan(pose().pose.pose.position.x));
  EXPECT_TRUE(std::isnan(pose().pose.pose.position.y));
  EXPECT_TRUE(std::isnan(pose().pose.pose.orientation.z));
  EXPECT_TRUE(std::isnan(pose().pose.pose.orientation.w));
  EXPECT_EQ(stamp(), now) << "stamped as a good one";
  EXPECT_EQ(pose().header.frame_id, "map");
  EXPECT_FALSE(easynav::LocalizerMethodBase::is_valid_pose(pose()));
}

TEST_F(FaultyLocalizerTest, NanOnlyOnceTheFaultStarts)
{
  auto localizer = make("nan", 2);
  for (int i = 0; i < 2; ++i) {
    update_rt(*localizer);
    EXPECT_TRUE(easynav::LocalizerMethodBase::is_valid_pose(pose())) << i;
  }
  for (int i = 0; i < 3; ++i) {
    update_rt(*localizer);
    EXPECT_FALSE(easynav::LocalizerMethodBase::is_valid_pose(pose())) << i;
  }
}

TEST_F(FaultyLocalizerTest, JumpMovesThePoseOnceAndStaysThere)
{
  auto localizer = make(options("jump", 1).set("loc.jump_distance", 3.0));
  update_rt(*localizer);
  EXPECT_DOUBLE_EQ(pose().pose.pose.position.x, 1.0);
  update_rt(*localizer);
  EXPECT_DOUBLE_EQ(pose().pose.pose.position.x, 4.0);
  const auto now = update_rt(*localizer);
  EXPECT_DOUBLE_EQ(pose().pose.pose.position.x, 4.0);
  EXPECT_DOUBLE_EQ(pose().pose.pose.position.y, 2.0) << "only along x";
  EXPECT_NEAR(yaw_of(pose()), 0.5, 1e-9);
  EXPECT_EQ(stamp(), now) << "a jumped pose is a fresh, valid one";
  EXPECT_TRUE(easynav::LocalizerMethodBase::is_valid_pose(pose()));
}

TEST_F(FaultyLocalizerTest, JumpDistancesOfAnySignAndSize)
{
  for (const double distance : {-2.5, 0.0, 1e-3, 1e6}) {
    nav_state_ = NavState();
    reader_ = nav_state_.view("test");
    auto localizer = make(options("jump").set("loc.jump_distance", distance));
    update_rt(*localizer);
    EXPECT_DOUBLE_EQ(pose().pose.pose.position.x, 1.0 + distance) << distance;
  }
  // By default, a metre.
  nav_state_ = NavState();
  reader_ = nav_state_.view("test");
  auto localizer = make("jump");
  update_rt(*localizer);
  EXPECT_DOUBLE_EQ(pose().pose.pose.position.x, 2.0);
}

TEST_F(FaultyLocalizerTest, TheUpdateThatIsNotRealTimeDoesNothingAndCountsNothing)
{
  auto localizer = make("throw", 1);
  for (int i = 0; i < 5; ++i) {
    EXPECT_NO_THROW(localizer->update(nav_state_));
                                                                              }
  EXPECT_FALSE(has_pose());
  EXPECT_NO_THROW(update_rt(*localizer)) << "still its first real-time update";
  EXPECT_THROW(update_rt(*localizer), std::runtime_error);
}

TEST_F(FaultyLocalizerTest, InitializingAgainRestartsTheFaultCount)
{
  auto localizer = make("throw", 2);
  update_rt(*localizer);
  update_rt(*localizer);
  EXPECT_THROW(update_rt(*localizer), std::runtime_error);
  easynav::testing::initialize(*localizer, *host_, "loc");
  EXPECT_NO_THROW(update_rt(*localizer));
  EXPECT_NO_THROW(update_rt(*localizer));
  EXPECT_THROW(update_rt(*localizer), std::runtime_error);
}

// ─── In its node: LocalizerNode survives every fault ─────────────────────────────────────────

class FaultyLocalizerNodeTest : public ::testing::Test
{
protected:
  void SetUp() override {easynav::set_tf_info(easynav::TFInfo());}

  static Parameters options(const std::string & fault, int fault_after = 0)
  {
    return Parameters().set("localizer_types", std::vector<std::string>{"loc"})
           .set("loc.plugin", kFaulty).set("loc.fault", fault)
           .set("loc.fault_after", fault_after).set("loc.x", 1.0).set("loc.y", 2.0)
           .set("loc.yaw", 0.5).set("loc.hang_time", 0.05);
  }

  void make_active_node(const Parameters & parameters)
  {
    node_ = std::make_unique<LocalizerNode>(parameters.arguments());
    node_->use_nav_state(state_);
    ASSERT_TRUE(easynav::make_transition(*node_, crom::Transition::Configure));
    ASSERT_TRUE(easynav::make_transition(*node_, crom::Transition::Activate));
    ASSERT_EQ(node_->state(), State::Active);
  }

  // `times` real-time cycles of the node; returns the time of the last one.
  crom::Time cycles(std::uint64_t times = 1)
  {
    crom::Time now;
    const auto report = in_cycles(
      *node_, [&](crom::Cycle & cycle) {
        now = cycle.now();
        node_->cycle_rt(cycle);
      }, times);
    max_step_ = report.max_step;
    return now;
  }

  bool has_pose()
  {
    reader_.begin_cycle();
    return reader_.has(kPose);
  }

  const Odometry & pose()
  {
    reader_.begin_cycle();
    return reader_.get<Odometry>(kPose);
  }

  crom::Time stamp() {return easynav::to_time(pose().header.stamp);}

  easynav::testing::Domain domain_;
  NavState state_;
  NavState reader_ {state_.view("controller_node")};
  std::unique_ptr<LocalizerNode> node_;
  std::chrono::nanoseconds max_step_ {0};
};

TEST_F(FaultyLocalizerNodeTest, ItIsAPluginOfThePackageAndLocalizesAsItsNode)
{
  make_active_node(options("none"));
  const auto now = cycles();
  ASSERT_TRUE(has_pose());
  EXPECT_DOUBLE_EQ(pose().pose.pose.position.x, 1.0);
  EXPECT_DOUBLE_EQ(pose().pose.pose.position.y, 2.0);
  EXPECT_NEAR(yaw_of(pose()), 0.5, 1e-9);
  EXPECT_EQ(stamp(), now);
  const auto later = cycles(50);
  EXPECT_EQ(stamp(), later) << "a fresh pose every cycle";
  // Written as the node: nobody else may.
  NavState other = state_.view("sensors_node");
  EXPECT_THROW(other.set(kPose, Odometry()), std::runtime_error);
}

TEST_F(FaultyLocalizerNodeTest, UnknownFaultFailsToConfigure)
{
  for (const char * fault : {"melt", "", "Throw"}) {
    LocalizerNode node(options(fault).arguments());
    EXPECT_FALSE(easynav::make_transition(node, crom::Transition::Configure)) << fault;
    EXPECT_EQ(node.state(), State::Unconfigured) << fault;
    // Nothing is left half loaded.
    EXPECT_NO_THROW(in_cycles(node, [&](crom::Cycle & cycle) {node.cycle_rt(cycle);}));
    EXPECT_FALSE(node.nav_state().rt().has(kPose));
  }
}

TEST_F(FaultyLocalizerNodeTest, ALocalizerThatThrowsIsContainedAndTheLastPoseAges)
{
  make_active_node(options("throw", 10));
  const auto last_good = cycles(10);
  EXPECT_EQ(stamp(), last_good);
  crom::Time now;
  ASSERT_NO_THROW(now = cycles(30));
  EXPECT_EQ(node_->state(), State::Active);
  EXPECT_EQ(stamp(), last_good) << "nothing written since";
  EXPECT_GE((now - stamp()).seconds(), 0.029) << "its age is there for whoever asks";
  EXPECT_DOUBLE_EQ(pose().pose.pose.position.x, 1.0);
}

TEST_F(FaultyLocalizerNodeTest, ThrowingFromTheFirstUpdateLeavesNoPose)
{
  make_active_node(options("throw"));
  ASSERT_NO_THROW(cycles(20));
  EXPECT_FALSE(has_pose());
  EXPECT_EQ(node_->state(), State::Active);
  // The update that is not real-time goes on too.
  EXPECT_NO_THROW(in_cycles(*node_, [&](crom::Cycle & cycle) {node_->cycle(cycle);}, 3));
}

TEST_F(FaultyLocalizerNodeTest, AHangingLocalizerHoldsItsCycleAndThenLocalizes)
{
  make_active_node(options("hang", 5));
  cycles(5);
  EXPECT_LT(max_step_, 40ms) << "in time before the fault";
  const auto start = std::chrono::steady_clock::now();
  const auto now = cycles(3);
  const auto taken = std::chrono::steady_clock::now() - start;
  EXPECT_GE(max_step_, 50ms);
  EXPECT_GE(taken, 150ms) << "every update hangs";
  EXPECT_LT(taken, 2s);
  EXPECT_EQ(stamp(), now) << "after each hang it localizes: no stale pose";
  EXPECT_EQ(node_->state(), State::Active);
}

TEST_F(FaultyLocalizerNodeTest, AFrozenLocalizerLeavesAPoseThatAges)
{
  make_active_node(options("freeze", 10));
  const auto last_good = cycles(10);
  const auto now = cycles(40);
  EXPECT_EQ(stamp(), last_good);
  EXPECT_GE((now - stamp()).seconds(), 0.039);
  EXPECT_TRUE(easynav::LocalizerMethodBase::is_valid_pose(pose())) << "only its age tells";
  EXPECT_EQ(node_->state(), State::Active);
}

TEST_F(FaultyLocalizerNodeTest, ALocalizerThatStopsPublishingLeavesTheLastPose)
{
  make_active_node(options("stop_publishing", 10));
  const auto last_good = cycles(10);
  cycles(40);
  EXPECT_EQ(stamp(), last_good);
  EXPECT_DOUBLE_EQ(pose().pose.pose.position.y, 2.0);
  EXPECT_EQ(node_->state(), State::Active);
}

TEST_F(FaultyLocalizerNodeTest, ALocalizerThatNeverPublishesLeavesNoPose)
{
  make_active_node(options("stop_publishing"));
  cycles(30);
  EXPECT_FALSE(has_pose());
  EXPECT_EQ(state_.keys_of<Odometry>(), std::vector<std::string>{"robot_pose"})
    << "declared by the node, with no value";
}

TEST_F(FaultyLocalizerNodeTest, ANanPoseIsInTheNavStateForItsReadersToRefuse)
{
  make_active_node(options("nan", 10));
  cycles(10);
  EXPECT_TRUE(easynav::LocalizerMethodBase::is_valid_pose(pose()));
  const auto now = cycles();
  EXPECT_TRUE(std::isnan(pose().pose.pose.position.x));
  EXPECT_FALSE(easynav::LocalizerMethodBase::is_valid_pose(pose()));
  EXPECT_EQ(stamp(), now);
  ASSERT_NO_THROW(cycles(20));
  EXPECT_NO_THROW((void)state_.debug_string()) << "it can be shown";
  EXPECT_EQ(node_->state(), State::Active);
}

TEST_F(FaultyLocalizerNodeTest, AJumpHappensInOneCycleAndStays)
{
  make_active_node(options("jump", 10).set("loc.jump_distance", 3.0));
  cycles(10);
  EXPECT_DOUBLE_EQ(pose().pose.pose.position.x, 1.0);
  cycles();
  EXPECT_DOUBLE_EQ(pose().pose.pose.position.x, 4.0);
  const auto now = cycles(20);
  EXPECT_DOUBLE_EQ(pose().pose.pose.position.x, 4.0);
  EXPECT_EQ(stamp(), now);
}

TEST_F(FaultyLocalizerNodeTest, FaultAfterLetsTheFirstUpdatesThrough)
{
  make_active_node(options("stop_publishing", 1000));
  const auto now = cycles(100);
  EXPECT_EQ(stamp(), now);
}

TEST_F(FaultyLocalizerNodeTest, TheUpdateThatIsNotRealTimeNeverStartsTheFault)
{
  make_active_node(options("jump", 3).set("loc.jump_distance", 3.0));
  in_cycles(*node_, [&](crom::Cycle & cycle) {node_->cycle(cycle);}, 20);
  EXPECT_FALSE(has_pose());
  cycles(3);
  EXPECT_DOUBLE_EQ(pose().pose.pose.position.x, 1.0);
  cycles();
  EXPECT_DOUBLE_EQ(pose().pose.pose.position.x, 4.0);
}

TEST_F(FaultyLocalizerNodeTest, ReconfiguringRestartsTheFaultCount)
{
  make_active_node(options("stop_publishing", 5));
  const auto last_good = cycles(5);
  cycles(10);
  ASSERT_EQ(stamp(), last_good);

  ASSERT_TRUE(easynav::make_transition(*node_, crom::Transition::Deactivate));
  ASSERT_TRUE(easynav::make_transition(*node_, crom::Transition::Cleanup));
  EXPECT_EQ(stamp(), last_good) << "the pose outlives the plugin";
  ASSERT_TRUE(easynav::make_transition(*node_, crom::Transition::Configure));
  ASSERT_TRUE(easynav::make_transition(*node_, crom::Transition::Activate));

  const auto again = cycles(5);
  EXPECT_EQ(stamp(), again) << "it localizes again until the fault comes back";
  cycles(10);
  EXPECT_EQ(stamp(), again);
}

TEST_F(FaultyLocalizerNodeTest, AFaultCanBeChangedBetweenConfigurations)
{
  make_active_node(options("throw"));
  cycles(5);
  EXPECT_FALSE(has_pose());
  ASSERT_TRUE(easynav::make_transition(*node_, crom::Transition::Deactivate));
  ASSERT_TRUE(easynav::make_transition(*node_, crom::Transition::Cleanup));
  node_->param("loc.fault", std::string()).set("none");
  ASSERT_TRUE(easynav::make_transition(*node_, crom::Transition::Configure));
  ASSERT_TRUE(easynav::make_transition(*node_, crom::Transition::Activate));
  const auto now = cycles(5);
  EXPECT_EQ(stamp(), now);
}
