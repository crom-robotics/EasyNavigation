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

#include <stdexcept>
#include <string>

#include "gtest/gtest.h"

#include "crom/geometry_msgs/msg/twist.hpp"
#include "crom/geometry_msgs/msg/twist_stamped.hpp"

#include "easynav_common/types/NavState.hpp"
#include "easynav_controller/VelocityMux.hpp"
#include "easynav_core/SafetyChannel.hpp"
#include "easynav_core/VelocityCommand.hpp"

using easynav::VelocityMux;
using easynav::VelocitySource;
using crom::geometry_msgs::msg::Twist;

namespace
{

crom::geometry_msgs::msg::TwistStamped cmd(double vx)
{
  crom::geometry_msgs::msg::TwistStamped c;
  c.twist.linear.x = vx;
  return c;
}

}  // namespace

// The mux of the controller node, and the navigation state as each part of EasyNav writes it.
class VelocityMuxTest : public ::testing::Test
{
protected:
  void propose(VelocitySource source, const crom::geometry_msgs::msg::TwistStamped & command)
  {
    easynav::velocity_command::propose(
      source == VelocitySource::CONTROLLER ? node_ : recovery_, source, command);
  }

  void propose_all()
  {
    propose(VelocitySource::CONTROLLER, cmd(0.5));
    propose(VelocitySource::TAKEOVER, cmd(-0.1));
    propose(VelocitySource::OVERRIDE, cmd(0.2));
  }

  // The selection of a new real-time cycle of the controller node.
  VelocityMux::Selection select()
  {
    node_.begin_cycle();
    return mux_.select(node_);
  }

  // Whether a proposal of `source` is still to be taken, as the node sees it now.
  bool pending(VelocitySource source)
  {
    node_.begin_cycle();
    return easynav::velocity_command::peek(node_, source).has_value();
  }

  void pause(bool paused) {goals_.set("navigation_paused", paused);}
  void inhibit(bool inhibited) {system_.set(easynav::kInhibitMotionKey, inhibited);}

  void set_protective_stop(bool stop, bool lost = false)
  {
    easynav::SafetyChannelState state;
    state.protective_stop = stop;
    state.status_lost = lost;
    system_.set(easynav::kSafetyStatusKey, state);
  }

  easynav::NavState state_;
  easynav::NavState node_ {state_.view("controller_node")};
  easynav::NavState recovery_ {state_.view("recovery_manager_node")};
  easynav::NavState goals_ {state_.view("goal_manager")};
  easynav::NavState system_ {state_.view("system_node")};
  VelocityMux mux_;
};

TEST_F(VelocityMuxTest, PriorityIsOverrideThenTakeoverThenController)
{
  pause(false);
  propose(VelocitySource::CONTROLLER, cmd(0.5));
  auto sel = select();
  EXPECT_EQ(sel.choice, VelocityMux::Choice::CONTROLLER);
  EXPECT_DOUBLE_EQ(sel.cmd.twist.linear.x, 0.5);
  EXPECT_TRUE(sel.smooth);
  EXPECT_TRUE(sel.fresh);

  propose(VelocitySource::CONTROLLER, cmd(0.5));
  propose(VelocitySource::TAKEOVER, cmd(-0.1));
  sel = select();
  EXPECT_EQ(sel.choice, VelocityMux::Choice::TAKEOVER);
  EXPECT_DOUBLE_EQ(sel.cmd.twist.linear.x, -0.1);
  EXPECT_TRUE(sel.smooth);

  propose(VelocitySource::CONTROLLER, cmd(0.5));
  propose(VelocitySource::TAKEOVER, cmd(-0.1));
  propose(VelocitySource::OVERRIDE, cmd(0.0));
  sel = select();
  EXPECT_EQ(sel.choice, VelocityMux::Choice::OVERRIDE);
  EXPECT_DOUBLE_EQ(sel.cmd.twist.linear.x, 0.0);
  EXPECT_FALSE(sel.smooth) << "an override must not be smoothed";
}

TEST_F(VelocityMuxTest, WithNothingInTheNavigationStateNothingIsSelected)
{
  // No proposal, no "navigation_paused", no "inhibit_motion": not paused, not inhibited.
  const auto sel = select();
  EXPECT_EQ(sel.choice, VelocityMux::Choice::NONE);
  EXPECT_FALSE(sel.fresh);
  EXPECT_TRUE(sel.smooth);
  EXPECT_EQ(sel.cmd.twist, Twist());
  propose(VelocitySource::CONTROLLER, cmd(0.3));
  EXPECT_EQ(select().choice, VelocityMux::Choice::CONTROLLER);
}

TEST_F(VelocityMuxTest, PauseCommandsZeroOverTheController)
{
  pause(true);
  auto proposed = cmd(0.5);
  proposed.header.frame_id = "base";
  propose(VelocitySource::CONTROLLER, proposed);
  const auto sel = select();
  EXPECT_EQ(sel.choice, VelocityMux::Choice::PAUSED);
  EXPECT_EQ(sel.cmd.twist, Twist());
  EXPECT_EQ(sel.cmd.header.frame_id, "base") << "the stop keeps the controller's header";
  EXPECT_TRUE(sel.smooth) << "pausing must brake within the limits";
  EXPECT_TRUE(sel.fresh) << "the controller is alive: no command timeout";
}

TEST_F(VelocityMuxTest, PausedWithNobodyProposingTheTargetIsAStopButNothingNew)
{
  propose(VelocitySource::CONTROLLER, cmd(0.5));
  ASSERT_EQ(select().choice, VelocityMux::Choice::CONTROLLER);
  pause(true);
  const auto sel = select();
  EXPECT_EQ(sel.choice, VelocityMux::Choice::PAUSED);
  EXPECT_EQ(sel.cmd.twist, Twist());
  EXPECT_FALSE(sel.fresh);
}

TEST_F(VelocityMuxTest, TakeoverWinsOverPause)
{
  pause(true);
  propose(VelocitySource::CONTROLLER, cmd(1.0));
  propose(VelocitySource::TAKEOVER, cmd(-0.2));
  auto sel = select();
  EXPECT_EQ(sel.choice, VelocityMux::Choice::TAKEOVER);
  EXPECT_DOUBLE_EQ(sel.cmd.twist.linear.x, -0.2);
  EXPECT_TRUE(sel.smooth);

  propose(VelocitySource::OVERRIDE, cmd(0.3));
  sel = select();
  EXPECT_EQ(sel.choice, VelocityMux::Choice::OVERRIDE);
  EXPECT_DOUBLE_EQ(sel.cmd.twist.linear.x, 0.3);
}

TEST_F(VelocityMuxTest, ProposalsAreConsumedAndTheLastTargetIsKept)
{
  pause(false);
  EXPECT_FALSE(select().fresh) << "nothing proposed yet";
  EXPECT_EQ(select().cmd.twist, Twist());

  propose(VelocitySource::TAKEOVER, cmd(-0.1));
  EXPECT_TRUE(pending(VelocitySource::TAKEOVER));
  EXPECT_TRUE(select().fresh);

  // Nothing new this cycle: same target, not fresh, and the proposal did not linger.
  const auto sel = select();
  EXPECT_FALSE(sel.fresh);
  EXPECT_EQ(sel.choice, VelocityMux::Choice::NONE);
  EXPECT_DOUBLE_EQ(sel.cmd.twist.linear.x, -0.1);
  EXPECT_FALSE(pending(VelocitySource::TAKEOVER));
}

TEST_F(VelocityMuxTest, EachSourceHasItsOwnSlotAndTheLatestProposalWins)
{
  propose(VelocitySource::CONTROLLER, cmd(0.1));
  propose(VelocitySource::TAKEOVER, cmd(0.2));
  propose(VelocitySource::TAKEOVER, cmd(0.25));
  EXPECT_DOUBLE_EQ(select().cmd.twist.linear.x, 0.25);
  // The controller's proposal was taken too, and is not used later.
  EXPECT_FALSE(pending(VelocitySource::CONTROLLER));
  EXPECT_FALSE(select().fresh);

  propose(VelocitySource::CONTROLLER, cmd(0.1));
  propose(VelocitySource::CONTROLLER, cmd(0.15));
  EXPECT_DOUBLE_EQ(select().cmd.twist.linear.x, 0.15);
}

TEST_F(VelocityMuxTest, TheSameCommandProposedAgainIsANewProposal)
{
  // Proposals are numbered: equal values, as a constant command, are still taken each time.
  for (int i = 0; i < 5; ++i) {
    propose(VelocitySource::CONTROLLER, cmd(0.5));
    const auto sel = select();
    EXPECT_TRUE(sel.fresh) << "proposal " << i;
    EXPECT_EQ(sel.choice, VelocityMux::Choice::CONTROLLER);
  }
  EXPECT_FALSE(select().fresh);
}

TEST_F(VelocityMuxTest, SequenceOfSources)
{
  // controller -> takeover -> override -> nothing -> paused -> controller
  propose(VelocitySource::CONTROLLER, cmd(0.5));
  EXPECT_EQ(select().choice, VelocityMux::Choice::CONTROLLER);

  propose(VelocitySource::CONTROLLER, cmd(0.5));
  propose(VelocitySource::TAKEOVER, cmd(-0.1));
  EXPECT_EQ(select().choice, VelocityMux::Choice::TAKEOVER);

  propose(VelocitySource::OVERRIDE, cmd(0.0));
  const auto over = select();
  EXPECT_EQ(over.choice, VelocityMux::Choice::OVERRIDE);
  EXPECT_FALSE(over.smooth);

  // Nothing proposed: the last target is kept, not fresh.
  const auto none = select();
  EXPECT_EQ(none.choice, VelocityMux::Choice::NONE);
  EXPECT_FALSE(none.fresh);
  EXPECT_DOUBLE_EQ(none.cmd.twist.linear.x, 0.0);

  pause(true);
  propose(VelocitySource::CONTROLLER, cmd(0.5));
  const auto paused = select();
  EXPECT_EQ(paused.choice, VelocityMux::Choice::PAUSED);
  EXPECT_DOUBLE_EQ(paused.cmd.twist.linear.x, 0.0);

  pause(false);
  propose(VelocitySource::CONTROLLER, cmd(0.5));
  const auto back = select();
  EXPECT_EQ(back.choice, VelocityMux::Choice::CONTROLLER);
  EXPECT_DOUBLE_EQ(back.cmd.twist.linear.x, 0.5);
}

TEST_F(VelocityMuxTest, AfterAPauseNothingOldIsResumed)
{
  // controller -> paused -> resumed with no new proposal -> controller
  propose(VelocitySource::CONTROLLER, cmd(0.5));
  ASSERT_EQ(select().choice, VelocityMux::Choice::CONTROLLER);
  pause(true);
  propose(VelocitySource::CONTROLLER, cmd(0.5));
  ASSERT_EQ(select().choice, VelocityMux::Choice::PAUSED);

  pause(false);
  const auto resumed = select();
  EXPECT_EQ(resumed.choice, VelocityMux::Choice::NONE);
  EXPECT_EQ(resumed.cmd.twist, Twist()) << "the last target is the stop";

  propose(VelocitySource::CONTROLLER, cmd(0.4));
  const auto back = select();
  EXPECT_EQ(back.choice, VelocityMux::Choice::CONTROLLER);
  EXPECT_DOUBLE_EQ(back.cmd.twist.linear.x, 0.4);
}

TEST_F(VelocityMuxTest, InhibitedMotionBrakesOverEverySource)
{
  inhibit(true);
  propose_all();

  const auto sel = select();
  EXPECT_EQ(sel.choice, VelocityMux::Choice::INHIBITED);
  EXPECT_EQ(sel.cmd.twist, Twist());
  EXPECT_TRUE(sel.smooth) << "the robot is still moving: it brakes within the limits";
  EXPECT_TRUE(sel.fresh);
  for (const auto source :
    {VelocitySource::CONTROLLER, VelocitySource::TAKEOVER, VelocitySource::OVERRIDE})
  {
    EXPECT_FALSE(pending(source));
  }
  EXPECT_FALSE(select().fresh) << "nothing new";
}

TEST_F(VelocityMuxTest, InhibitedMotionIsFreshOnEntryAndWhileTheControllerProposes)
{
  propose(VelocitySource::CONTROLLER, cmd(0.5));
  ASSERT_EQ(select().choice, VelocityMux::Choice::CONTROLLER);

  inhibit(true);
  EXPECT_TRUE(select().fresh) << "entering it is news, with no proposal at all";
  EXPECT_FALSE(select().fresh);
  auto proposed = cmd(0.5);
  proposed.header.frame_id = "base";
  propose(VelocitySource::CONTROLLER, proposed);
  const auto sel = select();
  EXPECT_TRUE(sel.fresh) << "the controller is alive: no command timeout";
  EXPECT_EQ(sel.cmd.header.frame_id, "base") << "the stop keeps the controller's header";
  // A takeover alone renews nothing: it may not move the robot.
  propose(VelocitySource::TAKEOVER, cmd(0.3));
  EXPECT_FALSE(select().fresh);
}

TEST_F(VelocityMuxTest, AfterInhibitedMotionNothingOldIsResumed)
{
  inhibit(true);
  propose_all();
  ASSERT_EQ(select().choice, VelocityMux::Choice::INHIBITED);

  inhibit(false);
  const auto resumed = select();
  EXPECT_EQ(resumed.choice, VelocityMux::Choice::NONE);
  EXPECT_EQ(resumed.cmd.twist, Twist()) << "what was proposed meanwhile is not followed";
  propose(VelocitySource::CONTROLLER, cmd(0.4));
  EXPECT_DOUBLE_EQ(select().cmd.twist.linear.x, 0.4);
}

TEST_F(VelocityMuxTest, InhibitedMotionWinsOverPause)
{
  pause(true);
  inhibit(true);
  propose(VelocitySource::CONTROLLER, cmd(0.5));
  EXPECT_EQ(select().choice, VelocityMux::Choice::INHIBITED);
  inhibit(false);
  propose(VelocitySource::CONTROLLER, cmd(0.5));
  EXPECT_EQ(select().choice, VelocityMux::Choice::PAUSED);
}

TEST_F(VelocityMuxTest, AProtectiveStopWinsOverEverySourceAndConsumesThem)
{
  pause(true);
  set_protective_stop(true);
  propose_all();

  const auto sel = select();
  EXPECT_EQ(sel.choice, VelocityMux::Choice::SAFETY_STOP);
  EXPECT_EQ(sel.cmd.twist, Twist());
  EXPECT_TRUE(sel.fresh);
  for (const auto source :
    {VelocitySource::CONTROLLER, VelocitySource::TAKEOVER, VelocitySource::OVERRIDE})
  {
    EXPECT_FALSE(pending(source)) << "no proposal may linger until the stop is released";
  }
}

TEST_F(VelocityMuxTest, AProtectiveStopIsFreshOnEntryAndWhileTheControllerProposes)
{
  set_protective_stop(true);
  EXPECT_TRUE(select().fresh) << "entering the stop is a new (zero) target";
  EXPECT_FALSE(select().fresh) << "nothing new";

  auto proposed = cmd(0.5);
  proposed.header.frame_id = "base";
  propose(VelocitySource::CONTROLLER, proposed);
  const auto sel = select();
  EXPECT_TRUE(sel.fresh) << "the controller is alive: no command timeout";
  EXPECT_EQ(sel.cmd.header.frame_id, "base") << "the stop keeps the controller's header";
  // A recovery alone renews nothing: it may not move the robot.
  propose(VelocitySource::TAKEOVER, cmd(0.3));
  propose(VelocitySource::OVERRIDE, cmd(0.3));
  EXPECT_FALSE(select().fresh);
}

TEST_F(VelocityMuxTest, NoRestrictionWithoutStopOrWithoutStatus)
{
  propose(VelocitySource::CONTROLLER, cmd(0.5));
  EXPECT_EQ(select().choice, VelocityMux::Choice::CONTROLLER);

  set_protective_stop(false);
  propose(VelocitySource::CONTROLLER, cmd(0.5));
  EXPECT_EQ(select().choice, VelocityMux::Choice::CONTROLLER);

  easynav::SafetyChannelState limited;
  limited.max_linear_vel = 0.1;  // A speed limit is the smoother's business, not the mux's.
  system_.set(easynav::kSafetyStatusKey, limited);
  propose(VelocitySource::CONTROLLER, cmd(0.5));
  const auto sel = select();
  EXPECT_EQ(sel.choice, VelocityMux::Choice::CONTROLLER);
  EXPECT_DOUBLE_EQ(sel.cmd.twist.linear.x, 0.5);
}

TEST_F(VelocityMuxTest, AfterAProtectiveStopNothingOldIsResumed)
{
  // controller -> stop -> released with no new proposal -> controller
  propose(VelocitySource::CONTROLLER, cmd(0.5));
  ASSERT_EQ(select().choice, VelocityMux::Choice::CONTROLLER);

  set_protective_stop(true);
  propose_all();
  ASSERT_EQ(select().choice, VelocityMux::Choice::SAFETY_STOP);

  set_protective_stop(false);
  const auto released = select();
  EXPECT_EQ(released.choice, VelocityMux::Choice::NONE);
  EXPECT_EQ(released.cmd.twist, Twist()) << "the last target is the stop";

  propose(VelocitySource::CONTROLLER, cmd(0.4));
  const auto back = select();
  EXPECT_EQ(back.choice, VelocityMux::Choice::CONTROLLER);
  EXPECT_DOUBLE_EQ(back.cmd.twist.linear.x, 0.4);
}

TEST_F(VelocityMuxTest, ResetForgetsTheStop)
{
  set_protective_stop(true);
  ASSERT_TRUE(select().fresh);
  ASSERT_FALSE(select().fresh);

  mux_.reset();
  EXPECT_TRUE(select().fresh) << "after a reset, the stop is entered again";
}

TEST_F(VelocityMuxTest, AProtectiveStopWinsOverInhibitedMotion)
{
  inhibit(true);
  set_protective_stop(true);
  EXPECT_EQ(select().choice, VelocityMux::Choice::SAFETY_STOP);
  // Released, still inhibited: entering it is news too.
  set_protective_stop(false);
  const auto sel = select();
  EXPECT_EQ(sel.choice, VelocityMux::Choice::INHIBITED);
  EXPECT_TRUE(sel.fresh);
}

TEST_F(VelocityMuxTest, ALostStatusStopsAsAnyProtectiveStop)
{
  set_protective_stop(true, true);
  propose_all();
  EXPECT_EQ(select().choice, VelocityMux::Choice::SAFETY_STOP);
}

TEST_F(VelocityMuxTest, NotInhibitedNothingChanges)
{
  inhibit(false);
  propose(VelocitySource::CONTROLLER, cmd(0.5));
  EXPECT_EQ(select().choice, VelocityMux::Choice::CONTROLLER);
}

TEST_F(VelocityMuxTest, ResetForgetsTheTarget)
{
  propose(VelocitySource::CONTROLLER, cmd(0.5));
  ASSERT_TRUE(select().fresh);
  mux_.reset();
  const auto sel = select();
  EXPECT_FALSE(sel.fresh);
  EXPECT_EQ(sel.choice, VelocityMux::Choice::NONE);
  EXPECT_EQ(sel.cmd.twist, Twist());

  // On entry again, inhibited motion is news again.
  inhibit(true);
  ASSERT_TRUE(select().fresh);
  ASSERT_FALSE(select().fresh);
  mux_.reset();
  EXPECT_TRUE(select().fresh);
}

TEST_F(VelocityMuxTest, ResetForgetsTheTargetAndWhatWasProposed)
{
  propose(VelocitySource::CONTROLLER, cmd(0.5));
  ASSERT_TRUE(select().fresh);
  propose_all();
  node_.begin_cycle();
  mux_.reset(node_);
  for (const auto source :
    {VelocitySource::CONTROLLER, VelocitySource::TAKEOVER, VelocitySource::OVERRIDE})
  {
    EXPECT_FALSE(pending(source));
  }
  const auto sel = select();
  EXPECT_FALSE(sel.fresh);
  EXPECT_EQ(sel.choice, VelocityMux::Choice::NONE);
  EXPECT_EQ(sel.cmd.twist, Twist());
  // With nothing proposed it only forgets the target.
  node_.begin_cycle();
  mux_.reset(node_);
  EXPECT_FALSE(select().fresh);
}

TEST_F(VelocityMuxTest, OnlyItsOwnerWritesEachKey)
{
  // The proposals of the recovery are its own: the controller node only says what it took.
  propose(VelocitySource::TAKEOVER, cmd(0.2));
  EXPECT_THROW(
    easynav::velocity_command::propose(node_, VelocitySource::TAKEOVER, cmd(0.9)),
    std::runtime_error);
  EXPECT_DOUBLE_EQ(select().cmd.twist.linear.x, 0.2);
  // A key of another type is a mistake of who wrote it, and it is told.
  goals_.set("navigation_paused", std::string("yes"));
  node_.begin_cycle();
  EXPECT_THROW(mux_.select(node_), std::runtime_error);
}
