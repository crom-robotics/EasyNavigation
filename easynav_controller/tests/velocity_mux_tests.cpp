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

#include <thread>
#include <vector>

#include "gtest/gtest.h"

#include "geometry_msgs/msg/twist_stamped.hpp"

#include "easynav_controller/VelocityMux.hpp"

using easynav::VelocityMux;
using easynav::VelocitySource;

namespace
{

geometry_msgs::msg::TwistStamped cmd(double vx)
{
  geometry_msgs::msg::TwistStamped c;
  c.twist.linear.x = vx;
  return c;
}

}  // namespace

TEST(VelocityMuxTest, PriorityIsOverrideThenTakeoverThenController)
{
  VelocityMux mux;
  mux.propose(VelocitySource::CONTROLLER, cmd(0.5));
  auto sel = mux.select(false);
  EXPECT_EQ(sel.choice, VelocityMux::Choice::CONTROLLER);
  EXPECT_DOUBLE_EQ(sel.cmd.twist.linear.x, 0.5);
  EXPECT_TRUE(sel.smooth);
  EXPECT_TRUE(sel.fresh);

  mux.propose(VelocitySource::CONTROLLER, cmd(0.5));
  mux.propose(VelocitySource::TAKEOVER, cmd(-0.1));
  sel = mux.select(false);
  EXPECT_EQ(sel.choice, VelocityMux::Choice::TAKEOVER);
  EXPECT_DOUBLE_EQ(sel.cmd.twist.linear.x, -0.1);
  EXPECT_TRUE(sel.smooth);

  mux.propose(VelocitySource::CONTROLLER, cmd(0.5));
  mux.propose(VelocitySource::TAKEOVER, cmd(-0.1));
  mux.propose(VelocitySource::OVERRIDE, cmd(0.0));
  sel = mux.select(false);
  EXPECT_EQ(sel.choice, VelocityMux::Choice::OVERRIDE);
  EXPECT_DOUBLE_EQ(sel.cmd.twist.linear.x, 0.0);
  EXPECT_FALSE(sel.smooth) << "an override must not be smoothed";
}

TEST(VelocityMuxTest, PauseCommandsZeroOverTheController)
{
  VelocityMux mux;
  auto proposed = cmd(0.5);
  proposed.header.frame_id = "base";
  mux.propose(VelocitySource::CONTROLLER, proposed);
  const auto sel = mux.select(true);
  EXPECT_EQ(sel.choice, VelocityMux::Choice::PAUSED);
  EXPECT_EQ(sel.cmd.twist, geometry_msgs::msg::Twist());
  EXPECT_EQ(sel.cmd.header.frame_id, "base") << "the stop keeps the controller's header";
  EXPECT_TRUE(sel.smooth) << "pausing must brake within the limits";
  EXPECT_TRUE(sel.fresh) << "the controller is alive: no command timeout";
}

TEST(VelocityMuxTest, PausedWithNobodyProposingTheTargetIsAStopButNothingNew)
{
  VelocityMux mux;
  mux.propose(VelocitySource::CONTROLLER, cmd(0.5));
  ASSERT_EQ(mux.select(false).choice, VelocityMux::Choice::CONTROLLER);
  const auto sel = mux.select(true);
  EXPECT_EQ(sel.choice, VelocityMux::Choice::PAUSED);
  EXPECT_EQ(sel.cmd.twist, geometry_msgs::msg::Twist());
  EXPECT_FALSE(sel.fresh);
}

TEST(VelocityMuxTest, PauseDoesNotStopATakeoverNorAnOverride)
{
  VelocityMux mux;
  mux.propose(VelocitySource::CONTROLLER, cmd(1.0));
  mux.propose(VelocitySource::TAKEOVER, cmd(-0.2));
  auto sel = mux.select(true);
  EXPECT_EQ(sel.choice, VelocityMux::Choice::TAKEOVER);
  EXPECT_DOUBLE_EQ(sel.cmd.twist.linear.x, -0.2);
  EXPECT_TRUE(sel.smooth);

  mux.propose(VelocitySource::OVERRIDE, cmd(0.3));
  sel = mux.select(true);
  EXPECT_EQ(sel.choice, VelocityMux::Choice::OVERRIDE);
  EXPECT_DOUBLE_EQ(sel.cmd.twist.linear.x, 0.3);
}

TEST(VelocityMuxTest, ProposalsAreConsumedAndTheLastTargetIsKept)
{
  VelocityMux mux;
  EXPECT_FALSE(mux.select(false).fresh) << "nothing proposed yet";
  EXPECT_EQ(mux.select(false).cmd.twist, geometry_msgs::msg::Twist());

  mux.propose(VelocitySource::TAKEOVER, cmd(-0.1));
  EXPECT_TRUE(mux.select(false).fresh);

  // Nothing new this cycle: same target, not fresh, and the proposal did not linger.
  const auto sel = mux.select(false);
  EXPECT_FALSE(sel.fresh);
  EXPECT_EQ(sel.choice, VelocityMux::Choice::NONE);
  EXPECT_DOUBLE_EQ(sel.cmd.twist.linear.x, -0.1);
}

TEST(VelocityMuxTest, EachSourceHasItsOwnSlotAndTheLatestProposalWins)
{
  VelocityMux mux;
  mux.propose(VelocitySource::CONTROLLER, cmd(0.1));
  mux.propose(VelocitySource::TAKEOVER, cmd(0.2));
  mux.propose(VelocitySource::TAKEOVER, cmd(0.25));
  EXPECT_DOUBLE_EQ(mux.select(false).cmd.twist.linear.x, 0.25);
  // The controller's proposal was taken too, and is not used later.
  EXPECT_FALSE(mux.select(false).fresh);

  mux.propose(VelocitySource::CONTROLLER, cmd(0.1));
  mux.propose(VelocitySource::CONTROLLER, cmd(0.15));
  EXPECT_DOUBLE_EQ(mux.select(false).cmd.twist.linear.x, 0.15);
}

TEST(VelocityMuxTest, SequenceOfSources)
{
  // controller -> takeover -> override -> nothing -> controller
  VelocityMux mux;

  mux.propose(VelocitySource::CONTROLLER, cmd(0.5));
  EXPECT_EQ(mux.select(false).choice, VelocityMux::Choice::CONTROLLER);

  mux.propose(VelocitySource::CONTROLLER, cmd(0.5));
  mux.propose(VelocitySource::TAKEOVER, cmd(-0.1));
  EXPECT_EQ(mux.select(false).choice, VelocityMux::Choice::TAKEOVER);

  mux.propose(VelocitySource::OVERRIDE, cmd(0.0));
  const auto over = mux.select(false);
  EXPECT_EQ(over.choice, VelocityMux::Choice::OVERRIDE);
  EXPECT_FALSE(over.smooth);

  // Nothing proposed: the last target is kept, not fresh.
  const auto none = mux.select(false);
  EXPECT_EQ(none.choice, VelocityMux::Choice::NONE);
  EXPECT_FALSE(none.fresh);
  EXPECT_DOUBLE_EQ(none.cmd.twist.linear.x, 0.0);

  mux.propose(VelocitySource::CONTROLLER, cmd(0.5));
  const auto back = mux.select(false);
  EXPECT_EQ(back.choice, VelocityMux::Choice::CONTROLLER);
  EXPECT_DOUBLE_EQ(back.cmd.twist.linear.x, 0.5);
}

TEST(VelocityMuxTest, AfterAPauseNothingOldIsResumed)
{
  // controller -> paused -> resumed with no new proposal -> controller
  VelocityMux mux;
  mux.propose(VelocitySource::CONTROLLER, cmd(0.5));
  ASSERT_EQ(mux.select(false).choice, VelocityMux::Choice::CONTROLLER);
  mux.propose(VelocitySource::CONTROLLER, cmd(0.5));
  ASSERT_EQ(mux.select(true).choice, VelocityMux::Choice::PAUSED);

  const auto resumed = mux.select(false);
  EXPECT_EQ(resumed.choice, VelocityMux::Choice::NONE);
  EXPECT_EQ(resumed.cmd.twist, geometry_msgs::msg::Twist()) << "the last target is the stop";

  mux.propose(VelocitySource::CONTROLLER, cmd(0.4));
  const auto back = mux.select(false);
  EXPECT_EQ(back.choice, VelocityMux::Choice::CONTROLLER);
  EXPECT_DOUBLE_EQ(back.cmd.twist.linear.x, 0.4);
}

TEST(VelocityMuxTest, ResetForgetsTheTargetAndWhatWasProposed)
{
  VelocityMux mux;
  mux.propose(VelocitySource::CONTROLLER, cmd(0.5));
  ASSERT_TRUE(mux.select(false).fresh);
  mux.propose(VelocitySource::OVERRIDE, cmd(0.9));
  mux.reset();
  const auto sel = mux.select(false);
  EXPECT_FALSE(sel.fresh);
  EXPECT_EQ(sel.choice, VelocityMux::Choice::NONE);
  EXPECT_EQ(sel.cmd.twist, geometry_msgs::msg::Twist());
}

TEST(VelocityMuxTest, ProposalsFromAnotherThreadAreNeitherLostNorTorn)
{
  // Every proposal carries the same value in two fields: a torn one would differ.
  VelocityMux mux;
  constexpr int kProposals = 20000;
  std::thread proposer([&]() {
      for (int i = 1; i <= kProposals; ++i) {
        auto c = cmd(i);
        c.twist.angular.z = i;
        mux.propose(VelocitySource::TAKEOVER, c);
      }
    });
  double last = 0.0;
  int fresh = 0;
  while (last < kProposals) {
    const auto sel = mux.select(false);
    ASSERT_DOUBLE_EQ(sel.cmd.twist.linear.x, sel.cmd.twist.angular.z);
    ASSERT_GE(sel.cmd.twist.linear.x, last) << "never an older one";
    last = sel.cmd.twist.linear.x;
    fresh += sel.fresh ? 1 : 0;
  }
  proposer.join();
  EXPECT_GE(fresh, 1);
  EXPECT_DOUBLE_EQ(last, kProposals) << "the latest one is never lost";
}
