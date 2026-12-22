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

#include <atomic>
#include <cstdint>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "gtest/gtest.h"

#include "crom/geometry_msgs/msg/twist_stamped.hpp"

#include "easynav_common/types/NavState.hpp"
#include "easynav_core/VelocityCommand.hpp"

namespace vc = easynav::velocity_command;
using easynav::NavState;
using easynav::VelocityProposal;
using easynav::VelocitySource;
using TwistStamped = crom::geometry_msgs::msg::TwistStamped;

namespace
{

const char kControllerKey[] = "cmd_vel.proposal.controller";
const char kTakeoverKey[] = "cmd_vel.proposal.takeover";
const char kOverrideKey[] = "cmd_vel.proposal.override";

TwistStamped twist(double vx, double wz = 0.0, const std::string & frame = "base_link")
{
  TwistStamped cmd;
  cmd.header.frame_id = frame;
  cmd.twist.linear.x = vx;
  cmd.twist.angular.z = wz;
  return cmd;
}

// The speed of a command, or -1 if there is none.
double speed(const std::optional<TwistStamped> & cmd)
{
  return cmd.has_value() ? cmd->twist.linear.x : -1.0;
}

}  // namespace

// The views of the nodes that propose and of the one that takes, each begun as its node
// begins the one of its cycle.
class VelocityCommandTest : public ::testing::Test
{
protected:
  // What the controller node does in each real-time cycle with a source.
  std::optional<TwistStamped> take(VelocitySource source)
  {
    controller_.begin_cycle();
    return vc::take(controller_, source);
  }

  std::optional<TwistStamped> peek(NavState & view, VelocitySource source)
  {
    view.begin_cycle();
    return vc::peek(view, source);
  }

  NavState state_;
  NavState controller_ {state_.view("controller_node")};
  NavState recovery_ {state_.view("recovery_node")};
  NavState system_ {state_.view("system_node")};
};

TEST_F(VelocityCommandTest, NothingProposedNothingToTake)
{
  for (const auto source : {VelocitySource::CONTROLLER, VelocitySource::TAKEOVER,
      VelocitySource::OVERRIDE})
  {
    EXPECT_FALSE(peek(system_, source).has_value());
    EXPECT_FALSE(take(source).has_value());
    EXPECT_FALSE(take(source).has_value());
  }
  // Asking writes nothing.
  EXPECT_EQ(state_.debug_string(), "");
}

TEST_F(VelocityCommandTest, EachSourceHasItsOwnKey)
{
  vc::propose(controller_, VelocitySource::CONTROLLER, twist(0.1));
  vc::propose(recovery_, VelocitySource::TAKEOVER, twist(0.2));
  vc::propose(recovery_, VelocitySource::OVERRIDE, twist(0.3));
  EXPECT_EQ(
    state_.keys_of<VelocityProposal>(),
    (std::vector<std::string>{kControllerKey, kOverrideKey, kTakeoverKey}));
  EXPECT_DOUBLE_EQ(state_.get<VelocityProposal>(kControllerKey).cmd.twist.linear.x, 0.1);
  EXPECT_DOUBLE_EQ(state_.get<VelocityProposal>(kTakeoverKey).cmd.twist.linear.x, 0.2);
  EXPECT_DOUBLE_EQ(state_.get<VelocityProposal>(kOverrideKey).cmd.twist.linear.x, 0.3);
  // Taking one leaves the others as they are.
  EXPECT_DOUBLE_EQ(speed(take(VelocitySource::TAKEOVER)), 0.2);
  EXPECT_DOUBLE_EQ(speed(peek(system_, VelocitySource::CONTROLLER)), 0.1);
  EXPECT_DOUBLE_EQ(speed(peek(system_, VelocitySource::OVERRIDE)), 0.3);
  EXPECT_FALSE(peek(system_, VelocitySource::TAKEOVER).has_value());
  EXPECT_DOUBLE_EQ(speed(take(VelocitySource::OVERRIDE)), 0.3);
  EXPECT_DOUBLE_EQ(speed(take(VelocitySource::CONTROLLER)), 0.1);
  for (const auto source : {VelocitySource::CONTROLLER, VelocitySource::TAKEOVER,
      VelocitySource::OVERRIDE})
  {
    EXPECT_FALSE(take(source).has_value());
  }
}

TEST_F(VelocityCommandTest, TheWholeCommandIsWhatIsTaken)
{
  TwistStamped cmd = twist(0.25, -0.5, "robot_1/base_footprint");
  cmd.header.stamp.sec = 7;
  cmd.header.stamp.nanosec = 123456789;
  cmd.twist.linear.y = 0.125;
  vc::propose(recovery_, VelocitySource::TAKEOVER, cmd);
  const auto peeked = peek(system_, VelocitySource::TAKEOVER);
  ASSERT_TRUE(peeked.has_value());
  EXPECT_EQ(*peeked, cmd);
  const auto taken = take(VelocitySource::TAKEOVER);
  ASSERT_TRUE(taken.has_value());
  EXPECT_EQ(*taken, cmd);
}

TEST_F(VelocityCommandTest, ProposalsAreNumberedInTheOrderTheyAreMade)
{
  std::uint64_t last = 0;
  for (int i = 0; i < 5; ++i) {
    vc::propose(recovery_, VelocitySource::TAKEOVER, twist(0.1 * i));
    system_.begin_cycle();
    const auto & proposal = system_.get<VelocityProposal>(kTakeoverKey);
    EXPECT_GT(proposal.number, last);
    if (last != 0) {
      EXPECT_EQ(proposal.number, last + 1) << "one more for each proposal of the source";
    }
    EXPECT_DOUBLE_EQ(proposal.cmd.twist.linear.x, 0.1 * i);
    last = proposal.number;
  }
  // Each source counts its own.
  vc::propose(recovery_, VelocitySource::OVERRIDE, twist(0.0));
  const std::uint64_t first_override = system_.get<VelocityProposal>(kOverrideKey).number;
  vc::propose(recovery_, VelocitySource::TAKEOVER, twist(0.9));
  vc::propose(recovery_, VelocitySource::OVERRIDE, twist(0.0));
  system_.begin_cycle();
  EXPECT_EQ(system_.get<VelocityProposal>(kOverrideKey).number, first_override + 1);
  EXPECT_EQ(system_.get<VelocityProposal>(kTakeoverKey).number, last + 1);
  EXPECT_GT(first_override, 0u) << "0 is no proposal";
}

TEST_F(VelocityCommandTest, AProposalIsTakenOnce)
{
  vc::propose(recovery_, VelocitySource::TAKEOVER, twist(0.2));
  EXPECT_DOUBLE_EQ(speed(take(VelocitySource::TAKEOVER)), 0.2);
  EXPECT_FALSE(take(VelocitySource::TAKEOVER).has_value());
  EXPECT_FALSE(take(VelocitySource::TAKEOVER).has_value());
  // Proposed again, even the same command, it is another proposal.
  vc::propose(recovery_, VelocitySource::TAKEOVER, twist(0.2));
  EXPECT_DOUBLE_EQ(speed(take(VelocitySource::TAKEOVER)), 0.2);
  EXPECT_FALSE(take(VelocitySource::TAKEOVER).has_value());
}

TEST_F(VelocityCommandTest, AProposalIsTakenOnceAlsoWithinOneCycleOfTheView)
{
  // The view keeps still what it read: asked again before its next cycle, nothing all the
  // same. The first time ever (nothing taken before) and the times after.
  for (int i = 1; i <= 3; ++i) {
    vc::propose(recovery_, VelocitySource::OVERRIDE, twist(0.1 * i));
    controller_.begin_cycle();
    EXPECT_DOUBLE_EQ(speed(vc::peek(controller_, VelocitySource::OVERRIDE)), 0.1 * i);
    EXPECT_DOUBLE_EQ(speed(vc::take(controller_, VelocitySource::OVERRIDE)), 0.1 * i);
    EXPECT_FALSE(vc::take(controller_, VelocitySource::OVERRIDE).has_value());
    EXPECT_FALSE(vc::peek(controller_, VelocitySource::OVERRIDE).has_value());
    // Proposed after the view read: it is for its next cycle, and it is not lost.
    vc::propose(recovery_, VelocitySource::OVERRIDE, twist(1.0 + i));
    EXPECT_FALSE(vc::take(controller_, VelocitySource::OVERRIDE).has_value());
    controller_.begin_cycle();
    EXPECT_DOUBLE_EQ(speed(vc::take(controller_, VelocitySource::OVERRIDE)), 1.0 + i);
    EXPECT_FALSE(vc::take(controller_, VelocitySource::OVERRIDE).has_value());
  }
}

TEST_F(VelocityCommandTest, PeekingDoesNotTake)
{
  vc::propose(controller_, VelocitySource::CONTROLLER, twist(0.4));
  for (int i = 0; i < 3; ++i) {
    EXPECT_DOUBLE_EQ(speed(peek(system_, VelocitySource::CONTROLLER)), 0.4);
    EXPECT_DOUBLE_EQ(speed(peek(recovery_, VelocitySource::CONTROLLER)), 0.4);
    EXPECT_DOUBLE_EQ(speed(peek(controller_, VelocitySource::CONTROLLER)), 0.4);
  }
  EXPECT_FALSE(state_.has(std::string(kControllerKey) + ".taken")) << "peeking writes nothing";
  EXPECT_DOUBLE_EQ(speed(take(VelocitySource::CONTROLLER)), 0.4);
  // Once taken, nobody sees it pending any more.
  EXPECT_FALSE(peek(system_, VelocitySource::CONTROLLER).has_value());
  EXPECT_FALSE(peek(recovery_, VelocitySource::CONTROLLER).has_value());
  EXPECT_FALSE(peek(controller_, VelocitySource::CONTROLLER).has_value());
}

TEST_F(VelocityCommandTest, OnlyTheLastProposalOfASourceIsThere)
{
  // Several before anybody takes: the last one is the command, the others are gone.
  for (const double vx : {0.1, 0.2, 0.3}) {
    vc::propose(recovery_, VelocitySource::TAKEOVER, twist(vx));
  }
  EXPECT_DOUBLE_EQ(speed(peek(system_, VelocitySource::TAKEOVER)), 0.3);
  EXPECT_DOUBLE_EQ(speed(take(VelocitySource::TAKEOVER)), 0.3);
  EXPECT_FALSE(take(VelocitySource::TAKEOVER).has_value());
}

TEST_F(VelocityCommandTest, ProposalsAndTakesInAnyOrder)
{
  // propose, take, propose, propose, take, take, propose, peek, take: as the cycles fall.
  vc::propose(recovery_, VelocitySource::TAKEOVER, twist(1.0));
  EXPECT_DOUBLE_EQ(speed(take(VelocitySource::TAKEOVER)), 1.0);
  vc::propose(recovery_, VelocitySource::TAKEOVER, twist(2.0));
  vc::propose(recovery_, VelocitySource::TAKEOVER, twist(3.0));
  EXPECT_DOUBLE_EQ(speed(take(VelocitySource::TAKEOVER)), 3.0);
  EXPECT_DOUBLE_EQ(speed(take(VelocitySource::TAKEOVER)), -1.0);
  vc::propose(recovery_, VelocitySource::TAKEOVER, twist(4.0));
  EXPECT_DOUBLE_EQ(speed(peek(system_, VelocitySource::TAKEOVER)), 4.0);
  EXPECT_DOUBLE_EQ(speed(take(VelocitySource::TAKEOVER)), 4.0);
  // A long run of cycles, one proposal and one take in each: every one, once.
  for (int i = 0; i < 200; ++i) {
    vc::propose(recovery_, VelocitySource::TAKEOVER, twist(10.0 + i));
    ASSERT_DOUBLE_EQ(speed(take(VelocitySource::TAKEOVER)), 10.0 + i);
    ASSERT_DOUBLE_EQ(speed(take(VelocitySource::TAKEOVER)), -1.0);
  }
}

TEST_F(VelocityCommandTest, AViewOfAnotherNodeDoesNotTake)
{
  vc::propose(recovery_, VelocitySource::TAKEOVER, twist(0.2));
  EXPECT_DOUBLE_EQ(speed(take(VelocitySource::TAKEOVER)), 0.2);
  vc::propose(recovery_, VelocitySource::TAKEOVER, twist(0.3));
  // Who takes writes that it took, as its node: only the first that did may.
  system_.begin_cycle();
  EXPECT_THROW((void)vc::take(system_, VelocitySource::TAKEOVER), std::runtime_error);
  recovery_.begin_cycle();
  EXPECT_THROW((void)vc::take(recovery_, VelocitySource::TAKEOVER), std::runtime_error);
  // And nothing was taken: it is still there for the controller node.
  EXPECT_DOUBLE_EQ(speed(peek(system_, VelocitySource::TAKEOVER)), 0.3);
  EXPECT_DOUBLE_EQ(speed(take(VelocitySource::TAKEOVER)), 0.3);
  // With nothing to take, there is nothing to refuse.
  system_.begin_cycle();
  EXPECT_FALSE(vc::take(system_, VelocitySource::TAKEOVER).has_value());
  // Another view of the controller node (its other cycle) is the same node.
  NavState controller_main = state_.view("controller_node");
  vc::propose(recovery_, VelocitySource::TAKEOVER, twist(0.4));
  EXPECT_DOUBLE_EQ(speed(vc::take(controller_main, VelocitySource::TAKEOVER)), 0.4);
  EXPECT_FALSE(take(VelocitySource::TAKEOVER).has_value());
}

TEST_F(VelocityCommandTest, ASourceIsProposedByOneNode)
{
  vc::propose(recovery_, VelocitySource::TAKEOVER, twist(0.2));
  EXPECT_THROW(
    vc::propose(system_, VelocitySource::TAKEOVER, twist(0.9)), std::runtime_error);
  EXPECT_DOUBLE_EQ(speed(take(VelocitySource::TAKEOVER)), 0.2) << "what was there is untouched";
  // The other sources are free for whoever proposes them first.
  EXPECT_NO_THROW(vc::propose(system_, VelocitySource::OVERRIDE, twist(0.0)));
  EXPECT_THROW(
    vc::propose(recovery_, VelocitySource::OVERRIDE, twist(0.0)), std::runtime_error);
  // Opened, as where several nodes may stop the robot.
  state_.allow_any_writer(kOverrideKey);
  EXPECT_NO_THROW(vc::propose(recovery_, VelocitySource::OVERRIDE, twist(0.5)));
  EXPECT_DOUBLE_EQ(speed(take(VelocitySource::OVERRIDE)), 0.5);
}

TEST_F(VelocityCommandTest, AKeyOfAnotherTypeIsAnError)
{
  system_.set(kTakeoverKey, std::string("go"));
  EXPECT_THROW(
    vc::propose(system_, VelocitySource::TAKEOVER, twist(0.1)), std::runtime_error);
  system_.begin_cycle();
  EXPECT_THROW((void)vc::peek(system_, VelocitySource::TAKEOVER), std::runtime_error);
  controller_.begin_cycle();
  EXPECT_THROW((void)vc::take(controller_, VelocitySource::TAKEOVER), std::runtime_error);
}

TEST_F(VelocityCommandTest, TwoStatesShareNoProposals)
{
  NavState other_state;
  NavState other_controller = other_state.view("controller_node");
  vc::propose(recovery_, VelocitySource::TAKEOVER, twist(0.2));
  EXPECT_FALSE(vc::peek(other_state, VelocitySource::TAKEOVER).has_value());
  vc::propose(other_state, VelocitySource::TAKEOVER, twist(0.7));
  // Taken in one, still there in the other, in both orders.
  EXPECT_DOUBLE_EQ(speed(take(VelocitySource::TAKEOVER)), 0.2);
  EXPECT_DOUBLE_EQ(speed(vc::take(other_controller, VelocitySource::TAKEOVER)), 0.7);
  vc::propose(other_state, VelocitySource::TAKEOVER, twist(0.8));
  vc::propose(recovery_, VelocitySource::TAKEOVER, twist(0.3));
  other_controller.begin_cycle();
  EXPECT_DOUBLE_EQ(speed(vc::take(other_controller, VelocitySource::TAKEOVER)), 0.8);
  EXPECT_DOUBLE_EQ(speed(take(VelocitySource::TAKEOVER)), 0.3);
  EXPECT_FALSE(take(VelocitySource::TAKEOVER).has_value());
  other_controller.begin_cycle();
  EXPECT_FALSE(vc::take(other_controller, VelocitySource::TAKEOVER).has_value());
}

TEST_F(VelocityCommandTest, TheInhibitKeyIsTheOneOfEasyNav)
{
  EXPECT_STREQ(easynav::kInhibitMotionKey, "inhibit_motion");
}

TEST_F(VelocityCommandTest, TwoThreadsProposingATakeover)
{
  // The two cycles of the recovery node propose at once, each with its view, while the
  // controller node takes: what it takes was proposed, whole, each at most once, and those
  // of a thread in the order it made them.
  constexpr int kProposals = 5000;
  std::atomic<bool> done {false};
  const auto propose = [&](double thread) {
      NavState mine = state_.view("recovery_node");
      for (int i = 1; i <= kProposals; ++i) {
        // linear.x: who; angular.z: which; linear.y: both, to see a torn one.
        TwistStamped cmd = twist(thread, i);
        cmd.twist.linear.y = thread * i;
        vc::propose(mine, VelocitySource::TAKEOVER, cmd);
      }
    };
  int taken = 0, wrong = 0;
  double last[3] = {0.0, 0.0, 0.0};
  const auto take_one = [&] {
      const auto cmd = take(VelocitySource::TAKEOVER);
      if (!cmd.has_value()) {return;}
      ++taken;
      const double who = cmd->twist.linear.x;
      const double which = cmd->twist.angular.z;
      if ((who != 1.0 && who != 2.0) || cmd->twist.linear.y != who * which ||
        which < 1.0 || which > kProposals)
      {
        ++wrong;
        return;
      }
      // Taken twice, or one of before after one of later.
      if (which <= last[static_cast<int>(who)]) {++wrong;}
      last[static_cast<int>(who)] = which;
    };
  std::thread one([&] {propose(1.0);});
  std::thread two([&] {propose(2.0);});
  std::thread waiter([&] {one.join(); two.join(); done = true;});
  while (!done) {
    take_one();
  }
  waiter.join();
  take_one();
  EXPECT_EQ(wrong, 0);
  EXPECT_GT(taken, 0);
  EXPECT_LE(taken, 2 * kProposals);
  // Nothing is left pending, and what comes next is taken as ever.
  EXPECT_FALSE(take(VelocitySource::TAKEOVER).has_value());
  vc::propose(recovery_, VelocitySource::TAKEOVER, twist(0.5));
  EXPECT_DOUBLE_EQ(speed(take(VelocitySource::TAKEOVER)), 0.5);
}

TEST_F(VelocityCommandTest, EverySourceProposedAndTakenAtOnce)
{
  // Three nodes, each with its source and its thread, and the controller node taking all.
  constexpr int kProposals = 3000;
  std::atomic<int> running {3};
  const auto propose = [&](VelocitySource source, const std::string & owner, double id) {
      NavState mine = state_.view(owner);
      for (int i = 1; i <= kProposals; ++i) {
        vc::propose(mine, source, twist(id, i));
      }
      --running;
    };
  std::thread a([&] {propose(VelocitySource::CONTROLLER, "controller_node", 1.0);});
  std::thread b([&] {propose(VelocitySource::TAKEOVER, "recovery_node", 2.0);});
  std::thread c([&] {propose(VelocitySource::OVERRIDE, "safety_node", 3.0);});
  int wrong = 0;
  double last[3] = {0.0, 0.0, 0.0};
  const auto take_all = [&] {
      int n = 0;
      for (const auto source : {VelocitySource::CONTROLLER, VelocitySource::TAKEOVER,
          VelocitySource::OVERRIDE})
      {
        const auto cmd = take(source);
        if (cmd.has_value()) {
          // Of its source, and later than the one before.
          if (cmd->twist.linear.x != n + 1.0 || cmd->twist.angular.z <= last[n]) {++wrong;}
          last[n] = cmd->twist.angular.z;
        }
        ++n;
      }
    };
  while (running > 0) {
    take_all();
  }
  a.join();
  b.join();
  c.join();
  take_all();
  EXPECT_EQ(wrong, 0);
  // The last of each is never lost.
  for (const double which : last) {
    EXPECT_DOUBLE_EQ(which, kProposals);
  }
}
