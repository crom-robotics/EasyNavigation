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
/// \brief safety::CommandGuard around the VelocityMux: timeout, non-finite commands, new
/// controller commands, keepalive, output options and diagnostics.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <exception>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "gtest/gtest.h"

#include "crom/diagnostic_msgs/msg/diagnostic_status.hpp"
#include "crom/geometry_msgs/msg/twist_stamped.hpp"
#include "crom/geometry_msgs/msg/vector3.hpp"

#include "easynav_common/Time.hpp"
#include "easynav_common/testing/Domain.hpp"
#include "easynav_common/testing/LogCapture.hpp"
#include "easynav_common/types/NavState.hpp"
#include "easynav_controller/VelocityMux.hpp"
#include "easynav_controller/safety/CommandGuard.hpp"
#include "easynav_core/VelocityCommand.hpp"

using crom::diagnostic_msgs::msg::DiagnosticStatus;
using crom::geometry_msgs::msg::Twist;
using crom::geometry_msgs::msg::TwistStamped;
using crom::geometry_msgs::msg::Vector3;
using easynav::VelocityMux;
using easynav::VelocitySource;
using easynav::testing::Parameters;

namespace
{

TwistStamped cmd(double vx)
{
  TwistStamped c;
  c.twist.linear.x = vx;
  return c;
}

crom::Time at(double seconds)
{
  return crom::Time::from_nanoseconds(static_cast<std::int64_t>(std::llround(seconds * 1e9)));
}

crom::Time at_ns(std::int64_t nanoseconds) {return crom::Time::from_nanoseconds(nanoseconds);}

const double kNan = std::numeric_limits<double>::quiet_NaN();
const double kInf = std::numeric_limits<double>::infinity();

const VelocitySource kSources[] = {
  VelocitySource::CONTROLLER, VelocitySource::TAKEOVER, VelocitySource::OVERRIDE};

// Every component of a twist.
struct Axis
{
  Vector3 Twist::* part;
  double Vector3::* component;
};
const Axis kAxes[] = {
  {&Twist::linear, &Vector3::x}, {&Twist::linear, &Vector3::y}, {&Twist::linear, &Vector3::z},
  {&Twist::angular, &Vector3::x}, {&Twist::angular, &Vector3::y}, {&Twist::angular, &Vector3::z}};

}  // namespace

class CommandGuardTest : public ::testing::Test
{
protected:
  // A guard configured with these parameters. What CROM takes as no parameter (NaN) is
  // refused before there is a node: false too.
  bool configure(double cmd_timeout, double keepalive_period = 0.0)
  {
    node_.reset();
    try {
      node_ = std::make_unique<crom::Component>(
        "guard_test_node", "/", Parameters().set("cmd_timeout", cmd_timeout)
        .set("cmd_vel_keepalive_period", keepalive_period).arguments());
      guard_.declare_parameters(*node_);
    } catch (const std::exception & e) {
      refused_ = e.what();
      return false;
    }
    // As the controller node: its diagnostic declared when it configures.
    easynav::safety::CommandGuard::declare(controller_);
    return guard_.configure(*node_);
  }

  // One RT cycle of the velocity output, as ControllerNode runs it.
  VelocityMux::Selection step(crom::Time now)
  {
    controller_.begin_cycle();
    discarded_ = guard_.discard_non_finite(controller_);
    auto selection = guard_.supervise(mux_.select(controller_), now);
    changed_ = guard_.report(controller_, discarded_, selection.fresh);
    return selection;
  }
  VelocityMux::Selection step(double t) {return step(at(t));}

  void propose(VelocitySource source, const TwistStamped & c)
  {
    easynav::velocity_command::propose(
      source == VelocitySource::CONTROLLER ? controller_ : recovery_, source, c);
  }

  bool pending(VelocitySource source)
  {
    reader_.begin_cycle();
    return easynav::velocity_command::peek(reader_, source).has_value();
  }

  std::optional<DiagnosticStatus> diagnostic()
  {
    reader_.begin_cycle();
    if (!reader_.has("diagnostics.cmd_vel")) {return std::nullopt;}
    return reader_.get<DiagnosticStatus>("diagnostics.cmd_vel");
  }

  std::vector<std::string> diagnostics_group()
  {
    reader_.begin_cycle();
    return reader_.get_group_keys("diagnostics");
  }

  easynav::testing::Domain domain_;
  std::unique_ptr<crom::Component> node_;
  std::string refused_;
  easynav::safety::CommandGuard guard_;
  VelocityMux mux_;
  // The navigation state as each part of EasyNav writes it.
  easynav::NavState state_;
  easynav::NavState controller_ {state_.view("controller_node")};
  easynav::NavState recovery_ {state_.view("recovery_manager_node")};
  easynav::NavState goals_ {state_.view("goal_manager")};
  easynav::NavState system_ {state_.view("system_node")};
  easynav::NavState reader_ {state_.view("test")};
  bool discarded_ {false};
  bool changed_ {false};
};

// ─── Timeout ─────────────────────────────────────────────────────────────────────────────────

TEST_F(CommandGuardTest, AHeldNonZeroTargetIsZeroedAfterTheTimeout)
{
  ASSERT_TRUE(configure(0.5));

  propose(VelocitySource::CONTROLLER, cmd(0.5));
  EXPECT_EQ(step(10.0).choice, VelocityMux::Choice::CONTROLLER);

  auto sel = step(10.3);
  EXPECT_DOUBLE_EQ(sel.cmd.twist.linear.x, 0.5);
  EXPECT_FALSE(guard_.timed_out());

  // Exactly at the timeout: still kept.
  sel = step(10.5);
  EXPECT_DOUBLE_EQ(sel.cmd.twist.linear.x, 0.5);
  EXPECT_FALSE(guard_.timed_out());

  sel = step(10.51);
  EXPECT_DOUBLE_EQ(sel.cmd.twist.linear.x, 0.0);
  EXPECT_TRUE(sel.fresh) << "the new zero target must be published";
  EXPECT_TRUE(sel.smooth) << "it must brake within the limits";
  EXPECT_TRUE(guard_.timed_out());

  // Stays timed out, without a new target each cycle.
  for (double t = 10.6; t < 12.0; t += 0.1) {
    sel = step(t);
    EXPECT_FALSE(sel.fresh);
    EXPECT_DOUBLE_EQ(sel.cmd.twist.linear.x, 0.0);
    EXPECT_TRUE(guard_.timed_out());
  }

  // A new command ends it, and the timeout counts again from it.
  propose(VelocitySource::CONTROLLER, cmd(0.3));
  sel = step(12.0);
  EXPECT_DOUBLE_EQ(sel.cmd.twist.linear.x, 0.3);
  EXPECT_FALSE(guard_.timed_out());
  EXPECT_DOUBLE_EQ(step(12.4).cmd.twist.linear.x, 0.3);
  EXPECT_DOUBLE_EQ(step(12.6).cmd.twist.linear.x, 0.0);
  EXPECT_TRUE(guard_.timed_out());
}

TEST_F(CommandGuardTest, TheTimeoutIsExactToTheNanosecond)
{
  // Kept up to the timeout itself, zeroed one nanosecond later: whatever the timeout.
  // (Timeouts that are exact in binary, so the comparison in seconds is exact too.)
  for (const std::int64_t timeout_ns : {31250000LL, 250000000LL, 500000000LL, 2000000000LL}) {
    ASSERT_TRUE(configure(static_cast<double>(timeout_ns) * 1e-9));
    mux_.reset();
    const std::int64_t start = 7000000000LL;
    propose(VelocitySource::CONTROLLER, cmd(0.5));
    step(at_ns(start));
    EXPECT_DOUBLE_EQ(step(at_ns(start + timeout_ns - 1)).cmd.twist.linear.x, 0.5) << timeout_ns;
    EXPECT_DOUBLE_EQ(step(at_ns(start + timeout_ns)).cmd.twist.linear.x, 0.5) << timeout_ns;
    EXPECT_FALSE(guard_.timed_out()) << timeout_ns;
    const auto sel = step(at_ns(start + timeout_ns + 1));
    EXPECT_DOUBLE_EQ(sel.cmd.twist.linear.x, 0.0) << timeout_ns;
    EXPECT_TRUE(sel.fresh) << timeout_ns;
    EXPECT_TRUE(guard_.timed_out()) << timeout_ns;
  }
}

TEST_F(CommandGuardTest, ATargetInAnyAxisTimesOutAndIsZeroedWhole)
{
  ASSERT_TRUE(configure(0.5));
  for (const auto & axis : kAxes) {
    for (const double value : {0.2, -0.2, 1e-9}) {
      guard_.reset();
      mux_.reset();
      auto c = cmd(0.0);
      c.header.frame_id = "base_link";
      c.twist.*axis.part.*axis.component = value;
      propose(VelocitySource::CONTROLLER, c);
      step(1.0);
      EXPECT_EQ(step(1.5).cmd.twist, c.twist);
      const auto sel = step(1.6);
      EXPECT_TRUE(guard_.timed_out());
      EXPECT_EQ(sel.cmd.twist, Twist());
      EXPECT_EQ(sel.cmd.header.frame_id, "base_link") << "the stop keeps the header";
    }
  }
}

TEST_F(CommandGuardTest, AZeroTargetNeverTimesOut)
{
  ASSERT_TRUE(configure(0.1));

  step(0.0);  // Nothing ever proposed.
  step(100.0);
  EXPECT_FALSE(guard_.timed_out());

  propose(VelocitySource::CONTROLLER, cmd(0.0));  // A zero command, then silence.
  step(100.0);
  step(200.0);
  EXPECT_FALSE(guard_.timed_out());
  EXPECT_FALSE(diagnostic()) << "nothing to report";
}

TEST_F(CommandGuardTest, ZeroTimeoutDisablesIt)
{
  ASSERT_TRUE(configure(0.0));
  propose(VelocitySource::CONTROLLER, cmd(0.5));
  step(0.0);
  EXPECT_DOUBLE_EQ(step(1000.0).cmd.twist.linear.x, 0.5);
  EXPECT_FALSE(guard_.timed_out());
}

TEST_F(CommandGuardTest, ZeroTimeoutHoldsTheCommandOfAnySourceForEver)
{
  ASSERT_TRUE(configure(0.0));
  double t = 0.0;
  for (const auto source : kSources) {
    propose(source, cmd(0.4));
    step(t);
    for (const double later : {0.001, 1.0, 3600.0, 1e6}) {
      const auto sel = step(t + later);
      EXPECT_DOUBLE_EQ(sel.cmd.twist.linear.x, 0.4);
      EXPECT_FALSE(sel.fresh);
      EXPECT_FALSE(guard_.timed_out());
    }
    t += 2e6;
  }
  EXPECT_FALSE(diagnostic());
}

TEST_F(CommandGuardTest, AnySourceKeepsTheCommandAlive)
{
  ASSERT_TRUE(configure(0.5));

  propose(VelocitySource::CONTROLLER, cmd(0.5));
  step(0.0);
  propose(VelocitySource::TAKEOVER, cmd(-0.1));
  step(0.4);
  propose(VelocitySource::OVERRIDE, cmd(0.2));
  step(0.8);

  EXPECT_DOUBLE_EQ(step(1.2).cmd.twist.linear.x, 0.2);
  EXPECT_FALSE(guard_.timed_out());
  EXPECT_DOUBLE_EQ(step(1.31).cmd.twist.linear.x, 0.0);
  EXPECT_TRUE(guard_.timed_out());
}

TEST_F(CommandGuardTest, EachSourceAloneTimesOutAndEndsATimeout)
{
  ASSERT_TRUE(configure(0.5));
  double t = 0.0;
  for (const auto source : kSources) {
    propose(source, cmd(0.5));
    step(t);
    EXPECT_FALSE(guard_.timed_out()) << "a new command ends the timeout of before";
    EXPECT_DOUBLE_EQ(step(t + 0.5).cmd.twist.linear.x, 0.5);
    const auto sel = step(t + 0.6);
    EXPECT_DOUBLE_EQ(sel.cmd.twist.linear.x, 0.0);
    EXPECT_TRUE(sel.smooth) << "braked within the limits, an override too";
    EXPECT_TRUE(guard_.timed_out());
    t += 10.0;
  }
}

TEST_F(CommandGuardTest, PauseWhileTimedOutCommandsZero)
{
  ASSERT_TRUE(configure(0.1));

  propose(VelocitySource::CONTROLLER, cmd(0.5));
  step(0.0);
  step(1.0);
  ASSERT_TRUE(guard_.timed_out());

  goals_.set("navigation_paused", true);
  const auto sel = step(1.1);
  EXPECT_EQ(sel.choice, VelocityMux::Choice::PAUSED);
  EXPECT_DOUBLE_EQ(sel.cmd.twist.linear.x, 0.0);
  EXPECT_TRUE(guard_.timed_out()) << "pausing is not a new command";
}

TEST_F(CommandGuardTest, InhibitedMotionEndsTheTimeoutWithItsStop)
{
  // The stop of inhibited motion is a new target (zero): nothing is left to time out.
  ASSERT_TRUE(configure(0.1));
  propose(VelocitySource::CONTROLLER, cmd(0.5));
  step(0.0);
  system_.set(easynav::kInhibitMotionKey, true);
  auto sel = step(0.05);
  EXPECT_EQ(sel.choice, VelocityMux::Choice::INHIBITED);
  EXPECT_TRUE(sel.fresh);
  for (const double t : {0.2, 1.0, 50.0}) {
    sel = step(t);
    EXPECT_EQ(sel.cmd.twist, Twist());
    EXPECT_FALSE(guard_.timed_out());
  }
  EXPECT_FALSE(diagnostic());
}

TEST_F(CommandGuardTest, AfterTheClockJumpsBackTheTimeoutCountsFromTheJump)
{
  // E.g. a simulation restarted.
  ASSERT_TRUE(configure(0.5));

  propose(VelocitySource::CONTROLLER, cmd(0.5));
  step(100.0);

  // Not stopped by the jump itself...
  EXPECT_DOUBLE_EQ(step(1.0).cmd.twist.linear.x, 0.5);
  EXPECT_DOUBLE_EQ(step(1.5).cmd.twist.linear.x, 0.5);
  // ...but not held until the clock catches up (~99 s) either.
  EXPECT_DOUBLE_EQ(step(1.51).cmd.twist.linear.x, 0.0);
  EXPECT_TRUE(guard_.timed_out());
}

TEST_F(CommandGuardTest, RepeatedJumpsBackStillTimeOut)
{
  ASSERT_TRUE(configure(0.5));

  propose(VelocitySource::CONTROLLER, cmd(0.5));
  step(100.0);
  step(50.0);
  step(10.0);
  EXPECT_DOUBLE_EQ(step(10.4).cmd.twist.linear.x, 0.5);
  EXPECT_DOUBLE_EQ(step(10.6).cmd.twist.linear.x, 0.0);
}

TEST_F(CommandGuardTest, ACommandAfterTheJumpRestartsTheTimeout)
{
  ASSERT_TRUE(configure(0.5));

  propose(VelocitySource::CONTROLLER, cmd(0.5));
  step(100.0);
  propose(VelocitySource::CONTROLLER, cmd(0.3));
  EXPECT_EQ(step(2.0).choice, VelocityMux::Choice::CONTROLLER);
  EXPECT_DOUBLE_EQ(step(2.4).cmd.twist.linear.x, 0.3);
  EXPECT_DOUBLE_EQ(step(2.6).cmd.twist.linear.x, 0.0);
}

TEST_F(CommandGuardTest, WhenToldTheTimeStartedAgainTheTimeoutCountsFromThen)
{
  // What crom::Cycle::time_reset() says: also a jump forward (a recording played from later).
  ASSERT_TRUE(configure(0.5));
  for (const double jump_to : {1.0, 99.9, 100.2, 5000.0}) {
    guard_.reset();
    mux_.reset();
    propose(VelocitySource::CONTROLLER, cmd(0.5));
    step(100.0);
    step(100.1);

    guard_.time_reset(at(jump_to));
    EXPECT_DOUBLE_EQ(step(jump_to).cmd.twist.linear.x, 0.5) << "not stopped by the jump";
    EXPECT_DOUBLE_EQ(step(jump_to + 0.5).cmd.twist.linear.x, 0.5) << jump_to;
    EXPECT_FALSE(guard_.timed_out()) << jump_to;
    EXPECT_DOUBLE_EQ(step(jump_to + 0.51).cmd.twist.linear.x, 0.0) << jump_to;
    EXPECT_TRUE(guard_.timed_out()) << jump_to;
  }

  // With nothing followed there is nothing to count; timed out, it stays so.
  guard_.reset();
  mux_.reset();
  guard_.time_reset(at(3.0));
  step(3.0);
  step(30.0);
  EXPECT_FALSE(guard_.timed_out());
  propose(VelocitySource::CONTROLLER, cmd(0.5));
  step(40.0);
  step(41.0);
  ASSERT_TRUE(guard_.timed_out());
  guard_.time_reset(at(2.0));
  EXPECT_DOUBLE_EQ(step(2.0).cmd.twist.linear.x, 0.0);
  EXPECT_TRUE(guard_.timed_out());
}

TEST_F(CommandGuardTest, ResetForgetsTheTimeout)
{
  ASSERT_TRUE(configure(0.1));

  propose(VelocitySource::CONTROLLER, cmd(0.5));
  step(0.0);
  step(1.0);
  ASSERT_TRUE(guard_.timed_out());

  guard_.reset();
  mux_.reset();
  EXPECT_FALSE(guard_.timed_out());
  EXPECT_DOUBLE_EQ(step(2.0).cmd.twist.linear.x, 0.0);
  EXPECT_FALSE(guard_.timed_out());
}

// ─── Non-finite commands ────────────────────────────────────────────────────────────────────

TEST_F(CommandGuardTest, NonFiniteProposalsAreDiscarded)
{
  ASSERT_TRUE(configure(0.0));

  propose(VelocitySource::CONTROLLER, cmd(0.5));
  step(0.0);

  // A NaN from the controller: discarded, the last valid target is kept.
  propose(VelocitySource::CONTROLLER, cmd(std::nan("")));
  auto sel = step(0.01);
  EXPECT_TRUE(discarded_);
  EXPECT_EQ(sel.choice, VelocityMux::Choice::NONE);
  EXPECT_FALSE(sel.fresh);
  EXPECT_DOUBLE_EQ(sel.cmd.twist.linear.x, 0.5);

  // An infinite override in any axis falls back to the next valid source.
  auto inf = cmd(0.0);
  inf.twist.angular.z = std::numeric_limits<double>::infinity();
  propose(VelocitySource::OVERRIDE, inf);
  propose(VelocitySource::CONTROLLER, cmd(0.2));
  sel = step(0.02);
  EXPECT_TRUE(discarded_);
  EXPECT_EQ(sel.choice, VelocityMux::Choice::CONTROLLER);
  EXPECT_DOUBLE_EQ(sel.cmd.twist.linear.x, 0.2);

  auto nan_y = cmd(0.0);
  nan_y.twist.linear.y = std::nan("");
  propose(VelocitySource::TAKEOVER, nan_y);
  sel = step(0.03);
  EXPECT_TRUE(discarded_);
  EXPECT_EQ(sel.choice, VelocityMux::Choice::NONE);

  // Valid again: nothing discarded.
  propose(VelocitySource::CONTROLLER, cmd(0.1));
  sel = step(0.04);
  EXPECT_FALSE(discarded_);
  EXPECT_EQ(sel.choice, VelocityMux::Choice::CONTROLLER);
}

TEST_F(CommandGuardTest, ANonFiniteValueInAnyAxisOfAnySourceIsDiscarded)
{
  ASSERT_TRUE(configure(0.0));
  double t = 0.0;
  for (const auto source : kSources) {
    for (const auto & axis : kAxes) {
      for (const double value : {kNan, kInf, -kInf}) {
        // A valid target of the controller, and then the bad proposal alone.
        propose(VelocitySource::CONTROLLER, cmd(0.5));
        ASSERT_EQ(step(t += 0.01).choice, VelocityMux::Choice::CONTROLLER);
        auto bad = cmd(0.3);
        bad.twist.*axis.part.*axis.component = value;
        propose(source, bad);
        const auto sel = step(t += 0.01);
        EXPECT_TRUE(discarded_);
        EXPECT_EQ(sel.choice, VelocityMux::Choice::NONE);
        EXPECT_FALSE(sel.fresh);
        EXPECT_EQ(sel.cmd.twist, cmd(0.5).twist) << "the last valid target is kept";
        EXPECT_FALSE(pending(source)) << "taken: it does not come back";

        // Nothing of it is left for the next cycle.
        const auto next = step(t += 0.01);
        EXPECT_FALSE(discarded_);
        EXPECT_EQ(next.cmd.twist, cmd(0.5).twist);
      }
    }
  }
}

TEST_F(CommandGuardTest, ADiscardedProposalLeavesTheOtherSourcesAsTheyAre)
{
  ASSERT_TRUE(configure(0.0));
  const double values[] = {0.5, -0.1, 0.2};  // controller, takeover, override
  const VelocityMux::Choice choices[] = {
    VelocityMux::Choice::CONTROLLER, VelocityMux::Choice::TAKEOVER, VelocityMux::Choice::OVERRIDE};
  double t = 0.0;
  // Every combination of sources proposing, and of which of them are not finite.
  for (int proposing = 1; proposing < 8; ++proposing) {
    for (int bad = 0; bad < 8; ++bad) {
      if ((bad & ~proposing) != 0) {continue;}
      mux_.reset();
      for (int i = 0; i < 3; ++i) {
        if ((proposing & (1 << i)) == 0) {continue;}
        propose(kSources[i], cmd((bad & (1 << i)) != 0 ? kNan : values[i]));
      }
      const auto sel = step(t += 0.01);
      EXPECT_EQ(discarded_, bad != 0) << proposing << " " << bad;
      // The valid one of most priority.
      int best = -1;
      for (int i = 0; i < 3; ++i) {
        if ((proposing & (1 << i)) != 0 && (bad & (1 << i)) == 0) {best = i;}
      }
      if (best < 0) {
        EXPECT_EQ(sel.choice, VelocityMux::Choice::NONE) << proposing << " " << bad;
        EXPECT_FALSE(sel.fresh);
        EXPECT_EQ(sel.cmd.twist, Twist());
      } else {
        EXPECT_EQ(sel.choice, choices[best]) << proposing << " " << bad;
        EXPECT_TRUE(sel.fresh);
        EXPECT_DOUBLE_EQ(sel.cmd.twist.linear.x, values[best]);
        EXPECT_EQ(sel.smooth, best != 2) << "an override is not smoothed";
      }
      for (const auto source : kSources) {
        EXPECT_FALSE(pending(source)) << "everything proposed was taken";
      }
    }
  }
}

TEST_F(CommandGuardTest, WithNothingValidEverTheTargetStaysZero)
{
  ASSERT_TRUE(configure(0.5));
  for (int i = 0; i < 20; ++i) {
    propose(kSources[i % 3], cmd(i % 2 == 0 ? kNan : -kInf));
    const auto sel = step(0.1 * i);
    EXPECT_TRUE(discarded_);
    EXPECT_EQ(sel.cmd.twist, Twist());
    EXPECT_FALSE(sel.fresh);
    EXPECT_FALSE(guard_.timed_out()) << "nothing was ever followed";
  }
  ASSERT_TRUE(diagnostic());
  EXPECT_EQ(diagnostic()->level, DiagnosticStatus::ERROR);
  EXPECT_NE(diagnostic()->message.find("Non-finite"), std::string::npos);
}

TEST_F(CommandGuardTest, NonFiniteProposalsWhilePausedOrInhibitedAreDiscardedToo)
{
  ASSERT_TRUE(configure(0.0));
  goals_.set("navigation_paused", true);
  propose(VelocitySource::CONTROLLER, cmd(kNan));
  auto sel = step(0.0);
  EXPECT_TRUE(discarded_);
  EXPECT_EQ(sel.choice, VelocityMux::Choice::PAUSED);
  EXPECT_FALSE(sel.fresh) << "as if the controller had said nothing";
  EXPECT_EQ(sel.cmd.twist, Twist());

  goals_.set("navigation_paused", false);
  system_.set(easynav::kInhibitMotionKey, true);
  propose(VelocitySource::OVERRIDE, cmd(kInf));
  sel = step(0.1);
  EXPECT_TRUE(discarded_);
  EXPECT_EQ(sel.choice, VelocityMux::Choice::INHIBITED);
  EXPECT_EQ(sel.cmd.twist, Twist());
}

TEST_F(CommandGuardTest, OnlyNonFiniteProposalsEndInATimeout)
{
  // A controller producing only NaN is as silent as one producing nothing.
  ASSERT_TRUE(configure(0.5));

  propose(VelocitySource::CONTROLLER, cmd(0.5));
  step(0.0);

  VelocityMux::Selection sel;
  for (double t = 0.1; t < 1.0; t += 0.1) {
    propose(VelocitySource::CONTROLLER, cmd(std::nan("")));
    sel = step(t);
  }
  EXPECT_TRUE(guard_.timed_out());
  EXPECT_TRUE(discarded_);
  EXPECT_DOUBLE_EQ(sel.cmd.twist.linear.x, 0.0);
}

TEST_F(CommandGuardTest, ANonFiniteProposalNeitherRenewsTheCommandNorEndsATimeout)
{
  ASSERT_TRUE(configure(0.5));
  for (const auto source : kSources) {
    guard_.reset();
    mux_.reset();
    propose(VelocitySource::CONTROLLER, cmd(0.5));
    step(0.0);
    propose(source, cmd(kInf));
    EXPECT_DOUBLE_EQ(step(0.4).cmd.twist.linear.x, 0.5);
    // Counted from the valid one, not from the discarded one.
    EXPECT_DOUBLE_EQ(step(0.5).cmd.twist.linear.x, 0.5);
    EXPECT_DOUBLE_EQ(step(0.51).cmd.twist.linear.x, 0.0);
    ASSERT_TRUE(guard_.timed_out());
    propose(source, cmd(kNan));
    const auto sel = step(0.6);
    EXPECT_TRUE(guard_.timed_out());
    EXPECT_EQ(sel.cmd.twist, Twist());
    EXPECT_FALSE(sel.fresh);
  }
}

// ─── New controller commands ────────────────────────────────────────────────────────────────

TEST_F(CommandGuardTest, OnlyNewControllerCommandsAreProposed)
{
  ASSERT_TRUE(configure(0.5));
  auto c = cmd(0.5);
  c.header.stamp = easynav::to_stamp(at(1.0));

  EXPECT_TRUE(guard_.is_new(c));
  EXPECT_FALSE(guard_.is_new(c)) << "same stamp, same value";

  c.header.stamp = easynav::to_stamp(at(1.1));
  EXPECT_TRUE(guard_.is_new(c)) << "a new stamp";
  c.twist.linear.x = 0.4;
  EXPECT_TRUE(guard_.is_new(c)) << "a new value, same stamp";
  EXPECT_FALSE(guard_.is_new(c));

  guard_.reset();
  EXPECT_TRUE(guard_.is_new(c)) << "forgotten on reset";
}

TEST_F(CommandGuardTest, AfterAStopNeitherItNorTheCommandBeforeItIsNew)
{
  ASSERT_TRUE(configure(0.5));
  auto moving = cmd(0.5);
  moving.header.stamp = easynav::to_stamp(at(1.0));
  auto stop = cmd(0.0);
  stop.header.stamp = easynav::to_stamp(at(2.0));
  ASSERT_TRUE(guard_.is_new(moving));

  guard_.stopped(stop);
  EXPECT_FALSE(guard_.is_new(moving)) << "a frozen controller";
  EXPECT_FALSE(guard_.is_new(stop));
  // Stopped twice (deactivated, then shut down): the same.
  guard_.stopped(stop);
  EXPECT_FALSE(guard_.is_new(moving));

  // It commands again: from then on, what it had before the stop is as new as any other.
  auto again = moving;
  again.header.stamp = easynav::to_stamp(at(3.0));
  EXPECT_TRUE(guard_.is_new(again)) << "the same speed, stamped now";
  EXPECT_FALSE(guard_.is_new(again));
  EXPECT_TRUE(guard_.is_new(moving));

  // A time that starts again, and a reset, forget it.
  guard_.stopped(stop);
  guard_.forget_command();
  EXPECT_TRUE(guard_.is_new(moving));
  guard_.stopped(stop);
  guard_.reset();
  EXPECT_TRUE(guard_.is_new(moving));

  // Stopped before it ever commanded: its first command is new.
  guard_.reset();
  guard_.stopped(stop);
  EXPECT_TRUE(guard_.is_new(moving));
}

TEST_F(CommandGuardTest, AChangeInAnyFieldMakesACommandNew)
{
  ASSERT_TRUE(configure(0.5));
  auto c = cmd(0.5);
  ASSERT_TRUE(guard_.is_new(c));
  for (const auto & axis : kAxes) {
    c.twist.*axis.part.*axis.component += 0.1;
    EXPECT_TRUE(guard_.is_new(c));
    EXPECT_FALSE(guard_.is_new(c));
  }
  c.header.frame_id = "base_link";
  EXPECT_TRUE(guard_.is_new(c));
  c.header.stamp.nanosec += 1;
  EXPECT_TRUE(guard_.is_new(c));
  EXPECT_FALSE(guard_.is_new(c));
  // Back to one seen before the last: new again, only the last is remembered.
  EXPECT_TRUE(guard_.is_new(cmd(0.5)));
  EXPECT_TRUE(guard_.is_new(c));

  // The time started again: the same command is of another time.
  guard_.forget_command();
  EXPECT_TRUE(guard_.is_new(c));
  EXPECT_FALSE(guard_.is_new(c));
}

TEST_F(CommandGuardTest, ForgettingTheCommandKeepsTheTimeoutAndTheKeepalive)
{
  ASSERT_TRUE(configure(0.5, 0.1));
  propose(VelocitySource::CONTROLLER, cmd(0.5));
  step(1.0);
  guard_.published(at(1.0));
  guard_.forget_command();
  EXPECT_FALSE(guard_.keepalive_due(at(1.05)));
  EXPECT_DOUBLE_EQ(step(1.5).cmd.twist.linear.x, 0.5);
  EXPECT_DOUBLE_EQ(step(1.51).cmd.twist.linear.x, 0.0);
}

// ─── Parameters and output options ──────────────────────────────────────────────────────────

TEST_F(CommandGuardTest, InvalidParametersAreRejected)
{
  const double inf = std::numeric_limits<double>::infinity();
  for (const auto & [timeout, keepalive] : std::vector<std::pair<double, double>>{
    {-0.1, 0.0}, {std::nan(""), 0.0}, {inf, 0.0}, {0.5, -1.0}, {0.5, std::nan("")},
    {0.5, inf}, {-inf, 0.0}, {0.5, -inf}, {-1e-9, 0.0}, {0.5, -1e-9}})
  {
    EXPECT_FALSE(configure(timeout, keepalive)) << timeout << " " << keepalive;
  }
  EXPECT_TRUE(configure(0.0, 0.0));
  EXPECT_TRUE(configure(0.5, 0.1));
  EXPECT_DOUBLE_EQ(guard_.cmd_timeout(), 0.5);
  EXPECT_DOUBLE_EQ(guard_.keepalive_period(), 0.1);
}

TEST_F(CommandGuardTest, AnInvalidParameterIsSaidAndCorrectedItConfigures)
{
  easynav::testing::LogCapture log;
  EXPECT_FALSE(configure(-0.1, 0.0));
  EXPECT_EQ(
    log.count({"cmd_timeout (-0.1", "cmd_vel_keepalive_period (0.0", "finite and >= 0"}, "ERROR"),
    1u);
  // Corrected while it runs, the same node configures.
  node_->param("cmd_timeout", 0.5).set(0.2);
  EXPECT_TRUE(guard_.configure(*node_));
  EXPECT_DOUBLE_EQ(guard_.cmd_timeout(), 0.2);
  // And made wrong again, it does not.
  node_->param("cmd_vel_keepalive_period", 0.0).set(-2.0);
  EXPECT_FALSE(guard_.configure(*node_));

  // What is not a number CROM does not take as a parameter: said by its name.
  EXPECT_FALSE(configure(kNan));
  EXPECT_NE(refused_.find("'cmd_timeout'"), std::string::npos) << refused_;
  EXPECT_FALSE(configure(0.5, kNan));
  EXPECT_NE(refused_.find("'cmd_vel_keepalive_period'"), std::string::npos) << refused_;
}

TEST_F(CommandGuardTest, TheDefaultsAreHalfASecondAndNoKeepalive)
{
  node_ = std::make_unique<crom::Component>("guard_test_node", "/", Parameters().arguments());
  guard_.declare_parameters(*node_);
  ASSERT_TRUE(guard_.configure(*node_));
  EXPECT_DOUBLE_EQ(guard_.cmd_timeout(), 0.5);
  EXPECT_DOUBLE_EQ(guard_.keepalive_period(), 0.0);
}

TEST_F(CommandGuardTest, TimeoutMustBeLongerThanTheControllerPeriod)
{
  ASSERT_TRUE(configure(0.5));
  EXPECT_FALSE(guard_.check_controller_period(0.5, "ctrl"));
  EXPECT_FALSE(guard_.check_controller_period(1.0, "ctrl"));
  EXPECT_TRUE(guard_.check_controller_period(0.49, "ctrl"));

  ASSERT_TRUE(configure(0.0));
  EXPECT_TRUE(guard_.check_controller_period(10.0, "ctrl")) << "no timeout, nothing to check";
}

TEST_F(CommandGuardTest, ATimeoutNotLongerThanThePeriodIsSaid)
{
  ASSERT_TRUE(configure(0.5));
  easynav::testing::LogCapture log;
  EXPECT_TRUE(guard_.check_controller_period(0.1, "ctrl"));
  EXPECT_EQ(log.count({"cmd_timeout"}, "ERROR"), 0u);
  EXPECT_FALSE(guard_.check_controller_period(0.5, "ctrl"));
  EXPECT_EQ(
    log.count({"cmd_timeout (0.5", "longer than the period of controller [ctrl] (0.5"}, "ERROR"),
    1u);
  // Not configured, it has nobody to say it through: it still answers.
  easynav::safety::CommandGuard alone;
  EXPECT_FALSE(alone.check_controller_period(0.5, "ctrl"));
  EXPECT_TRUE(alone.check_controller_period(0.4, "ctrl"));
}

TEST_F(CommandGuardTest, QosKeepsOnlyTheLatestCommandAndOffersADeadlineWithAKeepalive)
{
  // In CROM the deadline is said by the writer: how long each command is good for.
  ASSERT_TRUE(configure(0.5, 0.0));
  EXPECT_EQ(guard_.options().depth, 1u);
  EXPECT_EQ(guard_.options().valid_for, crom::Options().valid_for) << "the default: for ever";
  EXPECT_EQ(guard_.options().valid_for.count(), 0);

  ASSERT_TRUE(configure(0.5, 0.05));
  EXPECT_EQ(guard_.options().depth, 1u);
  EXPECT_EQ(guard_.options().valid_for, std::chrono::milliseconds(100));

  ASSERT_TRUE(configure(0.0, 1.5));
  EXPECT_EQ(guard_.options().valid_for, std::chrono::seconds(3));
}

// ─── Keepalive ──────────────────────────────────────────────────────────────────────────────

TEST_F(CommandGuardTest, KeepaliveIsDueEveryPeriodAfterThePublication)
{
  ASSERT_TRUE(configure(0.5, 0.1));
  EXPECT_TRUE(guard_.keepalive_due(at(5.0))) << "nothing published yet";

  guard_.published(at(5.0));
  EXPECT_FALSE(guard_.keepalive_due(at(5.0)));
  EXPECT_FALSE(guard_.keepalive_due(at(5.09)));
  EXPECT_TRUE(guard_.keepalive_due(at(5.1)));
  EXPECT_TRUE(guard_.keepalive_due(at(7.0)));

  guard_.reset();
  EXPECT_TRUE(guard_.keepalive_due(at(5.01))) << "forgotten on reset";
}

TEST_F(CommandGuardTest, TheKeepaliveIsExactToTheNanosecond)
{
  // 0.25 s and 2 s are exact in binary: so is the comparison with the period.
  for (const std::int64_t period_ns : {250000000LL, 2000000000LL}) {
    ASSERT_TRUE(configure(0.5, static_cast<double>(period_ns) * 1e-9));
    const std::int64_t start = 3000000000LL;
    guard_.published(at_ns(start));
    EXPECT_FALSE(guard_.keepalive_due(at_ns(start + 1)));
    EXPECT_FALSE(guard_.keepalive_due(at_ns(start + period_ns - 1)));
    EXPECT_TRUE(guard_.keepalive_due(at_ns(start + period_ns)));
    EXPECT_TRUE(guard_.keepalive_due(at_ns(start + period_ns + 1)));
    // Each publication starts the period again.
    guard_.published(at_ns(start + period_ns));
    EXPECT_FALSE(guard_.keepalive_due(at_ns(start + 2 * period_ns - 1)));
    EXPECT_TRUE(guard_.keepalive_due(at_ns(start + 2 * period_ns)));
  }
}

TEST_F(CommandGuardTest, KeepaliveIsDueRightAfterTheClockJumpsBack)
{
  ASSERT_TRUE(configure(0.5, 0.1));
  guard_.published(at(100.0));
  EXPECT_TRUE(guard_.keepalive_due(at(1.0))) << "not ~99 s later";
}

TEST_F(CommandGuardTest, KeepaliveIsDueWhenToldTheTimeStartedAgain)
{
  ASSERT_TRUE(configure(0.5, 0.1));
  guard_.published(at(100.0));
  ASSERT_FALSE(guard_.keepalive_due(at(100.01)));
  guard_.time_reset(at(100.02));
  EXPECT_TRUE(guard_.keepalive_due(at(100.02)));
  guard_.published(at(100.02));
  EXPECT_FALSE(guard_.keepalive_due(at(100.1)));
  EXPECT_TRUE(guard_.keepalive_due(at(100.12)));
}

TEST_F(CommandGuardTest, NoKeepaliveIfDisabled)
{
  ASSERT_TRUE(configure(0.5, 0.0));
  EXPECT_FALSE(guard_.keepalive_due(at(0.0)));
  guard_.published(at(0.0));
  EXPECT_FALSE(guard_.keepalive_due(at(1000.0)));
  guard_.time_reset(at(0.0));
  EXPECT_FALSE(guard_.keepalive_due(at(0.0)));
}

TEST_F(CommandGuardTest, TheKeepaliveDoesNotDependOnTheTimeout)
{
  // Timed out or with no timeout at all, the command is said again when due.
  for (const double timeout : {0.0, 0.2}) {
    ASSERT_TRUE(configure(timeout, 0.1));
    mux_.reset();
    propose(VelocitySource::CONTROLLER, cmd(0.5));
    step(1.0);
    guard_.published(at(1.0));
    step(2.0);
    EXPECT_EQ(guard_.timed_out(), timeout > 0.0);
    EXPECT_TRUE(guard_.keepalive_due(at(2.0)));
    guard_.published(at(2.0));
    EXPECT_FALSE(guard_.keepalive_due(at(2.05)));
    EXPECT_TRUE(guard_.keepalive_due(at(2.1)));
  }
}

// ─── Diagnostics ────────────────────────────────────────────────────────────────────────────

TEST_F(CommandGuardTest, DiagnosticIsWrittenOnlyAfterAProblemAndOnChanges)
{
  ASSERT_TRUE(configure(0.1));

  propose(VelocitySource::CONTROLLER, cmd(0.5));
  step(0.0);
  EXPECT_FALSE(diagnostic()) << "nothing to report while all is fine";

  step(1.0);  // Timed out.
  auto diag = diagnostic();
  ASSERT_TRUE(diag);
  EXPECT_EQ(diag->level, DiagnosticStatus::ERROR);
  EXPECT_EQ(diag->name, "cmd_vel");
  EXPECT_EQ(diag->hardware_id, "guard_test_node");
  EXPECT_NE(diag->message.find("0.1 s"), std::string::npos) << diag->message;
  const auto group = diagnostics_group();
  EXPECT_EQ(std::count(group.begin(), group.end(), "diagnostics.cmd_vel"), 1);

  propose(VelocitySource::CONTROLLER, cmd(std::nan("")));
  step(1.1);
  diag = diagnostic();
  ASSERT_TRUE(diag);
  EXPECT_EQ(diag->level, DiagnosticStatus::ERROR) << "still timed out";

  propose(VelocitySource::CONTROLLER, cmd(0.2));
  step(1.2);
  diag = diagnostic();
  ASSERT_TRUE(diag);
  EXPECT_EQ(diag->level, DiagnosticStatus::OK);

  propose(VelocitySource::CONTROLLER, cmd(std::nan("")));
  step(1.21);
  diag = diagnostic();
  ASSERT_TRUE(diag);
  EXPECT_EQ(diag->level, DiagnosticStatus::ERROR);
  EXPECT_NE(diag->message.find("Non-finite"), std::string::npos) << diag->message;

  // Writing it again does not duplicate the group entry.
  propose(VelocitySource::CONTROLLER, cmd(0.2));
  step(1.22);
  const auto keys = diagnostics_group();
  EXPECT_EQ(std::count(keys.begin(), keys.end(), "diagnostics.cmd_vel"), 1);
}

TEST_F(CommandGuardTest, AnErrorReportedBeforeAResetIsClearedAfterIt)
{
  // NavState outlives a reconfiguration: its ERROR must be cleared by the next OK.
  ASSERT_TRUE(configure(0.1));
  propose(VelocitySource::CONTROLLER, cmd(0.5));
  step(0.0);
  step(1.0);
  ASSERT_EQ(diagnostic()->level, DiagnosticStatus::ERROR);

  ASSERT_TRUE(guard_.configure(*node_));  // As on a new configure (resets).
  mux_.reset();
  EXPECT_EQ(diagnostic()->level, DiagnosticStatus::ERROR);

  propose(VelocitySource::CONTROLLER, cmd(0.3));
  step(2.0);
  EXPECT_EQ(diagnostic()->level, DiagnosticStatus::OK);
}

TEST_F(CommandGuardTest, TheReportSaysWhenItChangesAndIsLoggedOnce)
{
  ASSERT_TRUE(configure(0.1));
  easynav::testing::LogCapture log;
  EXPECT_EQ(guard_.status(), nullptr);

  propose(VelocitySource::CONTROLLER, cmd(0.5));
  step(0.0);
  EXPECT_FALSE(changed_);
  EXPECT_EQ(guard_.status(), nullptr) << "all fine: nothing reported";

  step(1.0);
  EXPECT_TRUE(changed_);
  ASSERT_NE(guard_.status(), nullptr);
  EXPECT_EQ(guard_.status()->level, DiagnosticStatus::ERROR);
  EXPECT_EQ(guard_.status()->message, "No new velocity command in 0.1 s: stopping");
  EXPECT_EQ(*guard_.status(), *diagnostic()) << "what is in the navigation state";
  for (double t = 1.1; t < 2.0; t += 0.1) {
    step(t);
    EXPECT_FALSE(changed_) << "the same report is not written again";
  }
  EXPECT_EQ(log.count({"No new velocity command in 0.1 s: stopping"}, "ERROR"), 1u);

  // Commands again, for many cycles: OK once.
  for (double t = 2.0; t < 2.05; t += 0.01) {
    propose(VelocitySource::CONTROLLER, cmd(0.2));
    step(t);
    EXPECT_EQ(changed_, t == 2.0);
  }
  EXPECT_EQ(guard_.status()->level, DiagnosticStatus::OK);
  EXPECT_EQ(guard_.status()->message, "Receiving velocity commands");
  EXPECT_EQ(log.count({"Receiving velocity commands"}, "INFO"), 1u);

  // Only NaN for many cycles, the target still held: discarded, said once.
  for (double t = 2.06; t < 2.1; t += 0.01) {
    propose(VelocitySource::CONTROLLER, cmd(kNan));
    step(t);
  }
  EXPECT_EQ(guard_.status()->message, "Non-finite velocity command discarded");
  EXPECT_EQ(log.count({"Non-finite velocity command discarded"}, "ERROR"), 1u);
  EXPECT_EQ(*guard_.status(), *diagnostic());

  // A cycle with nothing proposed and nothing wrong keeps the last report.
  step(2.11);
  EXPECT_FALSE(changed_);
  EXPECT_EQ(diagnostic()->level, DiagnosticStatus::ERROR);

  // From discarding to timed out: the report changes to the timeout.
  step(3.0);
  EXPECT_TRUE(changed_);
  EXPECT_EQ(diagnostic()->message, "No new velocity command in 0.1 s: stopping");
}

TEST_F(CommandGuardTest, TheTimeoutMessageSaysTheConfiguredTimeout)
{
  for (const auto & [timeout, text] : std::vector<std::pair<double, std::string>>{
    {0.05, "0.05 s"}, {0.5, "0.5 s"}, {2.0, "2 s"}})
  {
    ASSERT_TRUE(configure(timeout));
    mux_.reset();
    propose(VelocitySource::CONTROLLER, cmd(0.5));
    step(0.0);
    step(100.0);
    ASSERT_TRUE(diagnostic());
    EXPECT_EQ(diagnostic()->message, "No new velocity command in " + text + ": stopping");
  }
}
