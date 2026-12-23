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
/// \brief SafetyChannelMonitor, with chosen times.

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <string>
#include <thread>
#include <vector>

#include "gtest/gtest.h"

#include "easynav_common/testing/Domain.hpp"
#include "easynav_system/safety/SafetyChannelMonitor.hpp"

using easynav::safety::SafetyChannelMonitor;
using easynav::testing::Parameters;
using Condition = SafetyChannelMonitor::Condition;
using namespace std::chrono_literals;

namespace
{

SafetyChannelMonitor::Status status(
  bool stop, bool limited = false, double linear = 0.0, double angular = 0.0)
{
  SafetyChannelMonitor::Status msg;
  msg.protective_stop = stop;
  msg.speed_limited = limited;
  msg.max_linear_vel = linear;
  msg.max_angular_vel = angular;
  return msg;
}

const crom::Time t0 = crom::Time::from_nanoseconds(1'000'000'000'000);

crom::Duration ns(std::int64_t n) {return crom::Duration::from_nanoseconds(n);}

// A monitor with a timeout of half a second.
struct Monitor : SafetyChannelMonitor
{
  Monitor() {configure(0.5);}

  // Received as soon as it is published.
  void received_at(const Status & msg, crom::Time now) {received(msg, now, now);}
};

}  // namespace

TEST(SafetyChannelMonitorTest, WithoutStatusItIsAProtectiveStop)
{
  Monitor monitor;
  const auto evaluation = monitor.evaluate(t0);
  EXPECT_EQ(evaluation.condition, Condition::NO_STATUS);
  EXPECT_TRUE(evaluation.state.protective_stop);
  EXPECT_TRUE(evaluation.state.status_lost);
  EXPECT_FALSE(monitor.last_status());
}

TEST(SafetyChannelMonitorTest, AValidStatusIsAppliedAsIs)
{
  Monitor monitor;
  monitor.received_at(status(false), t0);
  auto evaluation = monitor.evaluate(t0 + 100ms);
  EXPECT_EQ(evaluation.condition, Condition::VALID);
  EXPECT_FALSE(evaluation.state.protective_stop);
  EXPECT_FALSE(evaluation.state.status_lost);
  EXPECT_TRUE(std::isinf(evaluation.state.max_linear_vel)) << "no speed limit";
  EXPECT_TRUE(std::isinf(evaluation.state.max_angular_vel));

  monitor.received_at(status(true), t0 + 200ms);
  evaluation = monitor.evaluate(t0 + 200ms);
  EXPECT_TRUE(evaluation.state.protective_stop);
  EXPECT_FALSE(evaluation.state.status_lost);
}

TEST(SafetyChannelMonitorTest, TheSpeedLimitOnlyAppliesWhenFlagged)
{
  Monitor monitor;
  monitor.received_at(status(false, false, 0.1, 0.2), t0);
  EXPECT_TRUE(std::isinf(monitor.evaluate(t0).state.max_linear_vel)) << "not speed_limited";

  monitor.received_at(status(false, true, 0.1, 0.2), t0);
  auto state = monitor.evaluate(t0).state;
  EXPECT_DOUBLE_EQ(state.max_linear_vel, 0.1);
  EXPECT_DOUBLE_EQ(state.max_angular_vel, 0.2);

  monitor.received_at(status(false, true, 0.0, 0.0), t0);  // Zero is a valid limit.
  state = monitor.evaluate(t0).state;
  EXPECT_EQ(monitor.evaluate(t0).condition, Condition::VALID);
  EXPECT_DOUBLE_EQ(state.max_linear_vel, 0.0);
}

TEST(SafetyChannelMonitorTest, AStatusIsValidUpToTheTimeoutAndStaleAfter)
{
  Monitor monitor;
  monitor.received_at(status(false), t0);

  EXPECT_EQ(monitor.evaluate(t0 + 500ms).condition, Condition::VALID) << "boundary";
  const auto stale = monitor.evaluate(t0 + 500ms + ns(1));
  EXPECT_EQ(stale.condition, Condition::STALE);
  EXPECT_TRUE(stale.state.protective_stop);
  EXPECT_TRUE(stale.state.status_lost);
  EXPECT_TRUE(std::isinf(stale.state.max_linear_vel));

  monitor.received_at(status(false), t0 + 600ms);  // Back.
  EXPECT_EQ(monitor.evaluate(t0 + 600ms).condition, Condition::VALID);
}

TEST(SafetyChannelMonitorTest, InvalidStatusesAreAProtectiveStop)
{
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  for (const auto & msg : {status(false, true, -0.1, 1.0), status(false, true, 1.0, -0.1),
      status(false, true, nan, 1.0), status(false, true, 1.0, nan), status(false, true, inf, 1.0),
      status(false, true, 1.0, inf), status(false, true, -inf, 1.0), status(true, true, nan, nan)})
  {
    Monitor monitor;
    monitor.received_at(msg, t0);
    const auto evaluation = monitor.evaluate(t0);
    EXPECT_EQ(evaluation.condition, Condition::INVALID);
    EXPECT_TRUE(evaluation.state.protective_stop);
    EXPECT_TRUE(evaluation.state.status_lost);
    EXPECT_TRUE(std::isinf(evaluation.state.max_linear_vel)) << "a bad limit is never applied";
    EXPECT_FALSE(SafetyChannelMonitor::invalid_reason(msg).empty());
    EXPECT_EQ(monitor.invalid_reason(), SafetyChannelMonitor::invalid_reason(msg));
  }
  EXPECT_TRUE(SafetyChannelMonitor::invalid_reason(status(false, false, nan, -1.0)).empty())
    << "the limits are ignored when not speed_limited";
  EXPECT_EQ(
    SafetyChannelMonitor::invalid_reason(status(false, true, 1.0, -0.5)),
    "max_angular_vel = -0.5 (speed_limited: >= 0)");
}

TEST(SafetyChannelMonitorTest, AValidStatusAfterAnInvalidOneIsApplied)
{
  Monitor monitor;
  monitor.received_at(status(false, true, -1.0, 1.0), t0);
  ASSERT_EQ(monitor.evaluate(t0).condition, Condition::INVALID);
  monitor.received_at(status(false), t0 + 10ms);
  EXPECT_EQ(monitor.evaluate(t0 + 10ms).condition, Condition::VALID);
  EXPECT_STREQ(monitor.invalid_reason(), "");
}

TEST(SafetyChannelMonitorTest, ConfigureForgetsTheLastStatus)
{
  Monitor monitor;
  monitor.received_at(status(false), t0);
  ASSERT_TRUE(monitor.last_status());

  monitor.configure(1.0);
  EXPECT_FALSE(monitor.last_status());
  EXPECT_EQ(monitor.evaluate(t0).condition, Condition::NO_STATUS);

  // An invalid one too.
  monitor.received_at(status(false, true, -1.0, 1.0), t0);
  monitor.configure(1.0);
  EXPECT_EQ(monitor.evaluate(t0).condition, Condition::NO_STATUS);
}

TEST(SafetyChannelMonitorTest, EvaluationsCompareByStateAndCondition)
{
  Monitor monitor;
  monitor.received_at(status(false, true, 0.3, 0.5), t0);
  const auto a = monitor.evaluate(t0);
  EXPECT_TRUE(a == monitor.evaluate(t0 + 100ms));
  monitor.received_at(status(false, true, 0.2, 0.5), t0 + 200ms);
  EXPECT_FALSE(a == monitor.evaluate(t0 + 200ms)) << "another speed limit";
  EXPECT_FALSE(a == monitor.evaluate(t0 + 2s)) << "stale";
}

// (Official: received() was called by another thread, under a mutex. Here the loop that
// evaluates is the one that receives: what crosses between threads is CROM's topic.)
TEST(SafetyChannelMonitorTest, ReceivingAndEvaluatingFromDifferentThreads)
{
  easynav::testing::Domain domain;
  crom::Component plc("plc", "/", Parameters().arguments());
  auto out = plc.connect_out<SafetyChannelMonitor::Status>("status");
  crom::Component node("system_node", "/", Parameters().arguments());
  auto in = node.connect_in<SafetyChannelMonitor::Status>("status");
  out.set(status(true, true, 0.0, 0.0));

  std::atomic<bool> done {false};
  std::thread sender([&] {
      for (int i = 0; i < 10000; ++i) {
        out.set(status(i % 2 == 0, true, i, 2.0 * i));
      }
      done = true;
    });
  SafetyChannelMonitor monitor;
  monitor.configure(10.0);
  int evaluated = 0;
  while (!done || evaluated < 100) {
    const auto * msg = in.get();
    ++evaluated;
    if (msg == nullptr) {
      ADD_FAILURE() << "there is one since the start";
      continue;
    }
    monitor.received(*msg, in.info()->stamp, crom::now());
    const auto evaluation = monitor.evaluate(crom::now());
    EXPECT_EQ(evaluation.condition, Condition::VALID);
    // Never a mix of two statuses.
    const double linear = evaluation.state.max_linear_vel;
    EXPECT_EQ(evaluation.state.max_angular_vel, 2.0 * linear);
    EXPECT_EQ(evaluation.state.protective_stop, static_cast<int>(linear) % 2 == 0);
  }
  sender.join();
}

// ─── Times that are not in order ─────────────────────────────────────────────────────────────

TEST(SafetyChannelMonitorTest, AStatusCountsFromWhenItWasPublished)
{
  // It waited 400 ms before it was found: 100 ms are left.
  Monitor monitor;
  monitor.received(status(false), t0, t0 + 400ms);
  EXPECT_EQ(monitor.evaluate(t0 + 400ms).condition, Condition::VALID);
  EXPECT_EQ(monitor.evaluate(t0 + 500ms).condition, Condition::VALID);
  EXPECT_EQ(monitor.evaluate(t0 + 501ms).condition, Condition::STALE);
  // Too old already when it is found: one left there by who is not publishing any more.
  monitor.received(status(false), t0, t0 + 10s);
  EXPECT_EQ(monitor.evaluate(t0 + 10s).condition, Condition::STALE);
}

TEST(SafetyChannelMonitorTest, AStampAheadOfNowGivesNoExtraTime)
{
  // Published while the cycle was starting, or a clock a little ahead: it counts from now.
  for (const auto ahead : {crom::Duration(ns(1)), crom::Duration(5ms), crom::Duration(500ms)}) {
    Monitor monitor;
    monitor.received(status(false), t0 + ahead, t0);
    EXPECT_EQ(monitor.evaluate(t0).condition, Condition::VALID) << ahead.seconds();
    EXPECT_EQ(monitor.evaluate(t0 + 500ms).condition, Condition::VALID) << ahead.seconds();
    EXPECT_EQ(monitor.evaluate(t0 + 501ms).condition, Condition::STALE) << ahead.seconds();
  }
}

TEST(SafetyChannelMonitorTest, AStampFurtherAheadThanTheTimeoutIsOfAnotherTime)
{
  Monitor monitor;
  monitor.received(status(false), t0 + 500ms + ns(1), t0);
  EXPECT_EQ(monitor.evaluate(t0).condition, Condition::STALE);
  // Not even when time gets there.
  EXPECT_EQ(monitor.evaluate(t0 + 501ms).condition, Condition::STALE);
  // One of now is good.
  monitor.received_at(status(false), t0 + 600ms);
  EXPECT_EQ(monitor.evaluate(t0 + 600ms).condition, Condition::VALID);
}

TEST(SafetyChannelMonitorTest, IfTimeGoesBackTheStatusOfBeforeIsLostForGood)
{
  // A simulator that starts again.
  Monitor monitor;
  monitor.received_at(status(false), t0);
  ASSERT_EQ(monitor.evaluate(t0).condition, Condition::VALID);
  EXPECT_EQ(monitor.evaluate(t0 - 10s).condition, Condition::STALE);
  EXPECT_EQ(monitor.evaluate(t0 + 1ms).condition, Condition::STALE) <<
    "not good again when time gets there";
  monitor.received_at(status(false), t0 - 9s);
  EXPECT_EQ(monitor.evaluate(t0 - 9s).condition, Condition::VALID);
}

TEST(SafetyChannelMonitorTest, AnOldStatusIsNotGoodAgainBecauseTimeGoesBack)
{
  Monitor monitor;
  monitor.received_at(status(false), t0);
  ASSERT_EQ(monitor.evaluate(t0 + 1s).condition, Condition::STALE);
  EXPECT_EQ(monitor.evaluate(t0 + 100ms).condition, Condition::STALE);
}

TEST(SafetyChannelMonitorTest, ThePublisherMaySayItIsNotGoodAnyMoreBeforeTheTimeout)
{
  Monitor monitor;
  monitor.expired();
  EXPECT_EQ(monitor.evaluate(t0).condition, Condition::NO_STATUS) << "nothing was received";
  monitor.received_at(status(false), t0);
  monitor.expired();
  EXPECT_EQ(monitor.evaluate(t0 + 1ms).condition, Condition::STALE);
  monitor.received_at(status(false), t0 + 2ms);
  EXPECT_EQ(monitor.evaluate(t0 + 2ms).condition, Condition::VALID);
}

TEST(SafetyChannelMonitorTest, WhatCannotBeReadIsInvalidUntilAValidStatusComes)
{
  Monitor monitor;
  monitor.received_at(status(false), t0);
  monitor.unreadable("too short");
  auto evaluation = monitor.evaluate(t0 + 1ms);
  EXPECT_EQ(evaluation.condition, Condition::INVALID);
  EXPECT_TRUE(evaluation.state.protective_stop);
  EXPECT_FALSE(monitor.last_status()) << "nothing is known of it";
  EXPECT_STREQ(monitor.invalid_reason(), "it cannot be read: too short");
  // However long what is said of it.
  monitor.unreadable(std::string(1000, 'x').c_str());
  EXPECT_LT(std::string(monitor.invalid_reason()).size(), 120u);
  EXPECT_EQ(monitor.evaluate(t0 + 2ms).condition, Condition::INVALID);

  monitor.received_at(status(false), t0 + 3ms);
  EXPECT_EQ(monitor.evaluate(t0 + 3ms).condition, Condition::VALID);
}

TEST(SafetyChannelMonitorTest, AFlappingStatusIsFollowedOneByOne)
{
  Monitor monitor;
  crom::Time now = t0;
  for (int i = 0; i < 1000; ++i) {
    now = now + 5ms;
    monitor.received_at(status(i % 2 == 0), now);
    const auto evaluation = monitor.evaluate(now);
    ASSERT_EQ(evaluation.condition, Condition::VALID) << i;
    ASSERT_EQ(evaluation.state.protective_stop, i % 2 == 0) << i;
  }
}
