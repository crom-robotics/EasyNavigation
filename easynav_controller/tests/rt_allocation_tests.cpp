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

// The velocity path of the real-time cycle allocates nothing once warm.

#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <limits>
#include <new>
#include <string>

#include "gtest/gtest.h"

#include "crom/geometry_msgs/msg/twist_stamped.hpp"

#include "easynav_common/testing/Domain.hpp"
#include "easynav_common/types/NavState.hpp"
#include "easynav_controller/VelocityMux.hpp"
#include "easynav_controller/VelocitySmoother.hpp"
#include "easynav_controller/safety/CommandGuard.hpp"
#include "easynav_core/RobotLimits.hpp"
#include "easynav_core/SafetyChannel.hpp"
#include "easynav_core/VelocityCommand.hpp"

namespace
{
std::atomic<bool> counting {false};
std::atomic<size_t> allocations {0};
}  // namespace

// Counts every allocation made while counting is on (this test binary only).
void * operator new(std::size_t size)
{
  if (counting) {++allocations;}
  if (void * p = std::malloc(size ? size : 1)) {return p;}
  throw std::bad_alloc();
}
// GCC (-O2) doesn't see that the replaced operator new uses malloc
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wmismatched-new-delete"
void operator delete(void * p) noexcept {std::free(p);}
void operator delete(void * p, std::size_t) noexcept {std::free(p);}
#pragma GCC diagnostic pop

namespace
{

// The navigation state as the controller node and the others have it, and the node's mux.
struct VelocityPath
{
  VelocityPath()
  {
    smoother.set_limits(easynav::RobotLimits{});
    controller_cmd.header.frame_id = "base_footprint";
    controller_cmd.twist.linear.x = 0.4;
    takeover_cmd = controller_cmd;
    takeover_cmd.twist.linear.x = -0.1;
  }

  // One RT cycle, as ControllerNode and a component taking over the motion run it.
  void cycle(bool with_takeover)
  {
    recovery.begin_cycle();
    if (with_takeover) {
      easynav::velocity_command::propose(
        recovery, easynav::VelocitySource::TAKEOVER, takeover_cmd);
    }
    // Reading the pending command without consuming it (as a safety check would).
    (void)easynav::velocity_command::peek(recovery, easynav::VelocitySource::CONTROLLER);
    node.begin_cycle();
    easynav::velocity_command::propose(
      node, easynav::VelocitySource::CONTROLLER, controller_cmd);
    node.begin_cycle();
    const auto selection = mux.select(node);
    (void)smoother.step(selection.cmd.twist, 0.005);
  }

  easynav::NavState state;
  easynav::NavState node {state.view("controller_node")};
  easynav::NavState recovery {state.view("recovery_manager_node")};
  easynav::NavState others {state.view("system_node")};
  easynav::VelocityMux mux;
  easynav::VelocitySmoother smoother;
  crom::geometry_msgs::msg::TwistStamped controller_cmd;
  crom::geometry_msgs::msg::TwistStamped takeover_cmd;
};

}  // namespace

TEST(RtAllocationTest, VelocityPathDoesNotAllocateOnceWarm)
{
  VelocityPath path;
  path.others.set("navigation_paused", false);

  // Warm-up: every NavState slot is created once (allowed, "at the start").
  for (int i = 0; i < 20; ++i) {
    path.cycle(true);
  }

  allocations = 0;
  counting = true;
  for (int i = 0; i < 1000; ++i) {
    path.cycle(i % 2 == 0);
  }
  counting = false;

  EXPECT_EQ(allocations.load(), 0u) << "allocations in 1000 RT cycles of the velocity path";
}

TEST(RtAllocationTest, PausedAndInhibitedPathDoesNotAllocateOnceWarm)
{
  VelocityPath path;
  // What the goal manager and the system write, and the mux reads, every RT cycle.
  // (Keys made once, as the code of a real-time cycle has them.)
  const std::string paused {"navigation_paused"};
  const std::string inhibited {easynav::kInhibitMotionKey};
  auto cycle = [&](int i) {
      path.others.set(paused, i % 3 == 0);
      path.others.set(inhibited, i % 5 == 0);
      path.cycle(i % 2 == 0);
    };
  for (int i = 0; i < 20; ++i) {
    cycle(i);
  }

  allocations = 0;
  counting = true;
  for (int i = 0; i < 1000; ++i) {
    cycle(i);
  }
  counting = false;

  EXPECT_EQ(allocations.load(), 0u) << "allocations in 1000 RT cycles paused and inhibited";
}

TEST(RtAllocationTest, SafetyChannelPathDoesNotAllocateOnceWarm)
{
  VelocityPath path;
  const easynav::RobotLimits configured;
  const std::string key {easynav::kSafetyStatusKey};
  // What the system writes and the controller node applies, every RT cycle: stops and speed
  // limits.
  auto cycle = [&](int i) {
      easynav::SafetyChannelState state;
      state.protective_stop = i % 3 == 0;
      state.max_linear_vel = (i % 2 == 0) ? 0.2 : std::numeric_limits<double>::infinity();
      path.others.set(key, state);
      path.node.begin_cycle();
      const auto & applied = path.node.get<easynav::SafetyChannelState>(key);
      path.smoother.set_limits(easynav::limited_by(configured, applied));
      path.cycle(i % 2 == 0);
    };
  for (int i = 0; i < 20; ++i) {
    cycle(i);
  }

  allocations = 0;
  counting = true;
  for (int i = 0; i < 1000; ++i) {
    cycle(i);
  }
  counting = false;

  EXPECT_EQ(allocations.load(), 0u) << "allocations in 1000 RT cycles with the safety channel";
}

TEST(RtAllocationTest, GuardedVelocityOutputDoesNotAllocateOnceWarm)
{
  // Timed out, discarding NaN, reporting: CommandGuard around the mux, as in ControllerNode.
  easynav::testing::Domain domain;
  crom::Component node(
    "rt_guard_node", "/",
    easynav::testing::Parameters().set("cmd_timeout", 0.1)
    .set("cmd_vel_keepalive_period", 0.5).arguments());
  easynav::safety::CommandGuard guard;
  guard.declare_parameters(node);
  ASSERT_TRUE(guard.configure(node));

  VelocityPath path;
  path.others.set("navigation_paused", false);
  auto nan_cmd = path.controller_cmd;
  nan_cmd.twist.linear.x = std::nan("");

  auto cycle = [&](std::int64_t seconds) {
      const crom::Time now = crom::Time::from_nanoseconds(seconds * 1000000000LL);
      path.node.begin_cycle();
      const bool discarded = guard.discard_non_finite(path.node);
      const auto selection = guard.supervise(path.mux.select(path.node), now);
      (void)guard.report(path.node, discarded, selection.fresh);
      if (guard.keepalive_due(now)) {guard.published(now);}
      (void)guard.is_new(path.controller_cmd);
      (void)guard.is_new(nan_cmd);
    };
  auto propose = [&](const crom::geometry_msgs::msg::TwistStamped & cmd) {
      easynav::velocity_command::propose(path.node, easynav::VelocitySource::CONTROLLER, cmd);
    };

  // Warm-up: slots created, a target held, timed out and reported once.
  propose(path.controller_cmd);
  cycle(0);
  cycle(1);
  propose(nan_cmd);
  cycle(2);
  ASSERT_TRUE(guard.timed_out());

  allocations = 0;
  counting = true;
  for (int i = 0; i < 1000; ++i) {
    if (i % 3 == 0) {
      propose(nan_cmd);
    }
    if (i == 500) {guard.time_reset(crom::Time::from_nanoseconds(0));}
    cycle(3 + i);
  }
  counting = false;

  EXPECT_TRUE(guard.timed_out());
  EXPECT_EQ(allocations.load(), 0u) << "allocations in 1000 timed-out/discarding RT cycles";
}

TEST(RtAllocationTest, TheReportOfTheGuardChangesWithoutAllocatingInTheNavigationState)
{
  // Not the log line (logging allocates, and is said once per change): the status it keeps
  // and writes. So the guard is not given a node to log through.
  easynav::safety::CommandGuard guard;
  VelocityPath path;
  // Each message once: the slot of the navigation state grows to the longest. In cycles, as
  // the real-time loop: the first ones find the keys there are.
  for (const bool discarded : {true, false, true}) {
    path.node.begin_cycle();
    (void)guard.report(path.node, discarded, true);
  }

  allocations = 0;
  counting = true;
  for (int i = 0; i < 1000; ++i) {
    path.node.begin_cycle();
    (void)guard.report(path.node, i % 2 == 0, true);
  }
  counting = false;
  EXPECT_EQ(allocations.load(), 0u) << "allocations in 1000 changes of the report";
}

TEST(RtAllocationTest, TheCounterSeesAllocations)
{
  // Negative control: making a key allocates.
  easynav::NavState nav_state;
  nav_state.set("a_key", 1.0);

  allocations = 0;
  counting = true;
  nav_state.set("another_key_longer_than_the_small_string_buffer", 2.0);
  counting = false;

  EXPECT_GT(allocations.load(), 0u);
}
