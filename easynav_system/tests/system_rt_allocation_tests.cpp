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
/// \brief The memory allocated in the real-time loop of the whole system, as CROM counts it: none
/// once warm, and what happens when a plugin allocates.

#include <chrono>
#include <cstdint>
#include <string>
#include <thread>
#include <vector>

#include "gtest/gtest.h"

#include "easynav_system/safety/SafetySupervisor.hpp"

#include "SystemHarness.hpp"

using namespace easynav_system_tests;  // NOLINT(build/namespaces)
using easynav::testing::LogCapture;
using Strings = std::vector<std::string>;

namespace
{

// Every stage of the real-time loop in each of its cycles (outside safety mode a late cycle
// is only said: the load of the machine is not what is looked at).
Strings watched(Strings extra = {})
{
  Strings args {
    "system_node:use_real_time:=true",
    "controller_node:dummy.rt_freq:=100.0", "localizer_node:dummy.rt_freq:=100.0"};
  args.insert(args.end(), extra.begin(), extra.end());
  return args;
}

// One allocation in each of the cycles a longer run has more would be twice this, at least.
constexpr std::uint64_t kFewPerFewCycles = 100;

const char kSaid[] = "allocation(s) in real-time steps";

}  // namespace

class SystemRtAllocationTest : public SystemTest
{
protected:
  // EasyNav for `cycles` cycles, with a controller that allocates `times` in each update.
  SystemNode::Result run(const Strings & of_nodes, std::uint64_t cycles, int times = 0)
  {
    SystemNode system(arguments(of_nodes, Plugins::TEST));
    system.set_system_check(fits());
    auto test = system.nav_state().view("test");
    test.set("test.controller.allocate", times);
    test.set("test.robot_pose", robot_at(1.0));
    return system.run(cycles);
  }
};

TEST_F(SystemRtAllocationTest, OnceWarmTheRealTimeLoopAllocatesNothing)
{
  // Four times longer, and only the allocations of the first cycles: how many they are depends
  // on which loop makes first what they share. (That each step makes none at all once warm is
  // in the tests of each package.)
  const auto shorter = run(watched(), 150);
  const auto longer = run(watched(), 600);
  ASSERT_TRUE(shorter.ok) << shorter.reason;
  ASSERT_TRUE(longer.ok) << longer.reason;
  ASSERT_GT(shorter.rt.whole.allocations, 0u) << "they are watched: the first cycles allocate";
  ASSERT_GT(longer.rt.whole.steps, shorter.rt.whole.steps + 300);
  EXPECT_LT(longer.rt.whole.allocations, shorter.rt.whole.allocations + kFewPerFewCycles);
}

TEST_F(SystemRtAllocationTest, InSteadyStateNoRealTimeStepAllocatesAtAll)
{
  // Every key of the navigation state is declared when EasyNav configures, so no step makes
  // one and no reader looks its keys up again: what a run allocates in its real-time steps is
  // that of its first cycles, however long it runs. Each step on its own. (What the chain
  // does between its steps is CROM's.)
  const auto shorter = run(watched(), 300);
  const auto longer = run(watched(), 1200);
  ASSERT_TRUE(shorter.ok) << shorter.reason;
  ASSERT_TRUE(longer.ok) << longer.reason;
  ASSERT_GT(longer.rt.whole.steps, shorter.rt.whole.steps + 600);
  ASSERT_EQ(longer.rt.stages.size(), shorter.rt.stages.size());
  ASSERT_FALSE(longer.rt.stages.empty());
  for (std::size_t i = 0; i < longer.rt.stages.size(); ++i) {
    // (The heartbeat runs only at its rate: off outside safety mode.)
    EXPECT_GE(longer.rt.stages[i].steps, shorter.rt.stages[i].steps) << "stage " << i;
    EXPECT_EQ(longer.rt.stages[i].allocations, shorter.rt.stages[i].allocations) << "stage " << i;
  }
}

TEST_F(SystemRtAllocationTest, WhileItRunsNoKeyIsMadeNorAGroupChanged)
{
  LogCapture log;
  SystemNode system(arguments(watched(), Plugins::TEST));
  auto test = system.nav_state().view("test");
  test.set("test.robot_pose", robot_at(1.0));
  test.set("test.command", TwistStamped());
  const auto result = system.run(600);
  ASSERT_TRUE(result.ok) << result.reason;
  // What the controller saw from its first update to its last: the same keys.
  test.begin_cycle();
  ASSERT_TRUE(test.has("test.controller.keys_moved"));
  EXPECT_FALSE(test.get<bool>("test.controller.keys_moved"));
  EXPECT_TRUE(log.find({"was made while EasyNav runs"}).empty())
    << log.find({"was made while EasyNav runs"}).front();
}

TEST_F(SystemRtAllocationTest, AKeyNobodyDeclaredIsSaidOnce)
{
  // A controller that leaves a key it never declared, in each update.
  LogCapture log;
  const auto result = run(watched({"controller_node:dummy.undeclared:=true"}), 300);
  EXPECT_TRUE(result.ok) << result.reason << ": it is said, nothing stops";
  EXPECT_EQ(
    log.count({"\"test.controller.undeclared\" was made while EasyNav runs"}, "WARN"), 1u)
    << "once";
}

TEST_F(SystemRtAllocationTest, APluginThatAllocatesIsCountedAndSaidAndStopsNothing)
{
  LogCapture log;
  const auto result = run(watched(), 100, 3);
  EXPECT_TRUE(result.ok) << result.reason;
  EXPECT_EQ(result.rt.whole.stop, crom::Stop::Together) << "it ended with the supervision";
  EXPECT_GT(result.rt.whole.allocations, 3 * (result.rt.whole.steps - 10));
  EXPECT_FALSE(log.find({kSaid}).empty());
  EXPECT_FALSE(log.find({"The real-time chain allocated memory"}, "INFO").empty());
}

TEST_F(SystemRtAllocationTest, NorInSafetyModeWhileItKeepsItsDeadline)
{
  if (!real_time()) {
    GTEST_SKIP() << "the safety mode needs real-time scheduling, not allowed here";
  }
  LogCapture log;
  const auto result = run(safe(watched()), 100, 3);
  EXPECT_TRUE(result.ok) << result.reason;
  EXPECT_EQ(result.supervise.steps, 100u) << "to the end";
  EXPECT_GT(result.rt.whole.allocations, 3 * (result.rt.whole.steps - 10));
  EXPECT_FALSE(log.find({kSaid}).empty());
}

TEST_F(SystemRtAllocationTest, LateCyclesAreToldWithWhatTheyAllocated)
{
  easynav::safety::SafetySupervisor supervisor;
  NavState state;
  crom::RunReport rt;
  rt.stop = crom::Stop::Together;
  rt.steps = 100;
  rt.deadline_misses = 1;
  EXPECT_EQ(supervisor.on_rt_loop_ended(state, rt), "") << "only reported";
  ASSERT_NE(supervisor.rt_status(), nullptr);
  EXPECT_EQ(supervisor.rt_status()->values.size(), 2u) << "nothing allocated, or not watched";
  rt.allocations = 7;
  EXPECT_EQ(supervisor.on_rt_loop_ended(state, rt), "");
  ASSERT_EQ(supervisor.rt_status()->values.size(), 3u);
  EXPECT_EQ(supervisor.rt_status()->values[2].key, "allocations");
  EXPECT_EQ(supervisor.rt_status()->values[2].value, "7");
  // On time, they are no problem to report: CROM says them itself.
  rt.deadline_misses = 0;
  EXPECT_EQ(supervisor.on_rt_loop_ended(state, rt), "");
  EXPECT_EQ(supervisor.rt_status()->level, DiagnosticStatus::OK);
}

TEST_F(SystemRtAllocationTest, TheFirstCyclesNeverStopEasyNavInSafetyMode)
{
  if (!real_time()) {
    GTEST_SKIP() << "the safety mode needs real-time scheduling, not allowed here";
  }
  const auto result = run(safe(watched()), 5);
  EXPECT_TRUE(result.ok) << result.reason;
  EXPECT_GT(result.rt.whole.allocations, 0u);
}

TEST_F(SystemRtAllocationTest, ConfiguredAgainItWarmsUpAgain)
{
  // Its loops go on; only the plugins are others. What it allocates does not depend on how
  // long it runs after.
  auto of = [&](std::chrono::milliseconds after) {
      SystemNode system(arguments(watched(), Plugins::TEST));
      auto test = system.nav_state().view("test");
      test.set("test.robot_pose", robot_at(1.0));
      Running running(system);
      EXPECT_TRUE(running.wait_for(crom::State::Active));
      std::this_thread::sleep_for(std::chrono::milliseconds(1000));
      EXPECT_TRUE(running.reconfigure()) << running.why();
      std::this_thread::sleep_for(after);
      return running.end();
    };
  const auto shorter = of(std::chrono::milliseconds(1000));
  const auto longer = of(std::chrono::milliseconds(4000));
  ASSERT_TRUE(shorter.ok) << shorter.reason;
  ASSERT_TRUE(longer.ok) << longer.reason;
  ASSERT_GT(longer.rt.whole.steps, shorter.rt.whole.steps + 200);
  EXPECT_LT(longer.rt.whole.allocations, shorter.rt.whole.allocations + kFewPerFewCycles);
}
