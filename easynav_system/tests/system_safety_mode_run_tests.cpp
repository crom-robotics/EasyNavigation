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
/// \brief EasyNav running in safety mode: in real time, and what its recovery system is told.

#include <chrono>
#include <string>
#include <vector>

#include "gtest/gtest.h"

#include "easynav_common/testing/LogCapture.hpp"
#include "easynav_system/SystemNode.hpp"

#include "SystemHarness.hpp"

using namespace std::chrono_literals;
using namespace easynav_system_tests;  // NOLINT(build/namespaces)
using State = crom::State;

namespace
{

std::string hash_of(SystemNode & system) {return system.get_safety().get_configuration_hash();}

}  // namespace

class SystemSafetyModeRunTest : public SystemTest
{
};

TEST_F(SystemSafetyModeRunTest, SafetyModeRunsInRealTime)
{
  if (!real_time()) {
    GTEST_SKIP() << "the safety mode needs real-time scheduling, not allowed here";
  }
  SystemNode system(arguments(safe()));
  const auto result = system.run(20);
  EXPECT_TRUE(result.ok) << result.reason;
  EXPECT_EQ(result.nort.whole.steps, 20u);
  EXPECT_TRUE(result.rt.whole.realtime.has_value()) << "required, not just tried";
}


TEST_F(SystemSafetyModeRunTest, TheRecoverySystemIsToldNoInSafetyModeAndEasyNavRunsOn)
{
  if (!real_time()) {
    GTEST_SKIP() << "the safety mode needs real-time scheduling, not allowed here";
  }
  SystemNode system(
    arguments(
      safe({"controller_node:robot_limits.max_linear_vel:=1.0",
        "recovery_node:recovery_manager.freq:=100.0"}), Plugins::TEST));
  auto seen = system.nav_state().view("reader");
  auto asks = system.nav_state().view("test");
  Running run(system);
  ASSERT_TRUE(run.wait_for(State::Active));
  const auto hash = hash_of(system);
  ASSERT_TRUE(until([&] {return value_of<int>(seen, "test.recovery.updates") >= 3;}));

  easynav::testing::LogCapture log;
  asks.set("test.speed", 0.1);
  ASSERT_TRUE(until([&] {return look(seen).has("test.recovery.speed_accepted");}));
  EXPECT_FALSE(seen.get<bool>("test.recovery.speed_accepted")) << "the recovery system is told";
  asks.set("test.restore", 1);
  ASSERT_TRUE(until([&] {return look(seen).has("test.recovery.restore_accepted");}));
  EXPECT_FALSE(seen.get<bool>("test.recovery.restore_accepted"));

  // Nothing changed, and EasyNav goes on: the same plugins, the same configuration.
  const int updates = value_of<int>(seen, "test.recovery.updates");
  ASSERT_TRUE(until([&] {return value_of<int>(seen, "test.recovery.updates") >= updates + 10;}));
  EXPECT_EQ(system.state(), State::Active);
  EXPECT_EQ(value_of<int>(seen, "test.recovery.instance"), 1) << "never made again";
  EXPECT_FALSE(system.is_reconfigure_pending());
  EXPECT_TRUE(system.get_reconfigured_parameters().empty());
  EXPECT_FALSE(look(seen).has(SystemNode::kReconfiguredKey));
  EXPECT_DOUBLE_EQ(system.controller_node().get_robot_limits().max_linear_vel, 1.0);
  EXPECT_EQ(hash_of(system), hash);
  EXPECT_EQ(
    log.count(
      {"[safety.mode] Reconfiguration rejected (the test asked): the configuration is frozen"},
      "ERROR"), 2u);
  EXPECT_EQ(log.count({"Reconfiguring EasyNav"}, "WARN"), 0u);

  const auto result = run.end();
  EXPECT_TRUE(result.ok) << result.reason;
}
