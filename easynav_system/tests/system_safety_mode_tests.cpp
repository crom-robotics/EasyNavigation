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
/// \brief Configuration validation, safety mode and configuration hash of EasyNav as a whole.
/// (No test here runs EasyNav in real time: that locks the memory of the process for good,
/// and some of these lower its limit. Those are in system_safety_mode_run_tests.cpp.)

#include <sys/resource.h>

#include <chrono>
#include <map>
#include <regex>
#include <set>
#include <sstream>
#include <string>
#include <vector>

#include "gtest/gtest.h"

#include "crom/std_msgs/msg/string.hpp"

#include "easynav_common/testing/LogCapture.hpp"
#include "easynav_system/RealTime.hpp"
#include "easynav_system/SystemNode.hpp"

#include "SystemHarness.hpp"

using namespace std::chrono_literals;
using namespace easynav_system_tests;  // NOLINT(build/namespaces)
using State = crom::State;
using easynav::make_transition;
using crom::Transition;
using Strings = std::vector<std::string>;

namespace
{

std::string hash_of(SystemNode & system) {return system.get_safety().get_configuration_hash();}

// The hash of EasyNav configured with these parameters of its nodes.
std::string configured_hash(const Strings & of_nodes, Plugins plugins = Plugins::DUMMY)
{
  SystemNode system(arguments(of_nodes, plugins));
  EXPECT_TRUE(make_transition(system, Transition::Configure)) << of_nodes.front();
  return hash_of(system);
}

}  // namespace

class SystemSafetyModeTest : public SystemTest
{
protected:
  // Every node in \p state: EasyNav has one life cycle.
  static void expect_nodes_in(SystemNode & system, State state)
  {
    EXPECT_EQ(system.state(), state);
    EXPECT_EQ(system.sensors_node().state(), state);
    EXPECT_EQ(system.maps_manager_node().state(), state);
    EXPECT_EQ(system.localizer_node().state(), state);
    EXPECT_EQ(system.planner_node().state(), state);
    EXPECT_EQ(system.recovery_node().state(), state);
    EXPECT_EQ(system.controller_node().state(), state);
  }

  // Whether EasyNav with these parameters configures; nothing is left configured if not.
  static bool configures(const Strings & of_nodes)
  {
    SystemNode system(arguments(of_nodes));
    const bool configured = make_transition(system, Transition::Configure);
    expect_nodes_in(system, configured ? State::Inactive : State::Unconfigured);
    if (!configured) {
      EXPECT_EQ(system.controller_node().get_loaded_controller(), "") << "its plugin is gone";
      EXPECT_EQ(hash_of(system), "") << "nothing to fingerprint";
    }
    return configured;
  }
};

TEST_F(SystemSafetyModeTest, DefaultsConfigureOutsideSafetyMode)
{
  SystemNode system(arguments());
  ASSERT_TRUE(make_transition(system, Transition::Configure));
  EXPECT_FALSE(system.get_safety().is_safety_mode());
  EXPECT_FALSE(system.get_safety().is_memory_lock_requested());
  expect_nodes_in(system, State::Inactive);
}

TEST_F(SystemSafetyModeTest, InvalidSystemParametersFailToConfigureInAnyMode)
{
  for (const std::string param : {
    "system_node:rt_freq:=0.0", "system_node:rt_freq:=-10.0", "system_node:freq:=0.0",
    "system_node:freq:=.inf", "system_node:robot_geometry.radius:=-0.3",
    "system_node:robot_geometry.inscribed_radius:=-0.1",
    "system_node:safety.plc_limits.max_linear_vel:=-1.0",
    "system_node:safety.plc_limits.max_angular_vel:=.nan",
    "system_node:safety.plc_limits.max_angular_vel:=.inf",
    "system_node:safety.heartbeat.period:=-0.1", "system_node:safety.heartbeat.period:=.nan",
    "system_node:safety.max_pose_age:=-1.0", "system_node:safety.max_pose_age:=.nan",
    "system_node:safety.rt_monitor.max_period_factor:=1.0",
    "system_node:safety.rt_monitor.max_late_cycles:=0",
    "system_node:safety.rt_monitor.max_late_cycles:=65",
    "system_node:safety.rt_monitor.window:=5",
    // The heartbeat comes from the real-time loop (100 Hz here): no more often than it.
    "system_node:safety.heartbeat.period:=0.005"})
  {
    EXPECT_FALSE(configures({param})) << param;
    if (real_time()) {
      EXPECT_FALSE(configures(safe({param}))) << param << " in safety mode";
    }
  }
}

TEST_F(SystemSafetyModeTest, InvalidSystemAndSafetyParametersAreAllToldAtOnce)
{
  SystemNode system(
    arguments({"system_node:freq:=0.0", "system_node:safety.plc_limits.max_linear_vel:=-1.0"}));
  easynav::testing::LogCapture log;
  EXPECT_FALSE(make_transition(system, Transition::Configure));
  EXPECT_EQ(log.count({"Invalid parameter: freq = 0.000000"}, "ERROR"), 1u);
  EXPECT_EQ(
    log.count({"Invalid parameter: safety.plc_limits.max_linear_vel = -1.000000"}, "ERROR"), 1u);
}

TEST_F(SystemSafetyModeTest, InvalidRobotLimitsFailToConfigureAndLeaveNothingConfigured)
{
  EXPECT_FALSE(configures({"controller_node:robot_limits.max_linear_acc:=0.0"}));

  // Fixed, it configures.
  SystemNode system(arguments({"controller_node:robot_limits.max_linear_acc:=0.0"}));
  EXPECT_FALSE(make_transition(system, Transition::Configure));
  system.controller_node().param("robot_limits.max_linear_acc", 1.0).set(1.0);
  EXPECT_TRUE(make_transition(system, Transition::Configure));
  expect_nodes_in(system, State::Inactive);
}

TEST_F(SystemSafetyModeTest, RobotLimitsMayNotExceedTheSafetyLimitsWhenGiven)
{
  // Defaults: max_linear_vel 0.5 (max_lateral_vel too), min_linear_vel -0.2, max_angular_vel 1.0.
  struct Case
  {
    Strings params;
    bool valid;
  };
  const std::string linear = "system_node:safety.plc_limits.max_linear_vel:=";
  const std::string angular = "system_node:safety.plc_limits.max_angular_vel:=";
  const std::string limit = "controller_node:robot_limits.";
  const std::vector<Case> cases {
    {{linear + "0.4"}, false},
    {{linear + "0.5"}, true},  // Equal: fine
    {{linear + "0.6", limit + "min_linear_vel:=-0.7"}, false},
    {{linear + "0.6", limit + "min_linear_vel:=-0.6"}, true},
    {{linear + "0.6", limit + "max_lateral_vel:=0.7"}, false},
    {{linear + "0.6", limit + "max_lateral_vel:=0.6"}, true},
    {{linear + "0.6", limit + "max_vertical_vel:=0.7"}, false},
    {{linear + "0.6", limit + "max_vertical_vel:=0.6"}, true},
    {{angular + "0.9"}, false},
    {{angular + "1.0"}, true},
    {{linear + "0.0", angular + "0.0"}, true},
    {{linear + "0.4", angular + "0.9"}, false},  // Both exceeded
  };
  for (const auto & c : cases) {
    std::string what;
    for (const auto & param : c.params) {
      what += param + " ";
    }
    EXPECT_EQ(configures(c.params), c.valid) << what;
  }
}

TEST_F(SystemSafetyModeTest, AnExceededSafetyLimitIsToldAndFixedItConfigures)
{
  SystemNode system(arguments({"system_node:safety.plc_limits.max_linear_vel:=0.4"}));
  easynav::testing::LogCapture log;
  EXPECT_FALSE(make_transition(system, Transition::Configure));
  expect_nodes_in(system, State::Unconfigured);
  EXPECT_EQ(
    log.count(
      {"Invalid parameter: controller_node.robot_limits.max_linear_vel = 0.500000 exceeds "
        "system_node.safety.plc_limits.max_linear_vel = 0.400000"}, "ERROR"), 1u);
  EXPECT_EQ(hash_of(system), "");

  // The limits of the PLC are not applied to the commands: the robot's are to be lowered.
  system.controller_node().param("robot_limits.max_linear_vel", 0.5).set(0.4);
  ASSERT_TRUE(make_transition(system, Transition::Configure));
  expect_nodes_in(system, State::Inactive);
  EXPECT_DOUBLE_EQ(system.controller_node().get_robot_limits().max_linear_vel, 0.4);
  EXPECT_EQ(hash_of(system).size(), 64u);
}

TEST_F(SystemSafetyModeTest, SafetyModeConfiguresWithEverythingItRequires)
{
  if (!real_time()) {
    GTEST_SKIP() << "the safety mode needs real-time scheduling, not allowed here";
  }
  SystemNode system(arguments(safe()));
  easynav::testing::LogCapture log;
  ASSERT_TRUE(make_transition(system, Transition::Configure));
  EXPECT_TRUE(system.get_safety().is_safety_mode());
  expect_nodes_in(system, State::Inactive);
  EXPECT_EQ(log.count({"[safety.mode] Configuration SHA-256: " + hash_of(system)}, "INFO"), 1u);
}

TEST_F(SystemSafetyModeTest, SafetyModeFailsToConfigureWithoutWhatItRequires)
{
  // Checked first, so it holds with or without real-time scheduling here.
  for (const std::string missing : {
    "system_node:safety.plc_limits.max_linear_vel:=0.0",
    "system_node:safety.plc_limits.max_angular_vel:=0.0",
    "system_node:safety.heartbeat.period:=0.0", "system_node:safety.status.timeout:=0.0",
    "controller_node:cmd_vel_keepalive_period:=0.0", "controller_node:cmd_timeout:=0.0",
    "system_node:use_real_time:=false"})
  {
    EXPECT_FALSE(configures(safe({missing}))) << missing;
  }

  // The same values are fine outside the safety mode.
  for (const std::string param : {
    "system_node:safety.plc_limits.max_linear_vel:=0.0",
    "system_node:safety.plc_limits.max_angular_vel:=0.0",
    "system_node:safety.heartbeat.period:=0.0", "system_node:safety.status.timeout:=0.0",
    "controller_node:cmd_vel_keepalive_period:=0.0", "controller_node:cmd_timeout:=0.0",
    "system_node:use_real_time:=false"})
  {
    EXPECT_TRUE(configures({param})) << param;
  }
  if (real_time()) {
    EXPECT_TRUE(configures(safe())) << "and with all of it, the safety mode configures";
  }
}

TEST_F(SystemSafetyModeTest, SafetyModeSaysEachThingItMisses)
{
  const std::map<std::string, std::string> told {
    {"system_node:safety.plc_limits.max_linear_vel:=0.0",
      "safety.plc_limits.max_linear_vel = 0.000000 (> 0, required in safety.mode)"},
    {"system_node:safety.plc_limits.max_angular_vel:=0.0",
      "safety.plc_limits.max_angular_vel = 0.000000 (> 0, required in safety.mode)"},
    {"system_node:safety.heartbeat.period:=0.0",
      "safety.heartbeat.period = 0.000000 (> 0, required in safety.mode)"},
    {"system_node:safety.status.timeout:=0.0",
      "safety.status.timeout = 0.000000 (> 0, required in safety.mode)"},
    {"system_node:use_real_time:=false", "use_real_time = false (required in safety.mode)"}};
  for (const auto & [missing, message] : told) {
    SystemNode system(arguments(safe({missing})));
    easynav::testing::LogCapture log;
    EXPECT_FALSE(make_transition(system, Transition::Configure)) << missing;
    EXPECT_EQ(log.count({"Invalid parameter: " + message}, "ERROR"), 1u) << missing;
  }
  if (!real_time()) {
    return;  // What follows is checked once the nodes configured: the system must pass first.
  }
  for (const std::string name : {"cmd_vel_keepalive_period", "cmd_timeout"}) {
    SystemNode system(arguments(safe({"controller_node:" + name + ":=0.0"})));
    easynav::testing::LogCapture log;
    EXPECT_FALSE(make_transition(system, Transition::Configure));
    EXPECT_EQ(
      log.count(
        {"Invalid parameter: controller_node." + name + " must be > 0 in safety.mode"}, "ERROR"),
      1u) << name;
    expect_nodes_in(system, State::Unconfigured);
  }
}

TEST_F(SystemSafetyModeTest, SafetyModeDoesNotRunWithoutRealTimeScheduling)
{
  const SoftLimit no_real_time(RLIMIT_RTPRIO, 0);
  if (easynav::check_real_time_priority(easynav::kRealTimePriority).empty()) {
    GTEST_SKIP() << "this process may use SCHED_FIFO whatever its RLIMIT_RTPRIO";
  }
  SystemNode system(arguments(safe()));
  easynav::testing::LogCapture log;
  const auto result = system.run(5);
  const auto told =
    log.count({"Invalid parameter: safety.mode requires real-time scheduling"}, "ERROR");
  EXPECT_FALSE(result.ok);
  EXPECT_EQ(result.reason, "Unable to configure EasyNav");
  EXPECT_EQ(result.nort.whole.steps, 0u) << "no cycle ran";
  EXPECT_EQ(told, 1u);
}

TEST_F(SystemSafetyModeTest, LockMemoryThatCannotBeDoneDoesNotStart)
{
  const SoftLimit little_memory(RLIMIT_MEMLOCK, 64 * 1024);

  SystemNode::Result asked;
  SystemNode::Result unasked;
  size_t told = 0;
  {
    SystemNode system(arguments({"system_node:safety.lock_memory:=true"}));
    easynav::testing::LogCapture log;
    asked = system.run(5);
    told = log.count({"Invalid parameter: safety.lock_memory: RLIMIT_MEMLOCK"}, "ERROR");
    EXPECT_TRUE(system.get_safety().is_memory_lock_requested());
  }
  {
    SystemNode system(arguments());
    unasked = system.run(5);
  }
  EXPECT_FALSE(asked.ok) << "in any mode";
  EXPECT_EQ(asked.reason, "Unable to configure EasyNav");
  EXPECT_EQ(asked.nort.whole.steps, 0u);
  EXPECT_EQ(told, 1u);
  EXPECT_TRUE(unasked.ok) << unasked.reason;
  EXPECT_EQ(unasked.nort.whole.steps, 5u);
}

TEST_F(SystemSafetyModeTest, SafetyModeRejectsReconfigurationRequests)
{
  const std::vector<easynav::ParameterChange> slow_down {
    {"controller_node", {"robot_limits.max_linear_vel", 0.1}}};

  if (real_time()) {
    SystemNode system(arguments(safe()));
    ASSERT_TRUE(make_transition(system, Transition::Configure));
    easynav::testing::LogCapture log;
    EXPECT_FALSE(system.request_reconfigure(slow_down, "slow down"));
    EXPECT_FALSE(system.request_restore_parameters("restore"));
    EXPECT_FALSE(system.is_reconfigure_pending());
    EXPECT_EQ(
      log.count(
        {"[safety.mode] Reconfiguration rejected (slow down): the configuration is frozen"},
        "ERROR"), 1u);
    EXPECT_EQ(
      log.count(
        {"[safety.mode] Reconfiguration rejected (restore): the configuration is frozen"},
        "ERROR"), 1u);
  }

  SystemNode system(arguments());
  ASSERT_TRUE(make_transition(system, Transition::Configure));
  EXPECT_TRUE(system.request_reconfigure(slow_down, "slow down"));
  EXPECT_TRUE(system.is_reconfigure_pending());
  EXPECT_TRUE(system.request_restore_parameters("restore"));
  if (!real_time()) {
    GTEST_SKIP() << "the safety mode needs real-time scheduling, not allowed here";
  }
}

TEST_F(SystemSafetyModeTest, OutsideSafetyModeTheRecoverySystemIsToldYesAndItIsDone)
{
  SystemNode system(
    arguments(
      {"controller_node:robot_limits.max_linear_vel:=1.0",
        "recovery_node:recovery_manager.freq:=100.0"}, Plugins::TEST));
  auto seen = system.nav_state().view("reader");
  auto asks = system.nav_state().view("test");
  Running run(system);
  ASSERT_TRUE(run.wait_for(State::Active));
  const auto hash = hash_of(system);
  ASSERT_TRUE(until([&] {return value_of<int>(seen, "test.recovery.updates") >= 3;}));

  asks.set("test.speed", 0.1);
  ASSERT_TRUE(until([&] {return look(seen).has("test.recovery.speed_accepted");}));
  EXPECT_TRUE(seen.get<bool>("test.recovery.speed_accepted"));
  ASSERT_TRUE(until([&] {return value_of<int>(seen, "test.recovery.instance") == 2;}));
  ASSERT_TRUE(run.wait_for(State::Active));
  EXPECT_DOUBLE_EQ(system.controller_node().get_robot_limits().max_linear_vel, 0.1);
  const auto changed = hash_of(system);
  EXPECT_NE(changed, hash) << "another configuration, another fingerprint";
  EXPECT_EQ(value_of<std::string>(seen, "configuration_hash"), changed);

  asks.set("test.restore", 1);
  ASSERT_TRUE(until([&] {return look(seen).has("test.recovery.restore_accepted");}));
  EXPECT_TRUE(seen.get<bool>("test.recovery.restore_accepted"));
  ASSERT_TRUE(until([&] {return value_of<int>(seen, "test.recovery.instance") == 3;}));
  ASSERT_TRUE(run.wait_for(State::Active));
  EXPECT_EQ(hash_of(system), hash) << "restored: the first fingerprint";

  const auto result = run.end();
  EXPECT_TRUE(result.ok) << result.reason;
}

// Every node of EasyNav, by name.
static std::map<std::string, crom::Component *> nodes_of(SystemNode & system)
{
  return {{"system", &system}, {"controller", &system.controller_node()},
    {"localizer", &system.localizer_node()}, {"maps", &system.maps_manager_node()},
    {"planner", &system.planner_node()}, {"sensors", &system.sensors_node()},
    {"recovery", &system.recovery_node()}};
}

TEST_F(SystemSafetyModeTest, SafetyModeFreezesTheConfiguration)
{
  if (!real_time()) {
    GTEST_SKIP() << "the safety mode needs real-time scheduling, not allowed here";
  }
  SystemNode system(arguments(safe()));
  const auto nodes = nodes_of(system);
  for (const auto & [name, node] : nodes) {
    EXPECT_NO_THROW(node->param("test.before", 1).set(2)) << name << ": not configured yet";
  }
  ASSERT_TRUE(make_transition(system, Transition::Configure));
  const auto hash = hash_of(system);
  // No parameter of any node, new ones included, and no way around it: deactivated and
  // cleaned up it is frozen all the same (official).
  const auto expect_frozen = [&] {
      for (const auto & [name, node] : nodes) {
        try {
          node->param("test.before", 1).set(3);
          ADD_FAILURE() << name << " is not frozen";
        } catch (const crom::Error & e) {
          EXPECT_NE(
            std::string(e.what()).find("[safety.mode] the configuration is frozen"),
            std::string::npos) << name << ": " << e.what();
        }
        EXPECT_EQ(node->param("test.before", 1).get(), 2) << name << ": still read";
      }
    };
  expect_frozen();
  ASSERT_TRUE(make_transition(system, Transition::Activate));
  expect_frozen();
  ASSERT_TRUE(make_transition(system, Transition::Deactivate));
  ASSERT_TRUE(make_transition(system, Transition::Cleanup));
  expect_frozen();
  // It configures again as it was.
  ASSERT_TRUE(make_transition(system, Transition::Configure));
  EXPECT_EQ(hash_of(system), hash);
}

TEST_F(SystemSafetyModeTest, FromOutsideAFrozenParameterIsRefusedAndTold)
{
  if (!real_time()) {
    GTEST_SKIP() << "the safety mode needs real-time scheduling, not allowed here";
  }
  SystemNode system(arguments(safe()));
  Running run(system);
  ASSERT_TRUE(run.wait_for(State::Active));
  EXPECT_FALSE(run.set_parameter("/controller_node", {"robot_limits.max_linear_vel", 0.3}));
  EXPECT_NE(run.why().find("the configuration is frozen"), std::string::npos) << run.why();
  EXPECT_FALSE(run.set_parameter("/system_node", {"safety.mode", false}));
  EXPECT_TRUE(system.get_safety().is_safety_mode());
  const auto result = run.end();
  EXPECT_TRUE(result.ok) << result.reason;
}

TEST_F(SystemSafetyModeTest, AConfigureThatFailsFreezesNothing)
{
  if (!real_time()) {
    GTEST_SKIP() << "the safety mode needs real-time scheduling, not allowed here";
  }
  // Faster than the PLC allows: refused, and the value can be put right.
  SystemNode system(arguments(safe({"controller_node:robot_limits.max_linear_vel:=1.5"})));
  ASSERT_FALSE(make_transition(system, Transition::Configure));
  EXPECT_NO_THROW(
    system.controller_node().param("robot_limits.max_linear_vel", 0.0).set(0.5));
  EXPECT_TRUE(make_transition(system, Transition::Configure));
}

TEST_F(SystemSafetyModeTest, OutsideSafetyModeTheConfigurationIsNotFrozen)
{
  SystemNode system(arguments());
  Running run(system);
  ASSERT_TRUE(run.wait_for(State::Active));
  EXPECT_TRUE(run.set_parameter("/controller_node", {"robot_limits.max_linear_vel", 0.3})) <<
    run.why();
  EXPECT_TRUE(run.set_parameter("/system_node", {"safety.mode", true})) << run.why();
  EXPECT_FALSE(system.get_safety().is_safety_mode()) << "as of the last configure";
  const auto result = run.end();
  EXPECT_TRUE(result.ok) << result.reason;
}

TEST_F(SystemSafetyModeTest, ConfigurationHashIsAStableSha256OfEveryParameter)
{
  std::string hash;
  {
    SystemNode system(arguments());
    EXPECT_EQ(hash_of(system), "") << "before the first configure";
    ASSERT_TRUE(make_transition(system, Transition::Configure));
    hash = hash_of(system);
    EXPECT_TRUE(std::regex_match(hash, std::regex("[0-9a-f]{64}"))) << hash;
    auto seen = system.nav_state().view("reader");
    EXPECT_EQ(value_of<std::string>(seen, "configuration_hash"), hash);

    const auto dump = system.get_configuration_dump();
    EXPECT_EQ(easynav::safety::sha256_hex(dump), hash);
    for (const std::string line : {
      "controller_node/robot_limits.max_linear_vel (double) = 0.5\n",
      "controller_node/dummy.plugin (string) = \"easynav_controller/DummyController\"\n",
      "controller_node/controller_types (string_array) = [\"dummy\"]\n",
      "system_node/safety.mode (bool) = false\n",
      "system_node/safety.lock_memory (bool) = false\n",
      "system_node/safety.plc_limits.max_linear_vel (double) = 0\n",
      "system_node/safety.plc_limits.max_angular_vel (double) = 0\n",
      "system_node/safety.heartbeat.period (double) = 0\n",
      "system_node/safety.status.timeout (double) = 0\n",
      "system_node/safety.max_pose_age (double) = 1\n",
      "system_node/safety.rt_monitor.max_period_factor (double) = 2\n",
      "system_node/safety.rt_monitor.max_late_cycles (integer) = 10\n",
      "system_node/safety.rt_monitor.window (integer) = 0\n",
      "system_node/rt_freq (double) = 100\n", "system_node/use_real_time (bool) = false\n",
      "localizer_node/dummy.plugin (string) = \"easynav_localizer/DummyLocalizer\"\n",
      "planner_node/dummy.plugin (string) = \"easynav_planner/DummyPlanner\"\n",
      "maps_manager_node/dummy.plugin (string) = \"easynav_maps_manager/DummyMapsManager\"\n"})
    {
      EXPECT_NE(dump.find(line), std::string::npos) << line << dump;
    }
    // Every node is in it, each line of one of them.
    std::set<std::string> nodes;
    std::istringstream lines(dump);
    for (std::string line; std::getline(lines, line); ) {
      nodes.insert(line.substr(0, line.find('/')));
    }
    EXPECT_EQ(
      nodes, (std::set<std::string>{"controller_node", "localizer_node", "maps_manager_node",
        "planner_node", "recovery_node", "sensors_node", "system_node"}));
  }

  // The same configuration in another EasyNav: the same hash.
  EXPECT_EQ(configured_hash({}), hash);
  EXPECT_EQ(configured_hash({}), hash);
  // A default said aloud is the same configuration.
  EXPECT_EQ(configured_hash({"controller_node:robot_limits.max_linear_vel:=0.5"}), hash);
  EXPECT_EQ(configured_hash({"system_node:safety.mode:=false"}), hash);
}

TEST_F(SystemSafetyModeTest, AnyParameterOfAnyNodeChangesTheConfigurationHash)
{
  const auto hash = configured_hash({});
  std::set<std::string> hashes {hash};
  const Strings changes {
    "system_node:rt_freq:=150.0", "system_node:robot_geometry.radius:=0.31",
    "system_node:map_frame:=\"other_map\"",
    "system_node:safety.plc_limits.max_linear_vel:=0.9",
    "system_node:safety.plc_limits.max_angular_vel:=1.9",
    "system_node:safety.heartbeat.period:=0.2", "system_node:safety.status.timeout:=0.7",
    "system_node:safety.max_pose_age:=0.9",
    "system_node:safety.rt_monitor.max_period_factor:=2.5",
    "system_node:safety.rt_monitor.max_late_cycles:=11",
    "system_node:safety.rt_monitor.window:=12",
    "controller_node:robot_limits.max_linear_vel:=0.4",
    "controller_node:robot_limits.max_linear_vel:=0.4000001",
    "controller_node:cmd_timeout:=0.6", "controller_node:cmd_vel_keepalive_period:=0.1",
    "controller_node:dummy.rt_freq:=20.0", "controller_node:use_cmd_vel_stamped:=true",
    "localizer_node:dummy.rt_freq:=20.0", "localizer_node:dummy.freq:=2.0",
    "planner_node:dummy.freq:=2.0", "maps_manager_node:dummy.freq:=2.0",
    "recovery_node:recovery_manager.freq:=7.0",
    "sensors_node:forget_time:=0.7"};
  for (const auto & change : changes) {
    const auto changed = configured_hash({change});
    EXPECT_NE(changed, hash) << change;
    EXPECT_TRUE(hashes.insert(changed).second) << change << ": the hash of another change";
  }
  // Other plugins are another configuration.
  EXPECT_TRUE(hashes.insert(configured_hash({}, Plugins::TEST)).second);
  // And two changes are not one of them.
  EXPECT_TRUE(
    hashes.insert(
      configured_hash({"system_node:rt_freq:=150.0", "controller_node:cmd_timeout:=0.6"})).second);
}

TEST_F(SystemSafetyModeTest, ConfigurationHashFollowsReconfigurations)
{
  SystemNode system(arguments());
  ASSERT_TRUE(make_transition(system, Transition::Configure));
  const auto first = hash_of(system);
  auto seen = system.nav_state().view("reader");
  auto speed = system.controller_node().param("robot_limits.max_linear_vel", 0.5);

  ASSERT_TRUE(make_transition(system, Transition::Cleanup));
  EXPECT_EQ(hash_of(system), first) << "as of the last configure";
  speed.set(0.3);
  EXPECT_EQ(hash_of(system), first) << "until it is configured again";
  ASSERT_TRUE(make_transition(system, Transition::Configure));
  const auto second = hash_of(system);
  EXPECT_NE(second, first);
  EXPECT_EQ(value_of<std::string>(seen, "configuration_hash"), second);

  // Configured again with nothing changed: the same.
  ASSERT_TRUE(make_transition(system, Transition::Cleanup));
  ASSERT_TRUE(make_transition(system, Transition::Configure));
  EXPECT_EQ(hash_of(system), second);

  // Back to the first values: the first hash.
  ASSERT_TRUE(make_transition(system, Transition::Cleanup));
  speed.set(0.5);
  ASSERT_TRUE(make_transition(system, Transition::Configure));
  EXPECT_EQ(hash_of(system), first);
  EXPECT_EQ(value_of<std::string>(seen, "configuration_hash"), first);

  // A configure that fails leaves the last one that did not.
  ASSERT_TRUE(make_transition(system, Transition::Cleanup));
  speed.set(-1.0);
  EXPECT_FALSE(make_transition(system, Transition::Configure));
  EXPECT_EQ(hash_of(system), first);
}

TEST_F(SystemSafetyModeTest, TheConfigurationHashFollowsAReconfigurationFromOutsideWhileItRuns)
{
  SystemNode system(arguments());
  auto seen = system.nav_state().view("reader");
  Running run(system);
  ASSERT_TRUE(run.wait_for(State::Active));
  const auto first = hash_of(system);
  EXPECT_EQ(value_of<std::string>(seen, "configuration_hash"), first);

  ASSERT_TRUE(run.set_parameter("/controller_node", {"robot_limits.max_linear_vel", 0.3})) <<
    run.why();
  EXPECT_EQ(hash_of(system), first) << "a parameter set is not a configuration yet";
  ASSERT_TRUE(run.reconfigure()) << run.why();
  const auto second = hash_of(system);
  EXPECT_NE(second, first);
  EXPECT_EQ(value_of<std::string>(seen, "configuration_hash"), second);

  ASSERT_TRUE(run.set_parameter("/controller_node", {"robot_limits.max_linear_vel", 0.5})) <<
    run.why();
  ASSERT_TRUE(run.reconfigure()) << run.why();
  EXPECT_EQ(hash_of(system), first);
  const auto result = run.end();
  EXPECT_TRUE(result.ok) << result.reason;
}

TEST_F(SystemSafetyModeTest, TheConfigurationIsPublishedForWhoeverComesLater)
{
  SystemNode system(arguments());
  ASSERT_TRUE(make_transition(system, Transition::Configure));
  const auto first = hash_of(system);
  const auto dump = system.get_configuration_dump();

  // A subscriber that comes after it was published still gets it.
  crom::Component listener("configuration_listener", "/", Parameters().arguments());
  auto in = listener.connect_in<crom::std_msgs::msg::String>("/easynav_configuration");
  const auto * received = in.get();
  ASSERT_NE(received, nullptr);
  EXPECT_EQ(received->data, "# SHA-256: " + first + "\n" + dump);
  EXPECT_FALSE(in.updated()) << "once per configure";

  // Configured again with another value: the new one, for this reader and for a later one.
  ASSERT_TRUE(make_transition(system, Transition::Cleanup));
  system.controller_node().param("robot_limits.max_linear_vel", 0.5).set(0.3);
  ASSERT_TRUE(make_transition(system, Transition::Configure));
  ASSERT_TRUE(in.updated());
  const std::string told = in.get()->data;
  EXPECT_EQ(told.rfind("# SHA-256: " + hash_of(system) + "\n", 0), 0u) << told;
  EXPECT_NE(told.find("controller_node/robot_limits.max_linear_vel (double) = 0.3\n"),
    std::string::npos);
  crom::Component late("late_listener", "/", Parameters().arguments());
  auto late_in = late.connect_in<crom::std_msgs::msg::String>("/easynav_configuration");
  ASSERT_NE(late_in.get(), nullptr);
  EXPECT_EQ(late_in.get()->data, told);

  // A configure that fails publishes nothing.
  ASSERT_TRUE(make_transition(system, Transition::Cleanup));
  system.controller_node().param("robot_limits.max_linear_vel", 0.5).set(-1.0);
  EXPECT_FALSE(make_transition(system, Transition::Configure));
  EXPECT_FALSE(in.updated());
}

// (Official: SystemSafetyChannelTest. The parameter is checked here; the channel it turns on
// comes with the safety channel.)
TEST_F(SystemSafetyModeTest, InvalidSafetyStatusTimeoutsFailToConfigure)
{
  for (const std::string timeout : {"-0.1", ".nan", ".inf"}) {
    EXPECT_FALSE(configures({"system_node:safety.status.timeout:=" + timeout})) << timeout;
  }
  EXPECT_TRUE(configures({"system_node:safety.status.timeout:=0.5"}));
}
